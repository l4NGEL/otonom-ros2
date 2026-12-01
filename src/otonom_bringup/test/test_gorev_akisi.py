"""Uçtan uca görev testi: bütün yığın gerçek zamanda koşar.

Sıra:
  1. Görev yöneticisi lifecycle ile aktif olur, BEKLE yayınlar.
  2. BASLAT -> KALKIS -> ARAMA; devriyede hedef bulunur -> TAKIP.
  3. Takipte araçla gerçek hedef arasındaki yatay mesafe istenen mesafe
     (8 m) çevresinde kalır.
  4. Hedef gizlenir -> iz düşer -> ARAMA'ya dönülür.
  5. Odometri kesilir -> ACIL; geri gelince -> EVE_DONUS -> INIS -> BEKLE,
     araç evin 2 m yakınında yere iner.
"""

import math
import statistics
import time
import unittest

import launch
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import PointStamped
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from otonom_arayuz.msg import GorevDurumu
from otonom_arayuz.srv import GorevKomutu
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

TAKIP_MESAFESI = 8.0


@pytest.mark.launch_test
def generate_test_description():
    yigin = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('otonom_bringup'), 'launch', 'simulasyon.launch.py']
            )
        )
    )
    return launch.LaunchDescription([yigin, launch_testing.actions.ReadyToTest()])


class TestGorevAkisi(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.dugum = rclpy.create_node('gorev_akisi_testi')
        self.durum = None
        self.gorulen = []
        self.odom = None
        self.gercek = None
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        self.dugum.create_subscription(GorevDurumu, 'gorev/durum', self._durum_geldi, kalici)
        self.dugum.create_subscription(Odometry, 'odom', self._odom_geldi, qos_profile_sensor_data)
        self.dugum.create_subscription(PointStamped, 'hedef/gercek', self._gercek_geldi, 10)
        self.komut = self.dugum.create_client(GorevKomutu, 'gorev/komut')

    def tearDown(self):
        self.dugum.destroy_node()

    # --- yardımcılar -------------------------------------------------------

    def _durum_geldi(self, m):
        if self.durum is None or self.durum.durum != m.durum:
            self.gorulen.append(m.durum_adi)
        self.durum = m

    def _odom_geldi(self, m):
        self.odom = m

    def _gercek_geldi(self, m):
        self.gercek = m

    def _don(self, sure):
        son = time.monotonic() + sure
        while time.monotonic() < son:
            rclpy.spin_once(self.dugum, timeout_sec=0.05)

    def _bekle(self, kosul, sure, aciklama):
        son = time.monotonic() + sure
        while time.monotonic() < son:
            rclpy.spin_once(self.dugum, timeout_sec=0.05)
            if kosul():
                return
        ad = self.durum.durum_adi if self.durum else None
        self.fail(f'{sure:.0f} s icinde olmadi: {aciklama} '
                  f'(son durum {ad}, gorulenler {self.gorulen})')

    def _durumda(self, d):
        return self.durum is not None and self.durum.durum == d

    def _komut(self, komut):
        self.assertTrue(self.komut.wait_for_service(timeout_sec=20.0))
        f = self.komut.call_async(GorevKomutu.Request(komut=komut))
        self._bekle(f.done, 5.0, 'komut yaniti')
        return f.result()

    def _bool_param(self, dugum, ad, deger):
        istemci = self.dugum.create_client(SetParameters, f'/{dugum}/set_parameters')
        self.assertTrue(istemci.wait_for_service(timeout_sec=10.0))
        p = Parameter(name=ad, value=ParameterValue(type=ParameterType.PARAMETER_BOOL,
                                                     bool_value=deger))
        f = istemci.call_async(SetParameters.Request(parameters=[p]))
        self._bekle(f.done, 5.0, f'{dugum}.{ad} parametresi')
        self.assertTrue(f.result().results[0].successful)
        self.dugum.destroy_client(istemci)

    def _yatay_mesafe(self):
        a = self.odom.pose.pose.position
        h = self.gercek.point
        return math.hypot(a.x - h.x, a.y - h.y)

    # --- test --------------------------------------------------------------

    def test_tam_gorev(self):
        self._bekle(lambda: self._durumda(GorevDurumu.BEKLE), 30.0, 'gorev yoneticisi aktif')
        self._bekle(lambda: self.odom is not None, 10.0, 'odometri')
        # Testin odometriyi görmesi yetmez: görev yöneticisi de görmüş olmalı,
        # yoksa yavaş makinede BASLAT "odometri yok" diye reddedilir.
        self._bekle(lambda: self.durum.odometri_saglikli, 10.0,
                    'gorev yoneticisinde odometri saglikli')

        yanit = self._komut(GorevKomutu.Request.BASLAT)
        self.assertTrue(yanit.kabul, yanit.mesaj)
        self.assertEqual(yanit.durum, GorevDurumu.KALKIS)

        # Uçarken ikinci BASLAT reddedilmeli.
        yanit = self._komut(GorevKomutu.Request.BASLAT)
        self.assertFalse(yanit.kabul)

        self._bekle(lambda: self._durumda(GorevDurumu.TAKIP), 90.0, 'hedef bulunup takibe gecildi')
        self.assertIn('ARAMA', self.gorulen)

        # Yerleşme, sonra ölçüm.
        self._don(6.0)
        mesafeler = []
        son = time.monotonic() + 10.0
        while time.monotonic() < son:
            rclpy.spin_once(self.dugum, timeout_sec=0.05)
            self.assertTrue(self._durumda(GorevDurumu.TAKIP),
                            f'takip koptu: {self.gorulen}')
            if self.odom is not None and self.gercek is not None:
                mesafeler.append(self._yatay_mesafe())
        self.assertGreater(len(mesafeler), 50)
        ortanca = statistics.median(mesafeler)
        print(f'takip: ortanca yatay mesafe {ortanca:.2f} m, '
              f'en az {min(mesafeler):.2f}, en cok {max(mesafeler):.2f}')
        self.assertLess(abs(ortanca - TAKIP_MESAFESI), 3.0)
        self.assertGreater(min(mesafeler), 2.0)  # hedefin üstüne binmedi

        # Hedef gizlenir: iz düşer, aramaya dönülür.
        self._bool_param('hedef_sim', 'gorunur', False)
        self._bekle(lambda: self._durumda(GorevDurumu.ARAMA), 10.0, 'hedef kaybinda aramaya donus')

        # Odometri kesilir: ACIL; geri gelir: EVE_DONUS.
        self._bool_param('arac_sim', 'odom_kesintisi', True)
        self._bekle(lambda: self._durumda(GorevDurumu.ACIL), 5.0, 'odometri kaybinda ACIL')
        yanit = self._komut(GorevKomutu.Request.IPTAL)
        self.assertFalse(yanit.kabul, 'ACIL durumunda kor inis kabul edilmemeli')
        self._bool_param('arac_sim', 'odom_kesintisi', False)
        self._bekle(lambda: self._durumda(GorevDurumu.EVE_DONUS), 5.0, 'odometri donunce eve donus')

        # Eve döner ve iner.
        self._bekle(lambda: self._durumda(GorevDurumu.BEKLE), 90.0, 'eve inis')
        self.assertIn('INIS', self.gorulen)
        self._don(0.5)
        p = self.odom.pose.pose.position
        print(f'inis noktasi: ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}), durumlar: {self.gorulen}')
        self.assertLess(math.hypot(p.x, p.y), 2.0)
        self.assertLess(p.z, 0.5)
