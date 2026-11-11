"""iha-takip UDP köprüsü: altın baytlar doğru ROS mesajına dönüşmeli, bozuk
datagram yayınlanmamalı."""

import socket
import struct
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from otonom_arayuz.msg import KameraHedefi

PORT = 57411

# yer-istasyonu-qt, iha-takip ve otonom_cekirdek testlerindeki altın dizi.
ALTIN_V2 = bytes([
    0xA5, 0x5A, 0x02, 0x03, 0x07, 0x00, 0x00, 0x00, 0x40, 0x42, 0x0F, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0xCD, 0xCC, 0x4C, 0x3D, 0x0A, 0xD7, 0xA3, 0xBC,
    0x66, 0x66, 0x66, 0x3F, 0x04, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00,
    0x80, 0x3E, 0xCD, 0xCC, 0x4C, 0x3D, 0x0A, 0xD7, 0x23, 0x3D, 0xA1, 0xD3])


def bozuk():
    """Sıra numarası 99 yapılmış, CRC düzeltilmemiş kopya."""
    b = bytearray(ALTIN_V2)
    b[4:8] = struct.pack('<I', 99)
    return bytes(b)


@pytest.mark.launch_test
def generate_test_description():
    kopru = launch_ros.actions.Node(
        package='otonom_dugumler',
        executable='hedef_kopru',
        name='hedef_kopru',
        parameters=[{'port': PORT}],
        output='screen',
    )
    return launch.LaunchDescription([kopru, launch_testing.actions.ReadyToTest()])


class TestHedefKopru(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_altin_ve_bozuk(self):
        dugum = rclpy.create_node('kopru_testi')
        gelen = []
        dugum.create_subscription(KameraHedefi, 'kamera/hedef', gelen.append, 10)
        soket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            son = time.monotonic() + 20.0
            while not gelen and time.monotonic() < son:
                soket.sendto(bozuk(), ('127.0.0.1', PORT))
                soket.sendto(ALTIN_V2, ('127.0.0.1', PORT))
                bitis = time.monotonic() + 0.3
                while time.monotonic() < bitis:
                    rclpy.spin_once(dugum, timeout_sec=0.05)
            self.assertTrue(gelen, 'kopru hic mesaj yayinlamadi')
            # Birkaç tur daha bozuk gönder: hiçbiri yayınlanmamalı.
            for _ in range(5):
                soket.sendto(bozuk(), ('127.0.0.1', PORT))
            bitis = time.monotonic() + 1.0
            while time.monotonic() < bitis:
                rclpy.spin_once(dugum, timeout_sec=0.05)
        finally:
            soket.close()
            dugum.destroy_node()

        self.assertTrue(all(m.sira == 7 for m in gelen), [m.sira for m in gelen])
        m = gelen[0]
        self.assertTrue(m.gecerli)
        self.assertTrue(m.olculdu)
        self.assertEqual(m.takip_no, 3)
        self.assertAlmostEqual(m.azimut_hatasi, 0.05, places=6)
        self.assertAlmostEqual(m.elevasyon_hatasi, -0.02, places=6)
        self.assertAlmostEqual(m.skor, 0.9, places=6)
        self.assertEqual(m.hat_gecikmesi_us, 4100)
        self.assertTrue(m.kutu_var)
        self.assertAlmostEqual(m.kutu_cx, 0.5, places=6)
        self.assertAlmostEqual(m.kutu_cy, 0.25, places=6)
        self.assertEqual(m.header.frame_id, 'kamera')
