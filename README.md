# otonom-ros2

ROS 2 Jazzy ve C++17 ile yazılmış küçük bir otonom arama-takip yığını. Bir çok rotorlu
araç bir alanı devriye eder. Yerdeki hareketli hedef sensör menziline girince gürültülü
tespitlerden bir iz kurulur, iz onaylanınca araç hedefi belli bir mesafeden izler. Hedef
kaybolursa aramaya döner, odometri kesilirse acil duruma geçer, komutla eve dönüp iner.
Araç, hedef ve sensör simülasyondur. Gerçek bir otopilot ya da Gazebo yoktur.

[iha-takip](https://github.com/l4NGEL/iha-takip) görüntü hattının UDP hedef mesajını ROS
konusuna çeviren bir köprü de var. [yer-istasyonu-qt](https://github.com/l4NGEL/yer-istasyonu-qt)
aynı mesajı Qt tarafında çözüyor. Üç depo da aynı altın bayt dizisiyle sınanıyor.

## Paketler

| Paket | İçerik |
|---|---|
| `otonom_arayuz` | `Hedef`, `KameraHedefi`, `GorevDurumu` mesajları, `GorevKomutu` servisi, `NoktayaGit` eylemi |
| `otonom_cekirdek` | ROS'a bağlı olmayan C++ kütüphanesi: Kalman iz takipçisi, görev durum makinesi, güdüm, UDP mesaj çözücü. gtest ile sınanır |
| `otonom_dugumler` | Araç ve hedef simülasyonu, takip, navigasyon (bileşenler), görev yöneticisi (lifecycle), UDP köprüsü |
| `otonom_bringup` | Launch dosyası, parametreler, uçtan uca `launch_testing` testleri |

Mantığı çekirdekte, ROS'u düğümlerde tuttum. Takipçinin ya da durum makinesinin doğruluğu
ROS ayağa kaldırmadan, milisaniyeler içinde sınanabiliyor. Düğümler yalnızca konu, zaman
ve parametre işini yapıyor.

## Mimari

```
              ┌──────────────── otonom_konteyner (süreç içi iletişim) ───────────────┐
              │                                                                      │
  cmd_vel ───▶│ arac_sim ──odom──┬──────────────▶ hedef_sim ──hedef/tespit──▶ takip  │
              │   ▲  (TF)        │                (gürültü, kaçırma, aykırı)    │     │
              │   │              ▼                                     hedef/izlenen │
              │   └─cmd_vel── navigasyon ◀── NoktayaGit (eylem) ──┐            │     │
              └───────────────────────────────────────────────────┼────────────┼─────┘
                                                                  │            │
                     gorev/komut (servis) ──▶ gorev_yonetici ─────┘◀───────────┘
                                              (lifecycle)  ──▶ gorev/durum (transient_local)

  iha-takip ──UDP 5700──▶ hedef_kopru ──▶ kamera/hedef      (isteğe bağlı, kopru:=true)
```

### Takipçi

Her eksen için ayrı bir sabit hız Kalman süzgeci kullanılıyor (konum ve hız, ivme beyaz
gürültü kabul ediliyor). x ve y'nin gürültüleri bağımsız olduğundan kovaryans blok köşegen
kalıyor ve sonuç 4×4 süzgeçle aynı. Gelen ölçüm önce bir kapıdan geçiyor: iki eksenin
normalize yenilik karelerinin toplamı (2 serbestlik dereceli Mahalanobis d²) 9,21'i aşarsa
ölçüm atılıyor. Böylece simülasyondaki 8 m uzağa düşen aykırı tespitler izi bozmuyor.

İzin yaşam döngüsü şöyle: `ADAY` → (3 isabet) → `ONAYLI` → (0,35 s ölçüm yok) → `ONGORU`
→ (2 s ölçüm yok) → iz düşer. Öngörü sırasında belirsizlik büyüdüğü için kapı da genişliyor.
Kısa bir boşluktan sonra gelen ölçüm reddedilmiyor, aynı iz devam ediyor. Süzgeç ayarları
çalışırken `ros2 param set` ile değiştirilebiliyor. Tutarsız bir ayar (ör. öngörü eşiği azami
öngörüden büyük) reddediliyor.

### Görev yöneticisi

`rclcpp_lifecycle` düğümü. `configure` parametreleri okuyup doğruluyor; devriye listesi
bozuksa geçiş başarısız oluyor. Ardından yayıncıları, aboneleri, servisi ve eylem istemcisini
kuruyor. `activate` karar döngüsünü başlatıyor. Launch dosyası bu iki geçişi olaylarla sırayla
yapıyor. Aktif değilken gelen komutlar reddediliyor.

```
BEKLE ─Baslat─▶ KALKIS ─ulaşıldı─▶ ARAMA ⟲ (sonraki devriye noktası)
ARAMA ─hedef onaylandı─▶ TAKIP ─hedef 3 s onaylanmadı─▶ ARAMA
KALKIS/ARAMA/TAKIP ─EveDon─▶ EVE_DONUS ─ulaşıldı─▶ INIS ─ulaşıldı─▶ BEKLE
havada ─Iptal─▶ INIS (bulunduğu yere)
havada ─odometri koptu─▶ ACIL ─odometri geldi─▶ EVE_DONUS
```

`ACIL` durumunda iptal komutu kabul edilmiyor: konum bilinmiyorken kör iniş yapmak yerine
araç frenleyip odometrinin dönmesini bekliyor. Bütün (durum, olay) çiftleri bir tablo
testiyle sınanıyor; tabloda olmayan her çift durumu değiştirmemeli.

### Navigasyon ve eylem iptali

`NoktayaGit` eylem sunucusu `cmd_vel`'in tek yayıncısı. Aynı anda tek bir hedef yürütülüyor:
yeni hedef gelince eskisi `abort` ile kapatılıyor. Takipte görev yöneticisi hedef noktasını
saniyede 4 kez güncelliyor. Bu nokta, hedefin 1 s sonraki öngörülen konumundan araca doğru
8 m geride ve 12 m irtifada. Görev yöneticisi her gönderdiği hedefe bir nesil numarası
veriyor; yerine yenisi gönderilmiş ya da iptal edilmiş bir hedefin sonucunu yok sayıyor.
Odometri 0,5 s'den eskiyse navigasyon hedefi düşürüp sıfır hız yayınlıyor.

### QoS seçimleri

- `odom`: `SensorDataQoS` (best effort). Kaybolan eski bir konumun yeniden gönderilmesinin
  anlamı yok.
- `gorev/durum`: reliable + `transient_local`, derinlik 1. Sonradan bağlanan bir arayüz
  (ya da test) son durumu hemen alıyor.
- Simülasyon, takip ve navigasyon tek konteynerde `use_intra_process_comms` ile çalışıyor.
  Mesajlar bu düğümler arasında kopyalanmadan `unique_ptr` olarak geçiyor. Her bileşen
  `ros2 run otonom_dugumler <ad>` ile tek başına da çalışabiliyor.

## Çalıştırma

Docker ile (Linux, Windows, macOS):

```bash
docker build -t otonom-ros2 .
docker run --rm otonom-ros2          # bütün testler
```

Yerel ROS 2 Jazzy kurulumunda:

```bash
colcon build && source install/setup.bash
ros2 launch otonom_bringup simulasyon.launch.py
ros2 service call /gorev/komut otonom_arayuz/srv/GorevKomutu "{komut: 1}"   # BASLAT
ros2 topic echo /gorev/durum
ros2 param set /hedef_sim gorunur false          # hedefi sakla
ros2 param set /arac_sim odom_kesintisi true     # odometriyi kes
ros2 service call /gorev/komut otonom_arayuz/srv/GorevKomutu "{komut: 3}"   # EVE_DON
```

iha-takip köprüsüyle birlikte: `ros2 launch otonom_bringup simulasyon.launch.py kopru:=true`

## Testler

`colcon test` iki katmanda koşuyor:

- **28 gtest** (`otonom_cekirdek`): Kalman yakınsaması ve kovaryans, iz onayı ve düşmesi,
  aykırı ölçümün reddi, öngörüden geri dönüş, öngörüde kapının genişlemesi, durum makinesinin
  bütün geçiş tablosu, güdüm sınırları, UDP mesajının altın baytları ve bozuk datagramlar.
- **2 `launch_testing` senaryosu** (`otonom_bringup`):
  - `test_gorev_akisi`: bütün yığın gerçek zamanda çalışıyor. Sırasıyla kalkış, arama, hedefin
    bulunması, 10 s takip, hedefin saklanıp aramaya dönülmesi, odometri kesintisinde `ACIL`
    (bu sırada iptalin reddi), odometri dönünce eve dönüş ve iniş sınanıyor.
  - `test_hedef_kopru`: köprüye UDP ile altın baytlar ve CRC'si bozuk kopyalar gönderiliyor.
    Yalnız geçerli olanın, alanları doğru çevrilmiş olarak yayınlanması bekleniyor.

Docker'da üç ardışık koşudan ölçülenler:

| | 1 | 2 | 3 |
|---|---|---|---|
| Takipte araç–gerçek hedef yatay mesafesi, ortanca (istenen 8 m) | 7,52 m | 7,65 m | 7,56 m |
| Aynı ölçümde en az / en çok | 6,54 / 9,05 | 6,58 / 9,31 | 6,51 / 9,20 |
| İniş noktasının eve uzaklığı | 0,98 m | 1,07 m | 0,98 m |
| Durum dizisi | BEKLE → KALKIS → ARAMA → TAKIP → ARAMA → ACIL → EVE_DONUS → INIS → BEKLE |||

Ortancanın 8 m'nin biraz altında kalması bekleniyor. Hedef çember çiziyor, takip noktası ise
hedefin düz çizgide 1 s sonraki konumundan hesaplanıyor. Gerçek hedef bu noktanın biraz
içinde kalıyor.

Geliştirirken bir hata yakaladım: ilk sürümde devriye alanın çevresini dolaşıyordu ve
uçtan uca test hedefi bazen bulamıyordu. Tanı loguna göre araç ile hedef aynı yönde, benzer
açısal hızla dönüyordu; araç hedefi hep karşı taraftan kaçırıyordu. Şimdiki devriyenin ilk
çizgisi hedef bölgesinin ortasından geçiyor. Araç bu çizgide hedefin x koordinatını mutlaka
geçtiği için o anda eğik mesafe en fazla ~18 m oluyor (menzil 25 m) ve tespit garanti.

## Sınırlar

- Araç kinematik bir model: tutum, rüzgâr, motor yok. Komut hız düzeyinde.
- Sensör konum ölçüyor. Gerçek bir kamera açı ölçer; köprüden gelen azimut/elevasyon
  hatası şu an takipçiye bağlı değil, yalnızca `kamera/hedef`'e yayınlanıyor.
- Zaman ROS saati (`use_sim_time` yok). Testler gerçek zamanda koşuyor, tam akış yaklaşık
  40 s sürüyor.
- Tek hedef izleniyor; çoklu hedef ilişkilendirmesi yok.
