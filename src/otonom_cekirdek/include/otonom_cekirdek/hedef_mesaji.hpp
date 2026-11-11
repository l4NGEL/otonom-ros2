#pragma once
// iha-takip görüntü hattının UDP hedef mesajı.
//
// Sabit uzunluklu, küçük endian, CRC-16/CCITT-FALSE korumalı datagram:
//   0  u8[2]  sihirli 0xA5 0x5A
//   2  u8     sürüm (1: 38 bayt, 2: 54 bayt)
//   3  u8     bayraklar: bit0 hedef geçerli, bit1 bu karede ölçüldü
//   4  u32    sıra no
//   8  u64    görüntü zaman damgası (µs, gönderenin saati)
//  16  i32    takip no (-1: hedef yok)
//  20  f32    azimut hatası (rad, + sağ)
//  24  f32    elevasyon hatası (rad, + yukarı)
//  28  f32    takip skoru
//  32  u32    görüntüden mesaja hat gecikmesi (µs)
//  -- yalnız sürüm 2 --
//  36  f32    kutu merkezi x / kare genişliği
//  40  f32    kutu merkezi y / kare yüksekliği
//  44  f32    kutu genişliği / kare genişliği
//  48  f32    kutu yüksekliği / kare yüksekliği
//  son 2 bayt: u16 CRC (önceki bütün baytlar)
//
// yer-istasyonu-qt'deki çözücüyle aynı biçim; uyum iki depoda da bulunan aynı
// altın bayt dizisiyle sınanır.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace otonom::hedef_mesaji {

constexpr std::size_t kBoyutV1 = 38;
constexpr std::size_t kBoyutV2 = 54;

struct Mesaj {
  std::uint8_t surum = 2;
  bool gecerli = false;
  bool olculdu = false;
  std::uint32_t sira = 0;
  std::uint64_t zamanUs = 0;
  std::int32_t takipNo = -1;
  float azimut = 0.f;
  float elevasyon = 0.f;
  float skor = 0.f;
  std::uint32_t gecikmeUs = 0;
  bool kutuVar = false;
  float kutuCx = 0.f, kutuCy = 0.f, kutuW = 0.f, kutuH = 0.f;
};

std::uint16_t crc16Ccitt(const std::uint8_t* veri, std::size_t uzunluk);

// Sihirli bayt, sürüm, uzunluk ya da CRC tutmazsa nullopt.
std::optional<Mesaj> coz(const std::uint8_t* veri, std::size_t uzunluk);

std::vector<std::uint8_t> kodlaV2(const Mesaj& m);

}  // namespace otonom::hedef_mesaji
