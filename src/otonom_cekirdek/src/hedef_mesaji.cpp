#include "otonom_cekirdek/hedef_mesaji.hpp"

#include <cstring>

namespace otonom::hedef_mesaji {

namespace {

template <class T>
void yaz(std::uint8_t* p, T v) {
  static_assert(sizeof(T) <= 8);
  std::uint64_t bitler = 0;
  std::memcpy(&bitler, &v, sizeof(T));
  for (std::size_t i = 0; i < sizeof(T); ++i) p[i] = static_cast<std::uint8_t>(bitler >> (8 * i));
}

template <class T>
T oku(const std::uint8_t* p) {
  std::uint64_t bitler = 0;
  for (std::size_t i = 0; i < sizeof(T); ++i) bitler |= static_cast<std::uint64_t>(p[i]) << (8 * i);
  T v;
  std::memcpy(&v, &bitler, sizeof(T));
  return v;
}

}  // namespace

std::uint16_t crc16Ccitt(const std::uint8_t* veri, std::size_t uzunluk) {
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < uzunluk; ++i) {
    crc = static_cast<std::uint16_t>(crc ^ (static_cast<std::uint16_t>(veri[i]) << 8));
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

std::optional<Mesaj> coz(const std::uint8_t* veri, std::size_t uzunluk) {
  if (uzunluk < 3 || veri[0] != 0xA5 || veri[1] != 0x5A) return std::nullopt;
  const std::uint8_t surum = veri[2];
  const std::size_t beklenen = surum == 1 ? kBoyutV1 : surum == 2 ? kBoyutV2 : 0;
  if (beklenen == 0 || uzunluk != beklenen) return std::nullopt;
  const std::size_t govde = beklenen - 2;
  if (oku<std::uint16_t>(veri + govde) != crc16Ccitt(veri, govde)) return std::nullopt;

  Mesaj m;
  m.surum = surum;
  m.gecerli = (veri[3] & 1) != 0;
  m.olculdu = (veri[3] & 2) != 0;
  m.sira = oku<std::uint32_t>(veri + 4);
  m.zamanUs = oku<std::uint64_t>(veri + 8);
  m.takipNo = oku<std::int32_t>(veri + 16);
  m.azimut = oku<float>(veri + 20);
  m.elevasyon = oku<float>(veri + 24);
  m.skor = oku<float>(veri + 28);
  m.gecikmeUs = oku<std::uint32_t>(veri + 32);
  if (surum == 2) {
    m.kutuCx = oku<float>(veri + 36);
    m.kutuCy = oku<float>(veri + 40);
    m.kutuW = oku<float>(veri + 44);
    m.kutuH = oku<float>(veri + 48);
    m.kutuVar = m.gecerli && m.kutuW > 0.f && m.kutuH > 0.f;
  }
  return m;
}

std::vector<std::uint8_t> kodlaV2(const Mesaj& m) {
  std::vector<std::uint8_t> b(kBoyutV2, 0);
  b[0] = 0xA5;
  b[1] = 0x5A;
  b[2] = 2;
  b[3] = static_cast<std::uint8_t>((m.gecerli ? 1 : 0) | (m.olculdu ? 2 : 0));
  yaz(&b[4], m.sira);
  yaz(&b[8], m.zamanUs);
  yaz(&b[16], m.takipNo);
  yaz(&b[20], m.azimut);
  yaz(&b[24], m.elevasyon);
  yaz(&b[28], m.skor);
  yaz(&b[32], m.gecikmeUs);
  yaz(&b[36], m.kutuCx);
  yaz(&b[40], m.kutuCy);
  yaz(&b[44], m.kutuW);
  yaz(&b[48], m.kutuH);
  yaz(&b[52], crc16Ccitt(b.data(), 52));
  return b;
}

}  // namespace otonom::hedef_mesaji
