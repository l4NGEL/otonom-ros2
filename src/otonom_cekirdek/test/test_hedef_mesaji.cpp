#include <gtest/gtest.h>

#include <cstring>
#include <vector>

#include "otonom_cekirdek/hedef_mesaji.hpp"

using namespace otonom;

namespace {

// yer-istasyonu-qt ve iha-takip testlerindeki altın baytların aynısı
// (bağımsız bir Python struct gerçeklemesiyle üretildi).
const std::uint8_t kAltinV2[54] = {
    0xA5, 0x5A, 0x02, 0x03, 0x07, 0x00, 0x00, 0x00, 0x40, 0x42, 0x0F, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0xCD, 0xCC, 0x4C, 0x3D, 0x0A, 0xD7, 0xA3, 0xBC,
    0x66, 0x66, 0x66, 0x3F, 0x04, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00,
    0x80, 0x3E, 0xCD, 0xCC, 0x4C, 0x3D, 0x0A, 0xD7, 0x23, 0x3D, 0xA1, 0xD3};
const std::uint8_t kAltinV1[38] = {
    0xA5, 0x5A, 0x01, 0x01, 0x08, 0x00, 0x00, 0x00, 0x80, 0x84, 0x1E, 0x00, 0x00,
    0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x44, 0xE7};

}  // namespace

TEST(HedefMesaji, CrcBilinenVektor) {
  const char* s = "123456789";
  EXPECT_EQ(hedef_mesaji::crc16Ccitt(reinterpret_cast<const std::uint8_t*>(s), 9), 0x29B1);
}

TEST(HedefMesaji, AltinV2Cozulur) {
  const auto m = hedef_mesaji::coz(kAltinV2, sizeof kAltinV2);
  ASSERT_TRUE(m.has_value());
  EXPECT_EQ(m->surum, 2);
  EXPECT_TRUE(m->gecerli);
  EXPECT_TRUE(m->olculdu);
  EXPECT_EQ(m->sira, 7u);
  EXPECT_EQ(m->zamanUs, 1000000u);
  EXPECT_EQ(m->takipNo, 3);
  EXPECT_FLOAT_EQ(m->azimut, 0.05f);
  EXPECT_FLOAT_EQ(m->elevasyon, -0.02f);
  EXPECT_FLOAT_EQ(m->skor, 0.9f);
  EXPECT_EQ(m->gecikmeUs, 4100u);
  EXPECT_TRUE(m->kutuVar);
  EXPECT_FLOAT_EQ(m->kutuCx, 0.5f);
  EXPECT_FLOAT_EQ(m->kutuCy, 0.25f);
  EXPECT_FLOAT_EQ(m->kutuW, 0.05f);
  EXPECT_FLOAT_EQ(m->kutuH, 0.04f);
}

TEST(HedefMesaji, KodlayiciAltinBaytlariUretir) {
  const auto m = hedef_mesaji::coz(kAltinV2, sizeof kAltinV2);
  ASSERT_TRUE(m.has_value());
  const auto b = hedef_mesaji::kodlaV2(*m);
  ASSERT_EQ(b.size(), sizeof kAltinV2);
  EXPECT_EQ(0, std::memcmp(b.data(), kAltinV2, sizeof kAltinV2));
}

TEST(HedefMesaji, Surum1KutusuzCozulur) {
  const auto m = hedef_mesaji::coz(kAltinV1, sizeof kAltinV1);
  ASSERT_TRUE(m.has_value());
  EXPECT_EQ(m->surum, 1);
  EXPECT_TRUE(m->gecerli);
  EXPECT_FALSE(m->olculdu);
  EXPECT_EQ(m->sira, 8u);
  EXPECT_EQ(m->takipNo, -1);
  EXPECT_FALSE(m->kutuVar);
}

TEST(HedefMesaji, BozukCrcReddedilir) {
  std::vector<std::uint8_t> b(kAltinV2, kAltinV2 + sizeof kAltinV2);
  b[4] = 99;  // sıra no; CRC düzeltilmedi
  EXPECT_FALSE(hedef_mesaji::coz(b.data(), b.size()).has_value());
}

TEST(HedefMesaji, YanlisUzunlukSihirVeSurumReddedilir) {
  EXPECT_FALSE(hedef_mesaji::coz(kAltinV2, sizeof kAltinV2 - 1).has_value());
  EXPECT_FALSE(hedef_mesaji::coz(kAltinV2, 2).has_value());
  std::vector<std::uint8_t> b(kAltinV2, kAltinV2 + sizeof kAltinV2);
  b[0] = 0x00;
  EXPECT_FALSE(hedef_mesaji::coz(b.data(), b.size()).has_value());
  b[0] = 0xA5;
  b[2] = 3;
  EXPECT_FALSE(hedef_mesaji::coz(b.data(), b.size()).has_value());
}
