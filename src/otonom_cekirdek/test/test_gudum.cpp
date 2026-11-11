#include <gtest/gtest.h>

#include <cmath>

#include "otonom_cekirdek/gudum.hpp"

using namespace otonom;

TEST(Gudum, HizKomutuAzamiHizlaSinirlanirYonKorunur) {
  const Vec3 v = hizKomutu({0, 0, 0}, {30, 40, 0}, 8.0, 1.0);
  EXPECT_NEAR(uzunluk(v), 8.0, 1e-9);
  EXPECT_NEAR(v.x / v.y, 30.0 / 40.0, 1e-9);
}

TEST(Gudum, YakindaOrantili) {
  const Vec3 v = hizKomutu({1, 1, 10}, {1.5, 1, 9}, 8.0, 1.2);
  EXPECT_NEAR(v.x, 0.6, 1e-9);
  EXPECT_NEAR(v.y, 0.0, 1e-9);
  EXPECT_NEAR(v.z, -1.2, 1e-9);
}

TEST(Gudum, HedefteSifir) {
  const Vec3 v = hizKomutu({2, 3, 4}, {2, 3, 4}, 8.0, 1.0);
  EXPECT_DOUBLE_EQ(uzunluk(v), 0.0);
}

TEST(Gudum, TakipNoktasiOngorulenHedeftenIstenenUzaklikta) {
  const Vec3 hedef{10, 0, 0}, hiz{2, 0, 0}, arac{0, 0, 15};
  const Vec3 p = takipNoktasi(hedef, hiz, arac, 8.0, 12.0, 1.0);
  // Öngörülen hedef (12, 0); araç -x tarafında, nokta (4, 0, 12).
  EXPECT_NEAR(p.x, 4.0, 1e-9);
  EXPECT_NEAR(p.y, 0.0, 1e-9);
  EXPECT_NEAR(p.z, 12.0, 1e-9);
  EXPECT_NEAR(yatayMesafe(p, Vec3{12, 0, 0}), 8.0, 1e-9);
}

TEST(Gudum, AracHedefinUstundeyseTanimliYon) {
  const Vec3 p = takipNoktasi({5, 5, 0}, {0, 0, 0}, {5, 5, 20}, 8.0, 12.0, 1.0);
  EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y));
  EXPECT_NEAR(yatayMesafe(p, Vec3{5, 5, 0}), 8.0, 1e-9);
}
