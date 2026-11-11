#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "otonom_cekirdek/iz_takipci.hpp"

using namespace otonom;

namespace {

// Durağan hedefte onaylanmış bir iz kurar; son ölçüm zamanını döner.
double onayliIzKur(IzTakipci& t, double x, double y, int adet = 20) {
  double zaman = 0.0;
  for (int i = 0; i < adet; ++i) {
    zaman = 0.1 * i;
    t.olcumIsle(zaman, x, y);
  }
  return zaman;
}

}  // namespace

TEST(SabitHizEkseni, OngoruKovaryansiBuyutur) {
  SabitHizEkseni e;
  e.baslat(0.0, 0.25, 25.0);
  const double once = e.konumVaryansi();
  e.ongor(0.5, 2.0);
  EXPECT_GT(e.konumVaryansi(), once);
  EXPECT_GT(e.kovaryans(), 0.0);
}

TEST(SabitHizEkseni, SifirVeNegatifDtDurumuDegistirmez) {
  SabitHizEkseni e;
  e.baslat(3.0, 1.0, 1.0);
  e.ongor(0.0, 2.0);
  e.ongor(-1.0, 2.0);
  EXPECT_DOUBLE_EQ(e.konum(), 3.0);
  EXPECT_DOUBLE_EQ(e.konumVaryansi(), 1.0);
}

TEST(SabitHizEkseni, GurultuluSabitHizaYakinsar) {
  std::mt19937 rng(7);
  std::normal_distribution<double> n(0.0, 0.5);
  SabitHizEkseni e;
  e.baslat(0.0, 0.25, 25.0);
  const double v = 3.0, dt = 0.1, r = 0.25;
  for (int i = 1; i <= 200; ++i) {
    e.ongor(dt, 0.5);
    e.guncelle(v * dt * i + n(rng), r);
  }
  EXPECT_NEAR(e.hiz(), v, 0.3);
  EXPECT_NEAR(e.konum(), v * dt * 200, 0.6);
  // Kestirim tek ölçümden daha kesin olmalı.
  EXPECT_LT(e.konumVaryansi(), r);
}

TEST(IzTakipci, UcIsabetteOnaylanir) {
  IzTakipci t;
  EXPECT_EQ(t.durum(), IzDurumu::Yok);
  t.olcumIsle(0.0, 5.0, 5.0);
  EXPECT_EQ(t.durum(), IzDurumu::Aday);
  t.olcumIsle(0.1, 5.1, 4.9);
  EXPECT_EQ(t.durum(), IzDurumu::Aday);
  t.olcumIsle(0.2, 5.0, 5.1);
  EXPECT_EQ(t.durum(), IzDurumu::Onayli);
  EXPECT_EQ(t.kestirim().izNo, 0);
}

TEST(IzTakipci, AykiriOlcumOnayliIziBozmaz) {
  IzTakipci t;
  const double son = onayliIzKur(t, 0.0, 0.0);
  ASSERT_EQ(t.durum(), IzDurumu::Onayli);
  EXPECT_FALSE(t.olcumIsle(son + 0.1, 30.0, 0.0));
  EXPECT_EQ(t.reddedilen(), 1u);
  EXPECT_EQ(t.durum(), IzDurumu::Onayli);
  EXPECT_NEAR(t.kestirim().x, 0.0, 0.2);
}

TEST(IzTakipci, OlcumKesilinceOngoruSonraDuser) {
  IzTakipci t;
  const double son = onayliIzKur(t, 1.0, 2.0);
  t.zamanIlerlet(son + 0.2);
  EXPECT_EQ(t.durum(), IzDurumu::Onayli);
  t.zamanIlerlet(son + 0.5);
  EXPECT_EQ(t.durum(), IzDurumu::Ongoru);
  EXPECT_NEAR(t.kestirim().sonOlcumdenBeri, 0.5, 1e-9);
  t.zamanIlerlet(son + 2.5);
  EXPECT_EQ(t.durum(), IzDurumu::Yok);
}

TEST(IzTakipci, OngorudeykenOlcumGelirseYenidenOnaylanir) {
  // 2 m/s ile +x yönünde giden hedef; 1 s boşluktan sonra beklenen yerde ölçülür.
  IzTakipci t;
  double zaman = 0.0;
  for (int i = 0; i < 30; ++i) {
    zaman = 0.1 * i;
    t.olcumIsle(zaman, 2.0 * zaman, 0.0);
  }
  t.zamanIlerlet(zaman + 1.0);
  ASSERT_EQ(t.durum(), IzDurumu::Ongoru);
  const auto k = t.kestirim();
  EXPECT_NEAR(k.vx, 2.0, 0.2);
  EXPECT_NEAR(k.x, 2.0 * (zaman + 1.0), 0.5);  // ölçümsüz ilerleyen öngörü
  EXPECT_TRUE(t.olcumIsle(zaman + 1.0, 2.0 * (zaman + 1.0), 0.0));
  EXPECT_EQ(t.durum(), IzDurumu::Onayli);
  EXPECT_EQ(t.kestirim().izNo, 0);  // aynı iz sürdü
}

TEST(IzTakipci, AdayZamanAsimindaDuser) {
  IzTakipci t;
  t.olcumIsle(0.0, 0.0, 0.0);
  t.zamanIlerlet(1.0);
  EXPECT_EQ(t.durum(), IzDurumu::Yok);
}

TEST(IzTakipci, TekIsabetliAdayUzaktakiOlcumleYenidenBaslar) {
  IzTakipci t;
  t.olcumIsle(0.0, 0.0, 0.0);
  EXPECT_TRUE(t.olcumIsle(0.1, 50.0, 50.0));
  EXPECT_EQ(t.durum(), IzDurumu::Aday);
  EXPECT_EQ(t.kestirim().izNo, 1);
  EXPECT_NEAR(t.kestirim().x, 50.0, 1e-9);
}

TEST(IzTakipci, DusenIzinYerineYeniIzNumarasi) {
  IzTakipci t;
  const double son = onayliIzKur(t, 0.0, 0.0);
  t.zamanIlerlet(son + 3.0);
  ASSERT_EQ(t.durum(), IzDurumu::Yok);
  t.olcumIsle(son + 3.1, 10.0, 10.0);
  EXPECT_EQ(t.durum(), IzDurumu::Aday);
  EXPECT_EQ(t.kestirim().izNo, 1);
}

TEST(IzTakipci, KapiOngoruBoyuncaGenisler) {
  // Uzun boşlukta belirsizlik büyür; aynı sapma kısa boşlukta reddedilir,
  // uzun boşlukta kabul edilir.
  IzTakipci kisa, uzun;
  const double son = onayliIzKur(kisa, 0.0, 0.0);
  onayliIzKur(uzun, 0.0, 0.0);
  EXPECT_FALSE(kisa.olcumIsle(son + 0.1, 4.0, 0.0));
  EXPECT_TRUE(uzun.olcumIsle(son + 1.5, 4.0, 0.0));
}
