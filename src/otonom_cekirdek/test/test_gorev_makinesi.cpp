#include <gtest/gtest.h>

#include <initializer_list>
#include <map>
#include <utility>

#include "otonom_cekirdek/gorev_makinesi.hpp"

using namespace otonom;

namespace {

// Makineyi verilen olay dizisiyle istenen aşamaya getirir.
GorevMakinesi getir(std::initializer_list<Olay> olaylar) {
  GorevMakinesi m;
  for (Olay o : olaylar) EXPECT_TRUE(m.olay(o).gecerli) << olayAdi(o);
  return m;
}

GorevMakinesi asamada(Asama hedef) {
  switch (hedef) {
    case Asama::Bekle: return GorevMakinesi{};
    case Asama::Kalkis: return getir({Olay::Baslat});
    case Asama::Arama: return getir({Olay::Baslat, Olay::NoktayaUlasildi});
    case Asama::Takip: return getir({Olay::Baslat, Olay::NoktayaUlasildi, Olay::HedefOnaylandi});
    case Asama::EveDonus: return getir({Olay::Baslat, Olay::EveDon});
    case Asama::Inis: return getir({Olay::Baslat, Olay::Iptal});
    case Asama::Acil: return getir({Olay::Baslat, Olay::OdometriKoptu});
  }
  return GorevMakinesi{};
}

constexpr Asama kAsamalar[] = {Asama::Bekle,    Asama::Kalkis, Asama::Arama, Asama::Takip,
                               Asama::EveDonus, Asama::Inis,   Asama::Acil};
constexpr Olay kOlaylar[] = {Olay::Baslat,         Olay::Iptal,          Olay::EveDon,
                             Olay::NoktayaUlasildi, Olay::HedefOnaylandi, Olay::HedefKayboldu,
                             Olay::OdometriKoptu,   Olay::OdometriGeldi};

}  // namespace

TEST(GorevMakinesi, TamGorevAkisi) {
  GorevMakinesi m;
  EXPECT_EQ(m.asama(), Asama::Bekle);
  EXPECT_EQ(m.olay(Olay::Baslat).sonraki, Asama::Kalkis);
  EXPECT_EQ(m.olay(Olay::NoktayaUlasildi).sonraki, Asama::Arama);
  EXPECT_EQ(m.olay(Olay::NoktayaUlasildi).sonraki, Asama::Arama);  // sonraki devriye noktası
  EXPECT_EQ(m.olay(Olay::HedefOnaylandi).sonraki, Asama::Takip);
  EXPECT_EQ(m.olay(Olay::HedefKayboldu).sonraki, Asama::Arama);
  EXPECT_EQ(m.olay(Olay::HedefOnaylandi).sonraki, Asama::Takip);
  EXPECT_EQ(m.olay(Olay::EveDon).sonraki, Asama::EveDonus);
  EXPECT_EQ(m.olay(Olay::NoktayaUlasildi).sonraki, Asama::Inis);
  EXPECT_EQ(m.olay(Olay::NoktayaUlasildi).sonraki, Asama::Bekle);
}

TEST(GorevMakinesi, OdometriKopuncaAcilDonunceEveDonus) {
  auto m = asamada(Asama::Takip);
  auto g = m.olay(Olay::OdometriKoptu);
  EXPECT_TRUE(g.gecerli);
  EXPECT_EQ(g.onceki, Asama::Takip);
  EXPECT_EQ(m.asama(), Asama::Acil);
  // ACIL'de iptal kör iniş olur: kabul edilmez.
  EXPECT_FALSE(m.olay(Olay::Iptal).gecerli);
  EXPECT_FALSE(m.olay(Olay::EveDon).gecerli);
  EXPECT_EQ(m.olay(Olay::OdometriGeldi).sonraki, Asama::EveDonus);
}

TEST(GorevMakinesi, YerdeykenOdometriKaybiYokSayilir) {
  GorevMakinesi m;
  EXPECT_FALSE(m.olay(Olay::OdometriKoptu).gecerli);
  EXPECT_EQ(m.asama(), Asama::Bekle);
}

TEST(GorevMakinesi, GecersizOlayDurumuDegistirmez) {
  auto m = asamada(Asama::Arama);
  const auto g = m.olay(Olay::Baslat);
  EXPECT_FALSE(g.gecerli);
  EXPECT_EQ(g.onceki, Asama::Arama);
  EXPECT_EQ(g.sonraki, Asama::Arama);
  EXPECT_EQ(m.asama(), Asama::Arama);
}

// Bütün (aşama, olay) çiftleri: tabloda olmayan her çift geçersiz olmalı.
TEST(GorevMakinesi, GecisTablosuTam) {
  const std::map<std::pair<Asama, Olay>, Asama> tablo = {
      {{Asama::Bekle, Olay::Baslat}, Asama::Kalkis},
      {{Asama::Kalkis, Olay::Iptal}, Asama::Inis},
      {{Asama::Kalkis, Olay::EveDon}, Asama::EveDonus},
      {{Asama::Kalkis, Olay::NoktayaUlasildi}, Asama::Arama},
      {{Asama::Kalkis, Olay::OdometriKoptu}, Asama::Acil},
      {{Asama::Arama, Olay::Iptal}, Asama::Inis},
      {{Asama::Arama, Olay::EveDon}, Asama::EveDonus},
      {{Asama::Arama, Olay::NoktayaUlasildi}, Asama::Arama},
      {{Asama::Arama, Olay::HedefOnaylandi}, Asama::Takip},
      {{Asama::Arama, Olay::OdometriKoptu}, Asama::Acil},
      {{Asama::Takip, Olay::Iptal}, Asama::Inis},
      {{Asama::Takip, Olay::EveDon}, Asama::EveDonus},
      {{Asama::Takip, Olay::HedefKayboldu}, Asama::Arama},
      {{Asama::Takip, Olay::OdometriKoptu}, Asama::Acil},
      {{Asama::EveDonus, Olay::Iptal}, Asama::Inis},
      {{Asama::EveDonus, Olay::NoktayaUlasildi}, Asama::Inis},
      {{Asama::EveDonus, Olay::OdometriKoptu}, Asama::Acil},
      {{Asama::Inis, Olay::NoktayaUlasildi}, Asama::Bekle},
      {{Asama::Inis, Olay::OdometriKoptu}, Asama::Acil},
      {{Asama::Acil, Olay::OdometriGeldi}, Asama::EveDonus},
  };
  for (Asama a : kAsamalar) {
    for (Olay o : kOlaylar) {
      auto m = asamada(a);
      ASSERT_EQ(m.asama(), a);
      const auto g = m.olay(o);
      const auto it = tablo.find({a, o});
      if (it == tablo.end()) {
        EXPECT_FALSE(g.gecerli) << asamaAdi(a) << " + " << olayAdi(o);
        EXPECT_EQ(m.asama(), a);
      } else {
        EXPECT_TRUE(g.gecerli) << asamaAdi(a) << " + " << olayAdi(o);
        EXPECT_EQ(m.asama(), it->second) << asamaAdi(a) << " + " << olayAdi(o);
      }
    }
  }
}

TEST(GorevMakinesi, AsamaDegerleriMesajSabitleriyleAyni) {
  // otonom_arayuz/msg/GorevDurumu: BEKLE=0 ... ACIL=6
  EXPECT_EQ(static_cast<int>(Asama::Bekle), 0);
  EXPECT_EQ(static_cast<int>(Asama::Takip), 3);
  EXPECT_EQ(static_cast<int>(Asama::Acil), 6);
  EXPECT_STREQ(asamaAdi(Asama::EveDonus), "EVE_DONUS");
}
