#include "otonom_cekirdek/gorev_makinesi.hpp"

#include <optional>

namespace otonom {

Gecis GorevMakinesi::olay(Olay o) {
  const Asama once = a_;
  std::optional<Asama> yeni;
  switch (o) {
    case Olay::Baslat:
      if (a_ == Asama::Bekle) yeni = Asama::Kalkis;
      break;
    case Olay::Iptal:
      // ACIL'de konum bilinmiyor: kör iniş yerine odometrinin dönmesi beklenir.
      if (havada(a_) && a_ != Asama::Inis && a_ != Asama::Acil) yeni = Asama::Inis;
      break;
    case Olay::EveDon:
      if (a_ == Asama::Kalkis || a_ == Asama::Arama || a_ == Asama::Takip) yeni = Asama::EveDonus;
      break;
    case Olay::NoktayaUlasildi:
      switch (a_) {
        case Asama::Kalkis: yeni = Asama::Arama; break;
        case Asama::Arama: yeni = Asama::Arama; break;
        case Asama::EveDonus: yeni = Asama::Inis; break;
        case Asama::Inis: yeni = Asama::Bekle; break;
        default: break;
      }
      break;
    case Olay::HedefOnaylandi:
      if (a_ == Asama::Arama) yeni = Asama::Takip;
      break;
    case Olay::HedefKayboldu:
      if (a_ == Asama::Takip) yeni = Asama::Arama;
      break;
    case Olay::OdometriKoptu:
      if (havada(a_) && a_ != Asama::Acil) yeni = Asama::Acil;
      break;
    case Olay::OdometriGeldi:
      if (a_ == Asama::Acil) yeni = Asama::EveDonus;
      break;
  }
  if (!yeni) return {false, once, once};
  a_ = *yeni;
  return {true, once, a_};
}

const char* asamaAdi(Asama a) {
  switch (a) {
    case Asama::Bekle: return "BEKLE";
    case Asama::Kalkis: return "KALKIS";
    case Asama::Arama: return "ARAMA";
    case Asama::Takip: return "TAKIP";
    case Asama::EveDonus: return "EVE_DONUS";
    case Asama::Inis: return "INIS";
    case Asama::Acil: return "ACIL";
  }
  return "?";
}

const char* olayAdi(Olay o) {
  switch (o) {
    case Olay::Baslat: return "Baslat";
    case Olay::Iptal: return "Iptal";
    case Olay::EveDon: return "EveDon";
    case Olay::NoktayaUlasildi: return "NoktayaUlasildi";
    case Olay::HedefOnaylandi: return "HedefOnaylandi";
    case Olay::HedefKayboldu: return "HedefKayboldu";
    case Olay::OdometriKoptu: return "OdometriKoptu";
    case Olay::OdometriGeldi: return "OdometriGeldi";
  }
  return "?";
}

}  // namespace otonom
