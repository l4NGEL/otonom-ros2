#pragma once
// Görev durum makinesi. Yalnızca geçiş kurallarını bilir; her durumda ne
// yapılacağı (hangi noktaya gidileceği) görev yöneticisi düğümündedir.
//
//   BEKLE --Baslat--> KALKIS --NoktayaUlasildi--> ARAMA (devriye)
//   ARAMA --NoktayaUlasildi--> ARAMA (sonraki devriye noktası)
//   ARAMA --HedefOnaylandi--> TAKIP --HedefKayboldu--> ARAMA
//   KALKIS/ARAMA/TAKIP --EveDon--> EVE_DONUS --NoktayaUlasildi--> INIS
//   havada (ACIL ve INIS dışında) --Iptal--> INIS (bulunduğu yere)
//   INIS --NoktayaUlasildi--> BEKLE
//   havada --OdometriKoptu--> ACIL --OdometriGeldi--> EVE_DONUS
// Tanımsız (durum, olay) çifti durumu değiştirmez ve geçersiz döner.

#include <cstdint>

namespace otonom {

// Değerler otonom_arayuz/msg/GorevDurumu sabitleriyle aynı.
enum class Asama : std::uint8_t {
  Bekle = 0,
  Kalkis = 1,
  Arama = 2,
  Takip = 3,
  EveDonus = 4,
  Inis = 5,
  Acil = 6,
};

enum class Olay : std::uint8_t {
  Baslat,
  Iptal,
  EveDon,
  NoktayaUlasildi,
  HedefOnaylandi,
  HedefKayboldu,
  OdometriKoptu,
  OdometriGeldi,
};

struct Gecis {
  bool gecerli = false;
  Asama onceki = Asama::Bekle;
  Asama sonraki = Asama::Bekle;
};

class GorevMakinesi {
public:
  Asama asama() const { return a_; }
  Gecis olay(Olay o);
  static bool havada(Asama a) { return a != Asama::Bekle; }

private:
  Asama a_ = Asama::Bekle;
};

const char* asamaAdi(Asama a);
const char* olayAdi(Olay o);

}  // namespace otonom
