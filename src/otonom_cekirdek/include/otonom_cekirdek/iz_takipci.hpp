#pragma once
// Tek hedef için iz takipçisi.
//
// Her eksen ayrı bir sabit hızlı (beyaz gürültülü ivme) Kalman süzgeciyle
// izlenir. x ve y'nin süreç ve ölçüm gürültüleri bağımsız olduğundan
// kovaryans blok köşegen kalır; 4x4 süzgeçle aynı sonucu verir.
//
// İz yaşam döngüsü:
//   Yok --ölçüm--> Aday --onaySayisi isabet--> Onayli
//   Onayli --ongoruEsigi boyunca ölçüm yok--> Ongoru --ölçüm--> Onayli
//   Aday --adayZamanAsimi--> Yok,  Onayli/Ongoru --azamiOngoru--> Yok
// Kapı: iki eksenin normalize yenilik karelerinin toplamı (Mahalanobis d²,
// 2 serbestlik derecesi). Eşiği aşan ölçüm izi bozmaz, sayılıp atılır.

#include <cstdint>

namespace otonom {

class SabitHizEkseni {
public:
  void baslat(double konum, double konumVaryansi, double hizVaryansi);
  // q: ivme spektral yoğunluğu (m²/s³).
  void ongor(double dt, double q);
  // Güncellemeden önce kapı için: y² / S.
  double yenilikKaresi(double z, double r) const;
  void guncelle(double z, double r);

  double konum() const { return x_; }
  double hiz() const { return v_; }
  double konumVaryansi() const { return p00_; }
  double kovaryans() const { return p01_; }
  double hizVaryansi() const { return p11_; }

private:
  double x_ = 0.0, v_ = 0.0;
  double p00_ = 1.0, p01_ = 0.0, p11_ = 1.0;
};

enum class IzDurumu : std::uint8_t { Yok, Aday, Onayli, Ongoru };

struct IzAyarlari {
  double surecGurultusu = 2.0;   // q
  double olcumGurultusu = 0.5;   // ölçüm standart sapması (m)
  double kapiEsigi = 9.21;       // χ², 2 sd, %99
  int onaySayisi = 3;
  double adayZamanAsimi = 0.6;   // s
  double ongoruEsigi = 0.35;     // s
  double azamiOngoru = 2.0;      // s
  double baslangicHizStd = 5.0;  // m/s
};

struct IzKestirimi {
  IzDurumu durum = IzDurumu::Yok;
  int izNo = -1;
  double x = 0.0, y = 0.0, vx = 0.0, vy = 0.0;
  double konumStd = 0.0;         // sqrt(Pxx + Pyy)
  double sonOlcumdenBeri = 0.0;  // s
};

class IzTakipci {
public:
  explicit IzTakipci(IzAyarlari a = {}) : a_(a) {}

  void ayarla(const IzAyarlari& a) { a_ = a; }
  const IzAyarlari& ayarlar() const { return a_; }

  // t: monoton zaman (s). Ölçüm ize katıldıysa true.
  bool olcumIsle(double t, double x, double y);
  // Ölçüm olmadan zamanı ilerletir; durum geçişlerini yapar.
  void zamanIlerlet(double t);

  IzKestirimi kestirim() const;
  IzDurumu durum() const { return durum_; }
  std::uint64_t reddedilen() const { return reddedilen_; }

private:
  void yeniIz(double t, double x, double y);
  void ongorTo(double t);

  IzAyarlari a_;
  IzDurumu durum_ = IzDurumu::Yok;
  SabitHizEkseni ex_, ey_;
  double t_ = 0.0;
  double sonIsabet_ = 0.0;
  int isabet_ = 0;
  int izNo_ = -1;
  std::uint64_t reddedilen_ = 0;
};

}  // namespace otonom
