#include "otonom_cekirdek/iz_takipci.hpp"

#include <cmath>

namespace otonom {

void SabitHizEkseni::baslat(double konum, double konumVaryansi, double hizVaryansi) {
  x_ = konum;
  v_ = 0.0;
  p00_ = konumVaryansi;
  p01_ = 0.0;
  p11_ = hizVaryansi;
}

void SabitHizEkseni::ongor(double dt, double q) {
  if (!(dt > 0.0)) return;
  x_ += v_ * dt;
  // P = F P Fᵀ + Q,  F = [1 dt; 0 1],  Q = q [dt³/3 dt²/2; dt²/2 dt]
  const double p00 = p00_ + 2.0 * dt * p01_ + dt * dt * p11_;
  const double p01 = p01_ + dt * p11_;
  p00_ = p00 + q * dt * dt * dt / 3.0;
  p01_ = p01 + q * dt * dt / 2.0;
  p11_ = p11_ + q * dt;
}

double SabitHizEkseni::yenilikKaresi(double z, double r) const {
  const double y = z - x_;
  return y * y / (p00_ + r);
}

void SabitHizEkseni::guncelle(double z, double r) {
  const double s = p00_ + r;
  const double k0 = p00_ / s;
  const double k1 = p01_ / s;
  const double y = z - x_;
  x_ += k0 * y;
  v_ += k1 * y;
  // P = (I − K H) P,  H = [1 0]
  const double p00 = (1.0 - k0) * p00_;
  const double p01 = (1.0 - k0) * p01_;
  const double p11 = p11_ - k1 * p01_;
  p00_ = p00;
  p01_ = p01;
  p11_ = p11;
}

void IzTakipci::yeniIz(double t, double x, double y) {
  const double r = a_.olcumGurultusu * a_.olcumGurultusu;
  const double vv = a_.baslangicHizStd * a_.baslangicHizStd;
  ex_.baslat(x, r, vv);
  ey_.baslat(y, r, vv);
  t_ = t;
  sonIsabet_ = t;
  isabet_ = 1;
  ++izNo_;
  durum_ = a_.onaySayisi <= 1 ? IzDurumu::Onayli : IzDurumu::Aday;
}

void IzTakipci::ongorTo(double t) {
  if (t > t_) {
    ex_.ongor(t - t_, a_.surecGurultusu);
    ey_.ongor(t - t_, a_.surecGurultusu);
    t_ = t;
  }
}

bool IzTakipci::olcumIsle(double t, double x, double y) {
  zamanIlerlet(t);
  if (durum_ == IzDurumu::Yok) {
    yeniIz(t, x, y);
    return true;
  }
  ongorTo(t);

  const double r = a_.olcumGurultusu * a_.olcumGurultusu;
  const double d2 = ex_.yenilikKaresi(x, r) + ey_.yenilikKaresi(y, r);
  if (d2 > a_.kapiEsigi) {
    ++reddedilen_;
    // Tek isabetli aday büyük olasılıkla bir aykırı ölçümden doğdu: yeni
    // ölçümle yeniden başla. Onaylı iz aykırı ölçümle bozulmaz.
    if (durum_ == IzDurumu::Aday && isabet_ == 1) {
      yeniIz(t, x, y);
      return true;
    }
    return false;
  }

  ex_.guncelle(x, r);
  ey_.guncelle(y, r);
  sonIsabet_ = t;
  ++isabet_;
  if (durum_ == IzDurumu::Aday && isabet_ >= a_.onaySayisi) {
    durum_ = IzDurumu::Onayli;
  } else if (durum_ == IzDurumu::Ongoru) {
    durum_ = IzDurumu::Onayli;
  }
  return true;
}

void IzTakipci::zamanIlerlet(double t) {
  if (durum_ == IzDurumu::Yok) return;
  ongorTo(t);
  const double bos = t - sonIsabet_;
  switch (durum_) {
    case IzDurumu::Aday:
      if (bos > a_.adayZamanAsimi) durum_ = IzDurumu::Yok;
      break;
    case IzDurumu::Onayli:
      if (bos > a_.azamiOngoru) {
        durum_ = IzDurumu::Yok;
      } else if (bos > a_.ongoruEsigi) {
        durum_ = IzDurumu::Ongoru;
      }
      break;
    case IzDurumu::Ongoru:
      if (bos > a_.azamiOngoru) durum_ = IzDurumu::Yok;
      break;
    case IzDurumu::Yok:
      break;
  }
}

IzKestirimi IzTakipci::kestirim() const {
  IzKestirimi k;
  k.durum = durum_;
  k.izNo = izNo_;
  k.x = ex_.konum();
  k.y = ey_.konum();
  k.vx = ex_.hiz();
  k.vy = ey_.hiz();
  k.konumStd = std::sqrt(ex_.konumVaryansi() + ey_.konumVaryansi());
  k.sonOlcumdenBeri = t_ - sonIsabet_;
  return k;
}

}  // namespace otonom
