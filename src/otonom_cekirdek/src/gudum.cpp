#include "otonom_cekirdek/gudum.hpp"

#include <cmath>

namespace otonom {

double uzunluk(Vec3 v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }

double yatayMesafe(Vec3 a, Vec3 b) { return std::hypot(a.x - b.x, a.y - b.y); }

Vec3 hizKomutu(Vec3 konum, Vec3 hedef, double azamiHiz, double kazanc) {
  Vec3 v = (hedef - konum) * kazanc;
  const double n = uzunluk(v);
  if (n > azamiHiz && n > 0.0) v = v * (azamiHiz / n);
  return v;
}

Vec3 takipNoktasi(Vec3 hedefKonum, Vec3 hedefHiz, Vec3 arac, double mesafe, double irtifa,
                  double ongoruSuresi) {
  const double px = hedefKonum.x + hedefHiz.x * ongoruSuresi;
  const double py = hedefKonum.y + hedefHiz.y * ongoruSuresi;
  double dx = arac.x - px;
  double dy = arac.y - py;
  const double n = std::hypot(dx, dy);
  if (n < 1e-6) {
    dx = 1.0;
    dy = 0.0;
  } else {
    dx /= n;
    dy /= n;
  }
  return {px + dx * mesafe, py + dy * mesafe, irtifa};
}

}  // namespace otonom
