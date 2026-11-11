#pragma once
// Nokta güdümü ve hedef takip noktası hesabı.

namespace otonom {

struct Vec3 {
  double x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, double k) { return {a.x * k, a.y * k, a.z * k}; }
double uzunluk(Vec3 v);
double yatayMesafe(Vec3 a, Vec3 b);

// Orantılı hız komutu; büyüklüğü azamiHiz ile sınırlanır, yön korunur.
Vec3 hizKomutu(Vec3 konum, Vec3 hedef, double azamiHiz, double kazanc);

// Hedefin ongoruSuresi sonraki konumundan araca doğru `mesafe` kadar geride,
// `irtifa` yüksekliğinde duran nokta. Araç hedefin tam üstündeyse +x yönünde
// geri çekilir.
Vec3 takipNoktasi(Vec3 hedefKonum, Vec3 hedefHiz, Vec3 arac, double mesafe, double irtifa,
                  double ongoruSuresi);

}  // namespace otonom
