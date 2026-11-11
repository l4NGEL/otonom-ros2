// Ham tespitlerden hedef izi üretir (otonom_cekirdek::IzTakipci'yi sarar).
//
// Tespitler geldikçe kuyruğa alınır; sabit hızda çalışan döngü önce kuyruktaki
// ölçümleri geliş sırasıyla işler, sonra zamanı ilerletir ve iz varsa
// hedef/izlenen'e yayınlar. Süzgeç ayarları çalışırken değiştirilebilir;
// tutarsız bir küme (ör. öngörü eşiği azami öngörüden büyük) reddedilir.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <otonom_arayuz/msg/hedef.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "otonom_cekirdek/iz_takipci.hpp"

namespace otonom {

using HedefMsg = otonom_arayuz::msg::Hedef;

namespace {

rcl_interfaces::msg::ParameterDescriptor aralik(double alt, double ust, const char* aciklama) {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = aciklama;
  rcl_interfaces::msg::FloatingPointRange r;
  r.from_value = alt;
  r.to_value = ust;
  d.floating_point_range.push_back(r);
  return d;
}

}  // namespace

class Takip : public rclcpp::Node {
public:
  explicit Takip(const rclcpp::NodeOptions& secenekler) : Node("takip", secenekler) {
    const double hz = declare_parameter("hz", 20.0, aralik(1.0, 200.0, "dongu hizi (Hz)"));
    cerceve_ = declare_parameter("cerceve", std::string("odom"));
    IzAyarlari a;
    a.surecGurultusu = declare_parameter("surec_gurultusu", a.surecGurultusu,
                                         aralik(0.01, 100.0, "ivme spektral yogunlugu (m^2/s^3)"));
    a.olcumGurultusu = declare_parameter("olcum_gurultusu", a.olcumGurultusu,
                                         aralik(0.01, 20.0, "olcum std (m)"));
    a.kapiEsigi = declare_parameter("kapi_esigi", a.kapiEsigi, aralik(1.0, 100.0, "Mahalanobis d^2 esigi"));
    a.onaySayisi = static_cast<int>(declare_parameter<int64_t>("onay_sayisi", a.onaySayisi));
    a.adayZamanAsimi = declare_parameter("aday_zaman_asimi", a.adayZamanAsimi, aralik(0.05, 10.0, "s"));
    a.ongoruEsigi = declare_parameter("ongoru_esigi", a.ongoruEsigi, aralik(0.05, 10.0, "s"));
    a.azamiOngoru = declare_parameter("azami_ongoru", a.azamiOngoru, aralik(0.1, 30.0, "s"));
    takipci_.ayarla(a);

    ayarCb_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& ps) { return ayarDegisti(ps); });

    tespitSub_ = create_subscription<HedefMsg>("hedef/tespit", 20, [this](HedefMsg::ConstSharedPtr m) {
      kuyruk_.push_back({now().seconds(), m->konum.x, m->konum.y});
    });
    izPub_ = create_publisher<HedefMsg>("hedef/izlenen", 10);
    zamanlayici_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this] { adim(); });
  }

private:
  struct Olcum {
    double t, x, y;
  };

  rcl_interfaces::msg::SetParametersResult ayarDegisti(const std::vector<rclcpp::Parameter>& ps) {
    rcl_interfaces::msg::SetParametersResult sonuc;
    sonuc.successful = true;
    IzAyarlari a = takipci_.ayarlar();
    for (const auto& p : ps) {
      const auto& ad = p.get_name();
      if (ad == "surec_gurultusu") a.surecGurultusu = p.as_double();
      else if (ad == "olcum_gurultusu") a.olcumGurultusu = p.as_double();
      else if (ad == "kapi_esigi") a.kapiEsigi = p.as_double();
      else if (ad == "onay_sayisi") a.onaySayisi = static_cast<int>(p.as_int());
      else if (ad == "aday_zaman_asimi") a.adayZamanAsimi = p.as_double();
      else if (ad == "ongoru_esigi") a.ongoruEsigi = p.as_double();
      else if (ad == "azami_ongoru") a.azamiOngoru = p.as_double();
      else if (ad == "hz" || ad == "cerceve") {
        sonuc.successful = false;
        sonuc.reason = ad + " yalnizca baslangicta ayarlanir";
        return sonuc;
      }
    }
    if (a.onaySayisi < 1) {
      sonuc.successful = false;
      sonuc.reason = "onay_sayisi en az 1 olmali";
    } else if (a.ongoruEsigi >= a.azamiOngoru) {
      sonuc.successful = false;
      sonuc.reason = "ongoru_esigi azami_ongoru'dan kucuk olmali";
    }
    if (sonuc.successful) takipci_.ayarla(a);
    return sonuc;
  }

  void adim() {
    const double t = now().seconds();
    for (const auto& o : kuyruk_) takipci_.olcumIsle(o.t, o.x, o.y);
    kuyruk_.clear();
    takipci_.zamanIlerlet(t);

    const auto k = takipci_.kestirim();
    if (k.durum == IzDurumu::Yok) return;

    auto m = std::make_unique<HedefMsg>();
    m->header.stamp = now();
    m->header.frame_id = cerceve_;
    m->takip_no = k.izNo;
    m->durum = k.durum == IzDurumu::Onayli   ? HedefMsg::ONAYLI
               : k.durum == IzDurumu::Ongoru ? HedefMsg::ONGORU
                                             : HedefMsg::ADAY;
    m->konum.x = k.x;
    m->konum.y = k.y;
    m->hiz.x = k.vx;
    m->hiz.y = k.vy;
    // Skor: son ölçümden bu yana geçen süreyle azalan güven.
    m->skor = static_cast<float>(std::exp(-k.sonOlcumdenBeri));
    m->konum_belirsizligi = static_cast<float>(k.konumStd);
    izPub_->publish(std::move(m));
  }

  std::string cerceve_;
  IzTakipci takipci_;
  std::vector<Olcum> kuyruk_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr ayarCb_;
  rclcpp::Subscription<HedefMsg>::SharedPtr tespitSub_;
  rclcpp::Publisher<HedefMsg>::SharedPtr izPub_;
  rclcpp::TimerBase::SharedPtr zamanlayici_;
};

}  // namespace otonom

RCLCPP_COMPONENTS_REGISTER_NODE(otonom::Takip)
