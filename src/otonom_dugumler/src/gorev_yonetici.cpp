// Görev yöneticisi (lifecycle düğümü).
//
// configure: parametreleri okur ve doğrular, yayıncı/abone/servis/eylem
//            istemcisini kurar. Geçersiz devriye listesi configure'ı düşürür.
// activate:  karar döngüsünü başlatır, durum yayıncısını açar.
// deactivate: döngüyü durdurur, navigasyondaki hedefleri iptal eder.
//
// Kararlar otonom_cekirdek::GorevMakinesi'ndedir; bu düğüm olayları üretir
// (operatör komutu, noktaya ulaşıldı, hedef onaylandı/kayboldu, odometri
// koptu/geldi) ve her duruma girerken navigasyona hangi noktanın
// gönderileceğine karar verir. Navigasyon hedefleri tek bir "nesil" sayacıyla
// izlenir: yerine yenisi gönderilmiş ya da iptal edilmiş bir hedefin sonucu
// yok sayılır.

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <otonom_arayuz/action/noktaya_git.hpp>
#include <otonom_arayuz/msg/gorev_durumu.hpp>
#include <otonom_arayuz/msg/hedef.hpp>
#include <otonom_arayuz/srv/gorev_komutu.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "otonom_cekirdek/gorev_makinesi.hpp"
#include "otonom_cekirdek/gudum.hpp"

namespace otonom {

using DurumMsg = otonom_arayuz::msg::GorevDurumu;
using HedefMsg = otonom_arayuz::msg::Hedef;
using KomutSrv = otonom_arayuz::srv::GorevKomutu;
using NoktayaGit = otonom_arayuz::action::NoktayaGit;
using IstemciTutamaci = rclcpp_action::ClientGoalHandle<NoktayaGit>;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class GorevYonetici : public rclcpp_lifecycle::LifecycleNode {
public:
  explicit GorevYonetici(const rclcpp::NodeOptions& secenekler)
      : LifecycleNode("gorev_yonetici", secenekler) {
    declare_parameter("devriye_noktalari", std::vector<double>{0.0, 25.0, 50.0, 25.0, 50.0, 45.0, 0.0, 45.0, 0.0, 5.0, 50.0, 5.0});
    declare_parameter("devriye_irtifasi", 15.0);
    declare_parameter("kalkis_irtifasi", 10.0);
    declare_parameter("ev", std::vector<double>{0.0, 0.0});
    declare_parameter("takip_mesafesi", 8.0);
    declare_parameter("takip_irtifasi", 12.0);
    declare_parameter("takip_guncelleme_hz", 4.0);
    declare_parameter("ongoru_suresi", 1.0);
    declare_parameter("hedef_kayip_suresi", 3.0);
    declare_parameter("odom_zaman_asimi", 0.5);
    declare_parameter("dongu_hz", 10.0);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    const auto d = get_parameter("devriye_noktalari").as_double_array();
    const auto e = get_parameter("ev").as_double_array();
    if (d.size() < 2 || d.size() % 2 != 0) {
      RCLCPP_ERROR(get_logger(), "devriye_noktalari [x0, y0, x1, y1, ...] biciminde olmali (%zu eleman)",
                   d.size());
      return CallbackReturn::FAILURE;
    }
    if (e.size() != 2) {
      RCLCPP_ERROR(get_logger(), "ev [x, y] olmali");
      return CallbackReturn::FAILURE;
    }
    devriye_.clear();
    for (std::size_t i = 0; i < d.size(); i += 2) devriye_.push_back({d[i], d[i + 1], 0.0});
    ev_ = {e[0], e[1], 0.0};
    devriyeIrtifasi_ = get_parameter("devriye_irtifasi").as_double();
    kalkisIrtifasi_ = get_parameter("kalkis_irtifasi").as_double();
    takipMesafesi_ = get_parameter("takip_mesafesi").as_double();
    takipIrtifasi_ = get_parameter("takip_irtifasi").as_double();
    takipHz_ = get_parameter("takip_guncelleme_hz").as_double();
    ongoruSuresi_ = get_parameter("ongoru_suresi").as_double();
    hedefKayipSuresi_ = get_parameter("hedef_kayip_suresi").as_double();
    odomZamanAsimi_ = get_parameter("odom_zaman_asimi").as_double();
    donguHz_ = get_parameter("dongu_hz").as_double();
    if (takipHz_ <= 0.0 || donguHz_ <= 0.0) {
      RCLCPP_ERROR(get_logger(), "takip_guncelleme_hz ve dongu_hz pozitif olmali");
      return CallbackReturn::FAILURE;
    }

    durumPub_ = create_publisher<DurumMsg>("gorev/durum", rclcpp::QoS(1).reliable().transient_local());
    odomSub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr o) {
          konum_ = {o->pose.pose.position.x, o->pose.pose.position.y, o->pose.pose.position.z};
          sonOdom_ = simdi();
          odomVar_ = true;
        });
    hedefSub_ = create_subscription<HedefMsg>("hedef/izlenen", 10, [this](HedefMsg::ConstSharedPtr h) {
      sonHedef_ = *h;
      sonHedefZamani_ = simdi();
      hedefVar_ = true;
      if (h->durum == HedefMsg::ONAYLI) sonOnayliZaman_ = sonHedefZamani_;
    });
    istemci_ = rclcpp_action::create_client<NoktayaGit>(this, "noktaya_git");
    komutSrv_ = create_service<KomutSrv>(
        "gorev/komut", [this](const std::shared_ptr<KomutSrv::Request> istek,
                              std::shared_ptr<KomutSrv::Response> yanit) { komutIsle(*istek, *yanit); });

    makine_ = GorevMakinesi{};
    devriyeNo_ = 0;
    sonNeden_ = "yapilandirildi";
    RCLCPP_INFO(get_logger(), "yapilandirildi: %zu devriye noktasi", devriye_.size());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    durumPub_->on_activate();
    zamanlayici_ = create_wall_timer(std::chrono::duration<double>(1.0 / donguHz_), [this] { dongu(); });
    durumYayinla();
    RCLCPP_INFO(get_logger(), "aktif");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    if (zamanlayici_) zamanlayici_->cancel();
    zamanlayici_.reset();
    hedefleriIptal();
    durumPub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override {
    sifirla();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override {
    if (zamanlayici_) zamanlayici_->cancel();
    sifirla();
    return CallbackReturn::SUCCESS;
  }

private:
  double simdi() { return now().seconds(); }

  void sifirla() {
    zamanlayici_.reset();
    komutSrv_.reset();
    istemci_.reset();
    hedefSub_.reset();
    odomSub_.reset();
    durumPub_.reset();
    odomVar_ = hedefVar_ = false;
  }

  bool aktif() {
    return get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  }

  bool odomSaglikli() { return odomVar_ && simdi() - sonOdom_ <= odomZamanAsimi_; }

  // --- komutlar ---------------------------------------------------------

  void komutIsle(const KomutSrv::Request& q, KomutSrv::Response& c) {
    c.durum = static_cast<uint8_t>(makine_.asama());
    if (!aktif()) {
      c.kabul = false;
      c.mesaj = "gorev yoneticisi aktif degil";
      return;
    }
    Olay o;
    switch (q.komut) {
      case KomutSrv::Request::BASLAT:
        if (!odomSaglikli()) {
          c.kabul = false;
          c.mesaj = "odometri yok, kalkis reddedildi";
          return;
        }
        o = Olay::Baslat;
        break;
      case KomutSrv::Request::IPTAL: o = Olay::Iptal; break;
      case KomutSrv::Request::EVE_DON: o = Olay::EveDon; break;
      default:
        c.kabul = false;
        c.mesaj = "bilinmeyen komut " + std::to_string(q.komut);
        return;
    }
    const auto g = isle(o, std::string("operator: ") + olayAdi(o));
    c.kabul = g.gecerli;
    c.mesaj = g.gecerli ? std::string(asamaAdi(g.onceki)) + " -> " + asamaAdi(g.sonraki)
                        : std::string(asamaAdi(g.onceki)) + " durumunda " + olayAdi(o) + " gecersiz";
    c.durum = static_cast<uint8_t>(makine_.asama());
  }

  // --- durum makinesi ---------------------------------------------------

  Gecis isle(Olay o, const std::string& neden) {
    const Gecis g = makine_.olay(o);
    if (!g.gecerli) {
      RCLCPP_DEBUG(get_logger(), "%s durumunda %s yok sayildi", asamaAdi(g.onceki), olayAdi(o));
      return g;
    }
    if (g.onceki != g.sonraki) {
      RCLCPP_INFO(get_logger(), "%s -> %s (%s)", asamaAdi(g.onceki), asamaAdi(g.sonraki), neden.c_str());
    }
    sonNeden_ = neden;
    girisEylemi(g);
    durumYayinla();
    return g;
  }

  void girisEylemi(const Gecis& g) {
    switch (g.sonraki) {
      case Asama::Kalkis:
        hedefAyarla({ev_.x, ev_.y, kalkisIrtifasi_}, 0.5);
        break;
      case Asama::Arama:
        if (g.onceki == Asama::Arama) devriyeNo_ = (devriyeNo_ + 1) % devriye_.size();
        hedefAyarla({devriye_[devriyeNo_].x, devriye_[devriyeNo_].y, devriyeIrtifasi_}, 1.0);
        break;
      case Asama::Takip:
        sonTakipGuncelleme_ = -std::numeric_limits<double>::infinity();
        break;
      case Asama::EveDonus:
        hedefAyarla({ev_.x, ev_.y, devriyeIrtifasi_}, 1.0);
        break;
      case Asama::Inis:
        hedefAyarla({konum_.x, konum_.y, 0.0}, 0.3);
        break;
      case Asama::Bekle:
      case Asama::Acil:
        hedefleriIptal();
        break;
    }
  }

  // --- navigasyon hedefleri ---------------------------------------------

  void hedefAyarla(Vec3 p, double tolerans) {
    bekleyen_ = p;
    bekleyenTolerans_ = tolerans;
    hedefBekliyor_ = true;
    ++nesil_;
    hedefGondermeyiDene();
  }

  void hedefGondermeyiDene() {
    if (!hedefBekliyor_ || !istemci_ || !istemci_->action_server_is_ready()) return;
    hedefBekliyor_ = false;
    NoktayaGit::Goal hedef;
    hedef.hedef.x = bekleyen_.x;
    hedef.hedef.y = bekleyen_.y;
    hedef.hedef.z = bekleyen_.z;
    hedef.tolerans = static_cast<float>(bekleyenTolerans_);
    const uint64_t nesil = nesil_;

    rclcpp_action::Client<NoktayaGit>::SendGoalOptions secenek;
    secenek.goal_response_callback = [this, nesil](IstemciTutamaci::SharedPtr t) {
      if (!t && nesil == nesil_) {
        RCLCPP_WARN(get_logger(), "navigasyon hedefi reddetti, yeniden denenecek");
        hedefBekliyor_ = true;
      }
    };
    secenek.result_callback = [this, nesil](const IstemciTutamaci::WrappedResult& s) {
      if (nesil != nesil_) return;  // yerine yenisi gönderildi ya da iptal edildi
      if (s.code == rclcpp_action::ResultCode::SUCCEEDED) {
        isle(Olay::NoktayaUlasildi, "noktaya ulasildi");
      } else if (s.code == rclcpp_action::ResultCode::ABORTED && makine_.asama() != Asama::Acil) {
        // Navigasyon kendisi düşürdü (ör. kısa bir odometri boşluğu): aynı hedefi yeniden gönder.
        hedefBekliyor_ = true;
      }
    };
    istemci_->async_send_goal(hedef, secenek);
  }

  void hedefleriIptal() {
    ++nesil_;
    hedefBekliyor_ = false;
    if (istemci_ && istemci_->action_server_is_ready()) istemci_->async_cancel_all_goals();
  }

  // --- karar döngüsü ----------------------------------------------------

  void dongu() {
    const double t = simdi();
    hedefGondermeyiDene();

    const Asama a = makine_.asama();
    const bool odomOk = odomSaglikli();
    if (!odomOk && GorevMakinesi::havada(a) && a != Asama::Acil) {
      isle(Olay::OdometriKoptu, "odometri zaman asimi");
    } else if (odomOk && a == Asama::Acil) {
      isle(Olay::OdometriGeldi, "odometri geri geldi");
    }

    const bool hedefTaze = hedefVar_ && t - sonHedefZamani_ < 0.5;
    if (makine_.asama() == Asama::Arama && hedefTaze && sonHedef_.durum == HedefMsg::ONAYLI) {
      isle(Olay::HedefOnaylandi, "hedef onaylandi (iz " + std::to_string(sonHedef_.takip_no) + ")");
    }
    if (makine_.asama() == Asama::Takip) {
      if (t - sonOnayliZaman_ > hedefKayipSuresi_) {
        isle(Olay::HedefKayboldu, "hedef " + std::to_string(hedefKayipSuresi_) + " s onaylanmadi");
      } else if (hedefTaze && t - sonTakipGuncelleme_ >= 1.0 / takipHz_) {
        const Vec3 h{sonHedef_.konum.x, sonHedef_.konum.y, 0.0};
        const Vec3 v{sonHedef_.hiz.x, sonHedef_.hiz.y, 0.0};
        hedefAyarla(takipNoktasi(h, v, konum_, takipMesafesi_, takipIrtifasi_, ongoruSuresi_), 0.5);
        sonTakipGuncelleme_ = t;
      }
    }
    durumYayinla();
  }

  void durumYayinla() {
    if (!durumPub_ || !durumPub_->is_activated()) return;
    auto m = std::make_unique<DurumMsg>();
    m->header.stamp = now();
    m->durum = static_cast<uint8_t>(makine_.asama());
    m->durum_adi = asamaAdi(makine_.asama());
    m->son_gecis_nedeni = sonNeden_;
    m->odometri_saglikli = odomSaglikli();
    m->devriye_noktasi = static_cast<uint32_t>(devriyeNo_);
    m->hedef_mesafesi = std::numeric_limits<float>::quiet_NaN();
    if (makine_.asama() == Asama::Takip && hedefVar_) {
      m->hedef_mesafesi = static_cast<float>(
          yatayMesafe(konum_, Vec3{sonHedef_.konum.x, sonHedef_.konum.y, 0.0}));
    }
    durumPub_->publish(std::move(m));
  }

  // parametreler
  std::vector<Vec3> devriye_;
  Vec3 ev_;
  double devriyeIrtifasi_ = 15, kalkisIrtifasi_ = 10, takipMesafesi_ = 8, takipIrtifasi_ = 12;
  double takipHz_ = 4, ongoruSuresi_ = 1, hedefKayipSuresi_ = 3, odomZamanAsimi_ = 0.5, donguHz_ = 10;

  // durum
  GorevMakinesi makine_;
  std::size_t devriyeNo_ = 0;
  std::string sonNeden_;
  Vec3 konum_;
  bool odomVar_ = false;
  double sonOdom_ = 0;
  HedefMsg sonHedef_;
  bool hedefVar_ = false;
  double sonHedefZamani_ = 0, sonOnayliZaman_ = 0;
  double sonTakipGuncelleme_ = 0;
  Vec3 bekleyen_;
  double bekleyenTolerans_ = 1.0;
  bool hedefBekliyor_ = false;
  uint64_t nesil_ = 0;

  rclcpp_lifecycle::LifecyclePublisher<DurumMsg>::SharedPtr durumPub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSub_;
  rclcpp::Subscription<HedefMsg>::SharedPtr hedefSub_;
  rclcpp_action::Client<NoktayaGit>::SharedPtr istemci_;
  rclcpp::Service<KomutSrv>::SharedPtr komutSrv_;
  rclcpp::TimerBase::SharedPtr zamanlayici_;
};

}  // namespace otonom

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto dugum = std::make_shared<otonom::GorevYonetici>(rclcpp::NodeOptions{});
  rclcpp::executors::SingleThreadedExecutor yurutucu;
  yurutucu.add_node(dugum->get_node_base_interface());
  yurutucu.spin();
  rclcpp::shutdown();
  return 0;
}
