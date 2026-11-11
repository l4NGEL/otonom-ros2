// NoktayaGit eylem sunucusu ve cmd_vel'in tek yayıncısı.
//
// Aynı anda tek hedef yürütülür: yeni bir hedef kabul edilince eskisi
// "abort" ile kapatılır (görev yöneticisi takipte hedefi saniyede birkaç kez
// günceller). Odometri odom_zaman_asimi'ndan eski ise hedef iptal edilir ve
// sıfır hız yayınlanır: araç olduğu yerde frenler. Hedef yokken de sıfır hız
// yayınlanır, yani araç havada asılı kalır.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <otonom_arayuz/action/noktaya_git.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "otonom_cekirdek/gudum.hpp"

namespace otonom {

using NoktayaGit = otonom_arayuz::action::NoktayaGit;
using HedefTutamaci = rclcpp_action::ServerGoalHandle<NoktayaGit>;

class Navigasyon : public rclcpp::Node {
public:
  explicit Navigasyon(const rclcpp::NodeOptions& secenekler) : Node("navigasyon", secenekler) {
    const double hz = declare_parameter("hz", 20.0);
    azamiHiz_ = declare_parameter("azami_hiz", 8.0);
    kazanc_ = declare_parameter("kazanc", 1.2);
    odomZamanAsimi_ = declare_parameter("odom_zaman_asimi", 0.5);
    geriBildirimBolen_ = std::max<int64_t>(1, declare_parameter<int64_t>("geri_bildirim_bolen", 4));

    ayarCb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto& p : ps) {
        if (p.get_name() == "azami_hiz") {
          const double v = p.as_double();
          if (!(v >= 0.5 && v <= 20.0)) {
            r.successful = false;
            r.reason = "azami_hiz 0.5..20 m/s araliginda olmali";
          } else {
            azamiHiz_ = v;
          }
        } else if (p.get_name() == "kazanc") {
          if (p.as_double() <= 0.0) {
            r.successful = false;
            r.reason = "kazanc pozitif olmali";
          } else {
            kazanc_ = p.as_double();
          }
        }
      }
      return r;
    });

    komutPub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    odomSub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr o) {
          konum_ = {o->pose.pose.position.x, o->pose.pose.position.y, o->pose.pose.position.z};
          sonOdom_ = now();
          odomVar_ = true;
        });

    sunucu_ = rclcpp_action::create_server<NoktayaGit>(
        this, "noktaya_git",
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const NoktayaGit::Goal> g) {
          const bool gecerli = std::isfinite(g->hedef.x) && std::isfinite(g->hedef.y) &&
                               std::isfinite(g->hedef.z) && g->tolerans > 0.0f &&
                               g->azami_hiz >= 0.0f;
          return gecerli ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                         : rclcpp_action::GoalResponse::REJECT;
        },
        [](std::shared_ptr<HedefTutamaci>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](std::shared_ptr<HedefTutamaci> yeni) { hedefKabul(std::move(yeni)); });

    zamanlayici_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this] { dongu(); });
  }

private:
  std::shared_ptr<NoktayaGit::Result> sonuc(bool ulasti, double kalan) {
    auto r = std::make_shared<NoktayaGit::Result>();
    r->ulasti = ulasti;
    r->kalan_mesafe = static_cast<float>(kalan);
    r->gecen_sure = static_cast<float>((now() - baslangic_).seconds());
    return r;
  }

  void hedefKabul(std::shared_ptr<HedefTutamaci> yeni) {
    if (aktif_ && aktif_->is_active()) {
      // Önceki hedefin yerini yenisi aldı.
      aktif_->abort(sonuc(false, kalanMesafe(*aktif_)));
    }
    aktif_ = std::move(yeni);
    baslangic_ = now();
    tik_ = 0;
  }

  double kalanMesafe(const HedefTutamaci& h) const {
    const auto& p = h.get_goal()->hedef;
    return odomVar_ ? uzunluk(Vec3{p.x, p.y, p.z} - konum_) : std::nan("");
  }

  void dongu() {
    geometry_msgs::msg::Twist komut;  // varsayılan: dur
    const bool odomTaze = odomVar_ && (now() - sonOdom_).seconds() <= odomZamanAsimi_;

    if (aktif_ && !aktif_->is_active()) aktif_.reset();
    if (aktif_) {
      const auto g = aktif_->get_goal();
      const double kalan = kalanMesafe(*aktif_);
      if (aktif_->is_canceling()) {
        aktif_->canceled(sonuc(false, kalan));
        aktif_.reset();
      } else if (!odomTaze) {
        RCLCPP_WARN(get_logger(), "odometri eski, hedef iptal edildi");
        aktif_->abort(sonuc(false, kalan));
        aktif_.reset();
      } else if (kalan <= g->tolerans) {
        aktif_->succeed(sonuc(true, kalan));
        aktif_.reset();
      } else {
        const double azami = g->azami_hiz > 0.0f ? std::min<double>(g->azami_hiz, azamiHiz_) : azamiHiz_;
        const Vec3 v = hizKomutu(konum_, Vec3{g->hedef.x, g->hedef.y, g->hedef.z}, azami, kazanc_);
        komut.linear.x = v.x;
        komut.linear.y = v.y;
        komut.linear.z = v.z;
        if (++tik_ % geriBildirimBolen_ == 0) {
          auto fb = std::make_shared<NoktayaGit::Feedback>();
          fb->kalan_mesafe = static_cast<float>(kalan);
          fb->konum.x = konum_.x;
          fb->konum.y = konum_.y;
          fb->konum.z = konum_.z;
          aktif_->publish_feedback(fb);
        }
      }
    }
    komutPub_->publish(komut);
  }

  double azamiHiz_, kazanc_, odomZamanAsimi_;
  int64_t geriBildirimBolen_;
  int64_t tik_ = 0;
  Vec3 konum_;
  bool odomVar_ = false;
  rclcpp::Time sonOdom_{0, 0, RCL_ROS_TIME};
  rclcpp::Time baslangic_{0, 0, RCL_ROS_TIME};
  std::shared_ptr<HedefTutamaci> aktif_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr ayarCb_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr komutPub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSub_;
  rclcpp_action::Server<NoktayaGit>::SharedPtr sunucu_;
  rclcpp::TimerBase::SharedPtr zamanlayici_;
};

}  // namespace otonom

RCLCPP_COMPONENTS_REGISTER_NODE(otonom::Navigasyon)
