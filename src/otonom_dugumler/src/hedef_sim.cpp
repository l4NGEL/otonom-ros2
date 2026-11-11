// Yerde çember çizen bir hedef ve onu gören gürültülü bir sensör.
//
// Sensör yalnızca araçla hedef arasındaki eğik mesafe gorus_menzili içindeyken
// tespit üretir; her tespit Gauss gürültülüdür, bir kısmı kaçırılır, bir kısmı
// aykırıdır (birkaç metre uzağa düşer). Gerçek konum değerlendirme için ayrı
// yayınlanır. gorunur parametresi kapatılınca hedef "saklanır".

#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <otonom_arayuz/msg/hedef.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace otonom {

using HedefMsg = otonom_arayuz::msg::Hedef;

class HedefSim : public rclcpp::Node {
public:
  explicit HedefSim(const rclcpp::NodeOptions& secenekler) : Node("hedef_sim", secenekler) {
    const auto m = declare_parameter("merkez", std::vector<double>{30.0, 25.0});
    yaricap_ = declare_parameter("yaricap", 10.0);
    acisalHiz_ = declare_parameter("acisal_hiz", 0.25);
    const double hz = declare_parameter("tespit_hz", 10.0);
    gurultu_ = declare_parameter("gurultu", 0.5);
    kacirma_ = declare_parameter("kacirma_olasiligi", 0.15);
    aykiri_ = declare_parameter("aykiri_olasiligi", 0.03);
    menzil_ = declare_parameter("gorus_menzili", 25.0);
    cerceve_ = declare_parameter("cerceve", std::string("odom"));
    declare_parameter("gorunur", true);
    rng_.seed(static_cast<std::mt19937::result_type>(declare_parameter<int64_t>("tohum", 42)));
    if (m.size() == 2) {
      mx_ = m[0];
      my_ = m[1];
    }

    tespitPub_ = create_publisher<HedefMsg>("hedef/tespit", 10);
    gercekPub_ = create_publisher<geometry_msgs::msg::PointStamped>("hedef/gercek", 10);
    odomSub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr o) {
          ax_ = o->pose.pose.position.x;
          ay_ = o->pose.pose.position.y;
          az_ = o->pose.pose.position.z;
          aracVar_ = true;
        });
    t0_ = now();
    zamanlayici_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this] { adim(); });
  }

private:
  void adim() {
    const auto simdi = now();
    const double t = (simdi - t0_).seconds();
    const double x = mx_ + yaricap_ * std::cos(acisalHiz_ * t);
    const double y = my_ + yaricap_ * std::sin(acisalHiz_ * t);

    geometry_msgs::msg::PointStamped g;
    g.header.stamp = simdi;
    g.header.frame_id = cerceve_;
    g.point.x = x;
    g.point.y = y;
    gercekPub_->publish(g);

    if (!get_parameter("gorunur").as_bool() || !aracVar_) return;
    const double egik = std::sqrt((ax_ - x) * (ax_ - x) + (ay_ - y) * (ay_ - y) + az_ * az_);
    if (egik > menzil_) return;
    if (tekduze_(rng_) < kacirma_) return;

    std::normal_distribution<double> n(0.0, gurultu_);
    double ox = x + n(rng_), oy = y + n(rng_);
    if (tekduze_(rng_) < aykiri_) {
      const double aci = 2.0 * M_PI * tekduze_(rng_);
      ox += 8.0 * std::cos(aci);
      oy += 8.0 * std::sin(aci);
    }

    HedefMsg h;
    h.header.stamp = simdi;
    h.header.frame_id = cerceve_;
    h.takip_no = -1;
    h.durum = HedefMsg::ADAY;
    h.konum.x = ox;
    h.konum.y = oy;
    h.skor = static_cast<float>(0.6 + 0.35 * tekduze_(rng_));
    h.konum_belirsizligi = static_cast<float>(gurultu_);
    tespitPub_->publish(h);
  }

  double mx_ = 30.0, my_ = 25.0, yaricap_, acisalHiz_, gurultu_, kacirma_, aykiri_, menzil_;
  std::string cerceve_;
  double ax_ = 0, ay_ = 0, az_ = 0;
  bool aracVar_ = false;
  rclcpp::Time t0_;
  std::mt19937 rng_;
  std::uniform_real_distribution<double> tekduze_{0.0, 1.0};
  rclcpp::Publisher<HedefMsg>::SharedPtr tespitPub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr gercekPub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSub_;
  rclcpp::TimerBase::SharedPtr zamanlayici_;
};

}  // namespace otonom

RCLCPP_COMPONENTS_REGISTER_NODE(otonom::HedefSim)
