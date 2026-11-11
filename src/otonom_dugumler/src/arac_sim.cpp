// Basit kinematik çok rotorlu araç.
//
// cmd_vel'deki doğrusal hızı (odom çerçevesinde, ENU) birinci derece gecikme
// ve ivme sınırıyla izler; odom ve odom→base_link TF yayınlar. Komut
// komut_zaman_asimi süresince gelmezse durur. odom_kesintisi parametresi
// çalışırken açılıp kapatılarak odometri kaybı taklit edilir.

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace otonom {

class AracSim : public rclcpp::Node {
public:
  explicit AracSim(const rclcpp::NodeOptions& secenekler) : Node("arac_sim", secenekler) {
    hz_ = declare_parameter("hz", 50.0);
    tau_ = declare_parameter("zaman_sabiti", 0.3);
    azamiIvme_ = declare_parameter("azami_ivme", 5.0);
    komutZamanAsimi_ = declare_parameter("komut_zaman_asimi", 0.5);
    cerceve_ = declare_parameter("cerceve", std::string("odom"));
    govde_ = declare_parameter("govde_cercevesi", std::string("base_link"));
    const auto b = declare_parameter("baslangic", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter("odom_kesintisi", false);
    if (b.size() == 3) {
      px_ = b[0];
      py_ = b[1];
      pz_ = std::max(0.0, b[2]);
    }

    odomPub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS());
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sonKomut_ = now();
    komutSub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          kx_ = m->linear.x;
          ky_ = m->linear.y;
          kz_ = m->linear.z;
          sonKomut_ = now();
        });
    zamanlayici_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz_), [this] { adim(); });
  }

private:
  void adim() {
    const double dt = 1.0 / hz_;
    const bool komutTaze = (now() - sonKomut_).seconds() <= komutZamanAsimi_;
    const double hx = komutTaze ? kx_ : 0.0;
    const double hy = komutTaze ? ky_ : 0.0;
    const double hz = komutTaze ? kz_ : 0.0;

    double dvx = (hx - vx_) * dt / tau_;
    double dvy = (hy - vy_) * dt / tau_;
    double dvz = (hz - vz_) * dt / tau_;
    const double dv = std::sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
    const double sinir = azamiIvme_ * dt;
    if (dv > sinir) {
      dvx *= sinir / dv;
      dvy *= sinir / dv;
      dvz *= sinir / dv;
    }
    vx_ += dvx;
    vy_ += dvy;
    vz_ += dvz;
    px_ += vx_ * dt;
    py_ += vy_ * dt;
    pz_ += vz_ * dt;
    if (pz_ < 0.0) {
      pz_ = 0.0;
      vz_ = std::max(0.0, vz_);
    }
    if (std::hypot(vx_, vy_) > 0.5) yaw_ = std::atan2(vy_, vx_);

    if (get_parameter("odom_kesintisi").as_bool()) return;
    yayinla();
  }

  void yayinla() {
    const auto t = now();
    const double qz = std::sin(yaw_ / 2.0), qw = std::cos(yaw_ / 2.0);

    auto o = std::make_unique<nav_msgs::msg::Odometry>();
    o->header.stamp = t;
    o->header.frame_id = cerceve_;
    o->child_frame_id = govde_;
    o->pose.pose.position.x = px_;
    o->pose.pose.position.y = py_;
    o->pose.pose.position.z = pz_;
    o->pose.pose.orientation.z = qz;
    o->pose.pose.orientation.w = qw;
    // Hız gövde çerçevesinde verilir.
    const double c = std::cos(yaw_), s = std::sin(yaw_);
    o->twist.twist.linear.x = c * vx_ + s * vy_;
    o->twist.twist.linear.y = -s * vx_ + c * vy_;
    o->twist.twist.linear.z = vz_;

    geometry_msgs::msg::TransformStamped tf;
    tf.header = o->header;
    tf.child_frame_id = govde_;
    tf.transform.translation.x = px_;
    tf.transform.translation.y = py_;
    tf.transform.translation.z = pz_;
    tf.transform.rotation = o->pose.pose.orientation;

    odomPub_->publish(std::move(o));
    tf_->sendTransform(tf);
  }

  double hz_, tau_, azamiIvme_, komutZamanAsimi_;
  std::string cerceve_, govde_;
  double px_ = 0, py_ = 0, pz_ = 0, vx_ = 0, vy_ = 0, vz_ = 0, yaw_ = 0;
  double kx_ = 0, ky_ = 0, kz_ = 0;
  rclcpp::Time sonKomut_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr komutSub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr zamanlayici_;
};

}  // namespace otonom

RCLCPP_COMPONENTS_REGISTER_NODE(otonom::AracSim)
