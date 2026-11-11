// iha-takip görüntü hattından gelen UDP hedef mesajlarını ROS'a taşır.
//
// Soket ayrı bir iş parçacığında poll() ile okunur; çözülen her datagram
// kamera/hedef konusuna KameraHedefi olarak yayınlanır (rclcpp yayıncısı iş
// parçacığı güvenlidir). CRC/uzunluk/sihirli bayt tutmayan datagramlar sayılıp
// atılır. Düğüm kapanırken iş parçacığı en geç bir poll süresi içinde durur.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <otonom_arayuz/msg/kamera_hedefi.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "otonom_cekirdek/hedef_mesaji.hpp"

namespace otonom {

using KameraHedefi = otonom_arayuz::msg::KameraHedefi;

class HedefKopru : public rclcpp::Node {
public:
  explicit HedefKopru(const rclcpp::NodeOptions& secenekler) : Node("hedef_kopru", secenekler) {
    const auto port = declare_parameter<int64_t>("port", 5700);
    cerceve_ = declare_parameter("cerceve", std::string("kamera"));
    pub_ = create_publisher<KameraHedefi>("kamera/hedef", 10);

    soket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (soket_ < 0) throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
    int evet = 1;
    ::setsockopt(soket_, SOL_SOCKET, SO_REUSEADDR, &evet, sizeof evet);
    sockaddr_in adres{};
    adres.sin_family = AF_INET;
    adres.sin_addr.s_addr = htonl(INADDR_ANY);
    adres.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(soket_, reinterpret_cast<sockaddr*>(&adres), sizeof adres) < 0) {
      const std::string hata = std::strerror(errno);
      ::close(soket_);
      throw std::runtime_error("bind " + std::to_string(port) + ": " + hata);
    }
    RCLCPP_INFO(get_logger(), "UDP %ld dinleniyor", static_cast<long>(port));
    is_ = std::thread([this] { oku(); });
  }

  ~HedefKopru() override {
    dur_ = true;
    if (is_.joinable()) is_.join();
    ::close(soket_);
  }

private:
  void oku() {
    pollfd p{soket_, POLLIN, 0};
    std::uint8_t tampon[512];
    while (!dur_) {
      if (::poll(&p, 1, 100) <= 0) continue;
      const ssize_t n = ::recv(soket_, tampon, sizeof tampon, 0);
      if (n <= 0) continue;
      const auto m = hedef_mesaji::coz(tampon, static_cast<std::size_t>(n));
      if (!m) {
        ++hatali_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "gecersiz datagram (%zd bayt), toplam %lu", n,
                             static_cast<unsigned long>(hatali_.load()));
        continue;
      }
      auto k = std::make_unique<KameraHedefi>();
      k->header.stamp = now();
      k->header.frame_id = cerceve_;
      k->sira = m->sira;
      k->takip_no = m->takipNo;
      k->gecerli = m->gecerli;
      k->olculdu = m->olculdu;
      k->azimut_hatasi = m->azimut;
      k->elevasyon_hatasi = m->elevasyon;
      k->skor = m->skor;
      k->hat_gecikmesi_us = m->gecikmeUs;
      k->kutu_var = m->kutuVar;
      k->kutu_cx = m->kutuCx;
      k->kutu_cy = m->kutuCy;
      k->kutu_w = m->kutuW;
      k->kutu_h = m->kutuH;
      pub_->publish(std::move(k));
    }
  }

  std::string cerceve_;
  int soket_ = -1;
  std::atomic<bool> dur_{false};
  std::atomic<std::uint64_t> hatali_{0};
  std::thread is_;
  rclcpp::Publisher<KameraHedefi>::SharedPtr pub_;
};

}  // namespace otonom

RCLCPP_COMPONENTS_REGISTER_NODE(otonom::HedefKopru)
