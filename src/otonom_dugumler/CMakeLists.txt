cmake_minimum_required(VERSION 3.16)
project(otonom_dugumler LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(otonom_arayuz REQUIRED)
find_package(otonom_cekirdek REQUIRED)

# Bilesenler: tek konteynerde surec ici iletisimle ya da tek basina calisir.
add_library(otonom_bilesenler SHARED
  src/arac_sim.cpp
  src/hedef_sim.cpp
  src/takip.cpp
  src/navigasyon.cpp
  src/hedef_kopru.cpp
)
ament_target_dependencies(otonom_bilesenler
  rclcpp rclcpp_action rclcpp_components geometry_msgs nav_msgs tf2_ros otonom_arayuz)
target_link_libraries(otonom_bilesenler otonom_cekirdek::otonom_cekirdek)

rclcpp_components_register_node(otonom_bilesenler PLUGIN "otonom::AracSim" EXECUTABLE arac_sim)
rclcpp_components_register_node(otonom_bilesenler PLUGIN "otonom::HedefSim" EXECUTABLE hedef_sim)
rclcpp_components_register_node(otonom_bilesenler PLUGIN "otonom::Takip" EXECUTABLE takip)
rclcpp_components_register_node(otonom_bilesenler PLUGIN "otonom::Navigasyon" EXECUTABLE navigasyon)
rclcpp_components_register_node(otonom_bilesenler PLUGIN "otonom::HedefKopru" EXECUTABLE hedef_kopru)

# Gorev yoneticisi bir lifecycle dugumu; launch dosyasi configure/activate gecislerini yapar.
add_executable(gorev_yonetici src/gorev_yonetici.cpp)
ament_target_dependencies(gorev_yonetici
  rclcpp rclcpp_action rclcpp_lifecycle lifecycle_msgs nav_msgs otonom_arayuz)
target_link_libraries(gorev_yonetici otonom_cekirdek::otonom_cekirdek)

install(TARGETS otonom_bilesenler
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS gorev_yonetici DESTINATION lib/${PROJECT_NAME})

ament_package()
