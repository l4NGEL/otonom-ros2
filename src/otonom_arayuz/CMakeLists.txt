cmake_minimum_required(VERSION 3.16)
project(otonom_arayuz)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Hedef.msg"
  "msg/KameraHedefi.msg"
  "msg/GorevDurumu.msg"
  "srv/GorevKomutu.srv"
  "action/NoktayaGit.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
