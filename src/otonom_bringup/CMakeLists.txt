cmake_minimum_required(VERSION 3.16)
project(otonom_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Butun yigin: kalkis, arama, takip, hedef kaybi, odometri kesintisi, eve donus.
  add_launch_test(test/test_gorev_akisi.py TIMEOUT 300)
  # UDP koprusu: altin baytlar ROS mesajina dogru cevriliyor mu, bozuk datagram atiliyor mu.
  add_launch_test(test/test_hedef_kopru.py TIMEOUT 60)
endif()

ament_package()
