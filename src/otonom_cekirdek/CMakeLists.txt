cmake_minimum_required(VERSION 3.16)
project(otonom_cekirdek LANGUAGES CXX)

# ROS'a bagli olmayan cekirdek: takipci, gorev durum makinesi, gudum ve
# iha-takip UDP mesaji. Dugumler bunu sarar; burada her sey gtest ile sinanir.

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/iz_takipci.cpp
  src/gorev_makinesi.cpp
  src/gudum.cpp
  src/hedef_mesaji.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cekirdek
    test/test_iz_takipci.cpp
    test/test_gorev_makinesi.cpp
    test/test_gudum.cpp
    test/test_hedef_mesaji.cpp
  )
  target_link_libraries(test_cekirdek ${PROJECT_NAME})
endif()

ament_package()
