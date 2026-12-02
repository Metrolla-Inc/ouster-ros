cmake_minimum_required(VERSION 3.10.0)
project(metrolla_ouster_pcap)

# Recording playback for the Metrolla driver contract (docs/METROLLA_DRIVER_CONTRACT.md,
# "Recording playback"): os_pcap_driver loads the vendor's os_cloud and os_pcap components
# (ouster_ros, built with BUILD_PCAP=ON) into one process, so the node is PID 1 as the live
# os_driver is. No vendor code is compiled here.

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(class_loader REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra)

add_executable(os_pcap_driver src/os_pcap_driver.cpp)
ament_target_dependencies(os_pcap_driver
  ament_index_cpp
  class_loader
  rclcpp
  rclcpp_components
)

install(TARGETS os_pcap_driver DESTINATION lib/${PROJECT_NAME})

ament_package()
