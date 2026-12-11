cmake_minimum_required(VERSION 3.8)
project(orthoalign_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Trouver les dépendances
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(orthoalign_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

# Créer l'exécutable
add_executable(hexapod_bridge_cpp src/hexapod_bridge_cpp.cpp)

# Lier les dépendances
ament_target_dependencies(hexapod_bridge_cpp
  rclcpp
  orthoalign_interfaces
  std_srvs
  std_msgs
)

# Installer l'exécutable
install(TARGETS
  hexapod_bridge_cpp
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()