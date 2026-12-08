cmake_minimum_required(VERSION 3.22)
project(kic_gazebo_state_probe LANGUAGES CXX)

find_package(gz-sim8 REQUIRED)
add_executable(kic_gazebo_state_probe main.cc)
target_compile_features(kic_gazebo_state_probe PRIVATE cxx_std_17)
target_link_libraries(kic_gazebo_state_probe PRIVATE gz-sim8::gz-sim8)
target_compile_definitions(kic_gazebo_state_probe PRIVATE KIC_GZ_SIM_VERSION="${gz-sim8_VERSION}")
