cmake_minimum_required(VERSION 3.16)
project(bipedo_policy CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)

# onnxruntime precompilado que ya trae unitree_rl_mjlab (deploy/thirdparty).
set(ORT_DIR "$ENV{HOME}/unitree_rl_mjlab/deploy/thirdparty/onnxruntime-linux-x64-1.22.0"
    CACHE PATH "onnxruntime")

add_library(BipedoPolicy SHARED BipedoPolicy.cc)
target_include_directories(BipedoPolicy PRIVATE ${ORT_DIR}/include)
target_link_libraries(BipedoPolicy PRIVATE
  gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13
  ${ORT_DIR}/lib/libonnxruntime.so.1)
set_target_properties(BipedoPolicy PROPERTIES BUILD_RPATH "${ORT_DIR}/lib")
