cmake_minimum_required(VERSION 3.10)
project(tmcl_replication_demo CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_FLAGS "-O3 ${CMAKE_CXX_FLAGS}")

find_package(Eigen3 REQUIRED)
find_package(OpenCV 4.5 REQUIRED)
find_package(Boost COMPONENTS serialization system filesystem REQUIRED)
find_package(nlohmann_json 3.2.0 REQUIRED)
find_package(Python COMPONENTS Development REQUIRED)

set(NCORE ${CMAKE_CURRENT_SOURCE_DIR}/../../ncore)
include_directories(${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR} ${Boost_INCLUDE_DIRS} ${Python_INCLUDE_DIRS}
  ${NCORE}/nmcl/include ${NCORE}/nsensors/include ${NCORE}/nmap/include ${NCORE}/ndl/include ${NCORE}/nengine/include)
link_directories(${NCORE}/build/lib)

# Uses the authors' NMCLEngine (ncore/nengine), i.e. the same engine as their offline
# evaluation harness ncore/nengine/tst/main.cpp, fed with simulated data.
add_executable(SynthTextMCL SynthTextMCL.cpp)
target_link_libraries(SynthTextMCL NEGNINE NMCL NMAP NDL NSENSORS ${OpenCV_LIBS}
  nlohmann_json::nlohmann_json ${Boost_LIBRARIES} ${Python_LIBRARIES})

add_executable(TextRecoDemo TextRecoDemo.cpp)
target_link_libraries(TextRecoDemo NMCL NDL NSENSORS ${OpenCV_LIBS} nlohmann_json::nlohmann_json ${Boost_LIBRARIES})
