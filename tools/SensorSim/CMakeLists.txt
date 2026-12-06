cmake_minimum_required(VERSION 3.16)
project(lidar_render C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(LIDAR_RENDER_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/marsim_render/" CACHE STRING "marsim_render ROOT_DIR")
set(SENSOR_SIM_SHADER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/config/shaders" CACHE STRING "SensorSim shader directory")
add_definitions(-DROOT_DIR="${LIDAR_RENDER_ROOT_DIR}")
add_definitions(-DSENSOR_SIM_SHADER_DIR="${SENSOR_SIM_SHADER_DIR}")

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)
find_package(glfw3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenMP REQUIRED)
find_package(jsoncpp REQUIRED)

include_directories(${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

add_library(glad STATIC marsim_render/include/glad/glad.c)
target_include_directories(glad PUBLIC marsim_render/include)
target_link_libraries(glad PUBLIC ${CMAKE_DL_LIBS})
add_library(marsim_render STATIC marsim_render/src/marsim_render.cpp)
target_include_directories(marsim_render PUBLIC marsim_render/include)
target_include_directories(marsim_render PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(marsim_render PUBLIC
  ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} glfw OpenGL::GL
  yaml-cpp OpenMP::OpenMP_CXX glad Eigen3::Eigen)

add_library(protocol STATIC src/protocol.cpp)
target_include_directories(protocol PUBLIC src)
target_link_libraries(protocol PUBLIC Eigen3::Eigen jsoncpp_lib)

add_library(sensor_config STATIC src/sensor_config.cpp)
target_include_directories(sensor_config PUBLIC src)
target_link_libraries(sensor_config PUBLIC Eigen3::Eigen yaml-cpp)

add_library(sensor_geometry STATIC src/sensor_geometry.cpp)
target_link_libraries(sensor_geometry PUBLIC sensor_config Eigen3::Eigen)

add_library(sensor_protocol STATIC src/sensor_protocol.cpp)
target_link_libraries(sensor_protocol PUBLIC protocol Eigen3::Eigen jsoncpp_lib)

add_library(depth_renderer STATIC src/depth_renderer.cpp)
target_link_libraries(depth_renderer PUBLIC
  sensor_config ${PCL_LIBRARIES} glfw OpenGL::GL glad Eigen3::Eigen)

add_library(sensor_scheduler STATIC src/sensor_scheduler.cpp)
target_include_directories(sensor_scheduler PUBLIC src)

add_executable(render_once tests/render_once.cpp)
target_link_libraries(render_once PRIVATE marsim_render)

enable_testing()
add_executable(protocol_test tests/protocol_test.cpp)
target_link_libraries(protocol_test PRIVATE protocol)
add_test(NAME protocol_test COMMAND protocol_test)

add_executable(sensor_config_test tests/sensor_config_test.cpp)
target_link_libraries(sensor_config_test PRIVATE sensor_config)
target_compile_definitions(sensor_config_test PRIVATE
  SENSOR_SIM_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
add_test(NAME sensor_config_test COMMAND sensor_config_test)

add_executable(scene_cloud_test tests/scene_cloud_test.cpp)
target_include_directories(scene_cloud_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(scene_cloud_test PRIVATE ${PCL_LIBRARIES})
target_compile_definitions(scene_cloud_test PRIVATE
  SENSOR_SIM_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
add_test(NAME scene_cloud_test COMMAND scene_cloud_test)

add_executable(sensor_geometry_test tests/sensor_geometry_test.cpp)
target_link_libraries(sensor_geometry_test PRIVATE sensor_geometry sensor_config)
add_test(NAME sensor_geometry_test COMMAND sensor_geometry_test)

add_executable(sensor_protocol_test tests/sensor_protocol_test.cpp)
target_link_libraries(sensor_protocol_test PRIVATE sensor_protocol protocol)
target_compile_definitions(sensor_protocol_test PRIVATE
  SENSOR_SIM_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
add_test(NAME sensor_protocol_test COMMAND sensor_protocol_test)

add_executable(sensor_scheduler_test tests/sensor_scheduler_test.cpp)
target_link_libraries(sensor_scheduler_test PRIVATE sensor_scheduler)
add_test(NAME sensor_scheduler_test COMMAND sensor_scheduler_test)

# Requires an OpenGL context; run explicitly under DISPLAY or Xvfb instead of ctest.
add_executable(depth_renderer_test tests/depth_renderer_test.cpp)
target_link_libraries(depth_renderer_test PRIVATE depth_renderer sensor_geometry marsim_render)
target_compile_definitions(depth_renderer_test PRIVATE
  SENSOR_SIM_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")

add_executable(lidar_render_tcp src/lidar_render_tcp.cpp)
target_link_libraries(lidar_render_tcp PRIVATE protocol marsim_render sensor_config)

add_executable(sensor_sim_tcp src/sensor_sim_tcp.cpp)
target_link_libraries(sensor_sim_tcp PRIVATE
  sensor_config sensor_geometry sensor_protocol sensor_scheduler
  depth_renderer marsim_render)
