cmake_minimum_required(VERSION 2.8.3)
project(point_lio)

SET(CMAKE_BUILD_TYPE "Debug")

ADD_COMPILE_OPTIONS(-std=c++14 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set( CMAKE_CXX_FLAGS "-std=c++14 -O3" ) 

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions" )
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14 -pthread -std=c++0x -std=c++14 -fexceptions")

message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)" )
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number:  ${N}")
  if(N GREATER 5)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=4)
    message("core for MP:  3")
  elseif(N GREATER 3)
    math(EXPR PROC_NUM "${N} - 2")
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM="${PROC_NUM}")
    message("core for MP:  ${PROC_NUM}")
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

find_package(PythonLibs REQUIRED)
find_path(MATPLOTLIB_CPP_INCLUDE_DIRS "matplotlibcpp.h")

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  sensor_msgs
  roscpp
  rospy
  std_msgs
  pcl_ros
  tf
  livox_ros_driver
  message_generation
  eigen_conversions
)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED)

message(Eigen: ${EIGEN3_INCLUDE_DIR})

include_directories(
	${catkin_INCLUDE_DIRS} 
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${PYTHON_INCLUDE_DIRS}
  include)

link_directories(
	include
	${PCL_LIBRARY_DIRS}
)

generate_messages(
 DEPENDENCIES
 geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp rospy std_msgs message_runtime
  DEPENDS EIGEN3 PCL
  INCLUDE_DIRS
)

add_executable(pointlio_mapping src/laserMapping.cpp src/laserMapping_node.cpp
                src/li_initialization.cpp src/parameters.cpp src/preprocess.cpp src/Estimator.cpp 
                src/IMU_Processing.cpp src/trace.cpp)
target_link_libraries(pointlio_mapping ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES})
target_include_directories(pointlio_mapping PRIVATE ${PYTHON_INCLUDE_DIRS})

# ROS 非依存の実行ハーネス(agents/plans/ros-free-harness.md)。ROS のメッセージ型にはリンクするが、roscore もノードも使わない
find_package(yaml-cpp REQUIRED)
set(POINTLIO_CORE_SOURCES src/laserMapping.cpp
                src/li_initialization.cpp src/parameters.cpp src/preprocess.cpp src/Estimator.cpp 
                src/IMU_Processing.cpp src/trace.cpp)
add_executable(pointlio_offline src/offline_main.cpp src/harness_input.cpp src/yaml_params.cpp
                src/offline_output.cpp ${POINTLIO_CORE_SOURCES})
target_link_libraries(pointlio_offline ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} ${YAML_CPP_LIBRARIES})
target_include_directories(pointlio_offline PRIVATE ${PYTHON_INCLUDE_DIRS} ${YAML_CPP_INCLUDE_DIR})

find_package(OpenSSL QUIET)
if(OPENSSL_FOUND)
  add_executable(pointlio_trace_replay tests/trace/trace_replay.cpp src/harness_input.cpp src/yaml_params.cpp
                  ${POINTLIO_CORE_SOURCES})
  target_link_libraries(pointlio_trace_replay ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES}
                        ${YAML_CPP_LIBRARIES} ${OPENSSL_CRYPTO_LIBRARY})
  target_include_directories(pointlio_trace_replay PRIVATE src ${PYTHON_INCLUDE_DIRS}
                             ${YAML_CPP_INCLUDE_DIR} ${OPENSSL_INCLUDE_DIR})
else()
  message(STATUS "pointlio_trace_replay requires OpenSSL development files")
endif()

add_executable(trace_preprocess_dump tests/trace/preprocess_dump.cpp src/harness_input.cpp src/yaml_params.cpp
                ${POINTLIO_CORE_SOURCES})
target_link_libraries(trace_preprocess_dump ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} ${YAML_CPP_LIBRARIES})
target_include_directories(trace_preprocess_dump PRIVATE src ${PYTHON_INCLUDE_DIRS} ${YAML_CPP_INCLUDE_DIR})

# ハーネスのテスト(tests/harness)。rosbag は比較の基準を bag から読むためだけに使う
find_package(rosbag QUIET)
if(rosbag_FOUND)
  add_executable(harness_tests tests/harness/harness_tests.cpp src/harness_input.cpp src/yaml_params.cpp
                  src/offline_output.cpp ${POINTLIO_CORE_SOURCES})
  target_link_libraries(harness_tests ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} ${YAML_CPP_LIBRARIES}
                        ${rosbag_LIBRARIES})
  target_include_directories(harness_tests PRIVATE src ${PYTHON_INCLUDE_DIRS} ${YAML_CPP_INCLUDE_DIR} ${rosbag_INCLUDE_DIRS})
endif()




# 数学と状態の表現の L1 テスト(tests/math)。googletest はイメージの libgtest-dev
find_package(GTest QUIET)
if(GTEST_FOUND)
  add_executable(trace_tests tests/trace/trace_tests.cpp src/trace.cpp src/IMU_Processing.cpp)
  target_link_libraries(trace_tests ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} GTest::GTest GTest::Main)
  target_include_directories(trace_tests PRIVATE src ${PYTHON_INCLUDE_DIRS})
  add_executable(math_tests tests/math/math_tests.cpp ${POINTLIO_CORE_SOURCES})
  target_link_libraries(math_tests ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} GTest::GTest GTest::Main)
  target_include_directories(math_tests PRIVATE src ${PYTHON_INCLUDE_DIRS})
  add_executable(ub_tests tests/math/ub_tests.cpp)
  target_link_libraries(ub_tests GTest::GTest GTest::Main -fsanitize=undefined -fno-sanitize-recover=undefined)
  target_compile_options(ub_tests PRIVATE -fsanitize=undefined -fno-sanitize-recover=undefined)
  target_include_directories(ub_tests PRIVATE include)
  add_executable(preprocess_tests tests/preprocess/preprocess_tests.cpp ${POINTLIO_CORE_SOURCES})
  target_link_libraries(preprocess_tests ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} GTest::GTest GTest::Main)
  target_include_directories(preprocess_tests PRIVATE src ${PYTHON_INCLUDE_DIRS})
  add_executable(ivox_tests tests/ivox/ivox_tests.cpp ${POINTLIO_CORE_SOURCES})
  target_link_libraries(ivox_tests ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} GTest::GTest GTest::Main)
  target_include_directories(ivox_tests PRIVATE src ${PYTHON_INCLUDE_DIRS})
  add_executable(tsan_tests EXCLUDE_FROM_ALL tests/math/tsan_tests.cpp ${POINTLIO_CORE_SOURCES})
  target_link_libraries(tsan_tests ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} GTest::GTest GTest::Main)
  target_include_directories(tsan_tests PRIVATE src ${PYTHON_INCLUDE_DIRS})
endif()

# 数学と状態の表現の L2 ゴールデン出力の生成と照合(golden/math)
add_executable(math_golden tests/math/math_golden.cpp ${POINTLIO_CORE_SOURCES})
target_link_libraries(math_golden ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES})
target_include_directories(math_golden PRIVATE src ${PYTHON_INCLUDE_DIRS})

# 前処理の L2 ゴールデン出力の生成と照合(golden/preprocess)
add_executable(preprocess_golden tests/preprocess/preprocess_golden.cpp ${POINTLIO_CORE_SOURCES})
target_link_libraries(preprocess_golden ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES})
target_include_directories(preprocess_golden PRIVATE src ${PYTHON_INCLUDE_DIRS})

# iVox の L2 ゴールデン出力の生成と照合(golden/ivox)
add_executable(ivox_golden tests/ivox/ivox_golden.cpp ${POINTLIO_CORE_SOURCES})
target_link_libraries(ivox_golden ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES})
target_include_directories(ivox_golden PRIVATE src ${PYTHON_INCLUDE_DIRS})
