# CMakeLists.txt: builds the IDS node, its ROS-free parameter library and the ids_replay command.

# --- Project ---
cmake_minimum_required(VERSION 3.16)
project(ids_ros VERSION 2.0.0 LANGUAGES CXX)

# Numbers come from the repository's params.yaml through a generated header.
include(${CMAKE_CURRENT_SOURCE_DIR}/../testbed_params/cmake/testbed_params.cmake)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

# --- Dependencies ---
find_package(ament_cmake QUIET)
if(NOT ament_cmake_FOUND)
    include(CTest)
endif()
find_package(ids_core REQUIRED)
# yaml-cpp reads the IDS parameter file for ids_replay, so offline and live runs use the same
# settings.
find_package(yaml-cpp REQUIRED)

# --- Targets ---
# ROS parameters <-> IdsConfig, plus reading the node's parameter YAML file; kept free of ROS
# so its tests and ids_replay run without ROS.
add_library(ids_ros_parameters STATIC src/parameters.cpp src/parameter_file.cpp)
set_target_properties(ids_ros_parameters PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(ids_ros_parameters PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(ids_ros_parameters PUBLIC ids_core::ids_core)
target_link_libraries(ids_ros_parameters PRIVATE yaml-cpp::yaml-cpp)
# numbers from params.yaml, as the generated header ids_ros/params.hpp
testbed_params_header(ids_ros_parameters)

# ids_replay (v1.4): offline replay command. It needs no ROS, so it is built in every
# environment.
add_executable(ids_replay src/replay_main.cpp)
target_link_libraries(ids_replay ids_ros_parameters)

# The node: subscribes to the trusted reference and the measurements, publishes decisions.
if(ament_cmake_FOUND)
    find_package(rclcpp REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(std_srvs REQUIRED)
    find_package(ids_interfaces REQUIRED)
    add_executable(ids_node src/ids_node.cpp)
    target_link_libraries(ids_node ids_ros_parameters)
    ament_target_dependencies(ids_node rclcpp std_msgs std_srvs ids_interfaces)
    install(TARGETS ids_node ids_replay DESTINATION lib/${PROJECT_NAME})
    install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
endif()

set(IDS_ROS_TESTS test_parameters test_conversions test_parameter_file)

# --- Tests ---
if(BUILD_TESTING)
    if(ament_cmake_FOUND)
        find_package(ament_cmake_gtest REQUIRED)
    else()
        find_package(GTest REQUIRED)
    endif()
    foreach(t ${IDS_ROS_TESTS})
        if(ament_cmake_FOUND)
            ament_add_gtest(${t} test/${t}.cpp)
        else()
            add_executable(${t} test/${t}.cpp)
            target_link_libraries(${t} GTest::gtest_main)
            add_test(NAME ${t} COMMAND ${t})
        endif()
        target_link_libraries(${t} ids_ros_parameters)
        target_compile_definitions(${t} PRIVATE
            IDS_ROS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endforeach()
    if(ament_cmake_FOUND)
        # Checks what each run mode of the launch file starts.
        find_package(ament_cmake_pytest REQUIRED)
        ament_add_pytest_test(test_launch test/test_launch.py TIMEOUT 60)
    endif()
endif()

# --- Export ---
if(ament_cmake_FOUND)
    ament_package()
else()
    # Without ament, install it as a normal program.
    install(TARGETS ids_replay DESTINATION bin)
endif()
