# CMakeLists.txt: generates the project's ROS messages (C++ and Python) from the four .msg files.

# --- Project ---
cmake_minimum_required(VERSION 3.16)
project(ids_interfaces)

# --- Dependencies ---
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# --- Targets ---
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/JointReference.msg"
    "msg/JointMeasurement.msg"
    "msg/IdsStatus.msg"
    "msg/AttackTruth.msg"
    DEPENDENCIES std_msgs
)

# --- Export ---
ament_export_dependencies(rosidl_default_runtime)
ament_package()
