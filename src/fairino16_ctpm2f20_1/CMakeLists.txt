cmake_minimum_required(VERSION 3.22)
project(fairino16_ctpm2f20_1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------------------------------------
# 1. 依赖声明 (REQUIRED)
# --------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
# [新增] 显式查找 moveit_core，因为我们用了 trajectory_processing
find_package(moveit_core REQUIRED) 
find_package(example_interfaces REQUIRED)

# --------------------------------------------------
# 2. 包含路径
# --------------------------------------------------
include_directories(
    include
    ${moveit_ros_planning_interface_INCLUDE_DIRS}
    ${moveit_core_INCLUDE_DIRS} 
)

# --------------------------------------------------
# 3. 可执行文件 (Executables)
# --------------------------------------------------
# --- 原有节点 ---
add_executable(simple_pick_place_5 src/simple_pick_place_5.cpp) 

# --- [新增] 标定验证节点 ---
add_executable(calibration_verify src/calibration_verify.cpp)

# --------------------------------------------------
# 4. 节点依赖关系 (ament_target_dependencies)
# --------------------------------------------------

# --- 原有节点的依赖 ---
ament_target_dependencies(simple_pick_place_5
    rclcpp
    geometry_msgs
    trajectory_msgs
    tf2_geometry_msgs
    moveit_ros_planning_interface
    moveit_core
    example_interfaces
)

# --- [新增] 标定验证节点的依赖 ---
ament_target_dependencies(calibration_verify
    rclcpp
    geometry_msgs
    tf2_geometry_msgs
    moveit_ros_planning_interface
    moveit_core
)

# --------------------------------------------------
# 5. 节点链接库 (target_link_libraries)
# --------------------------------------------------
# --- 原有节点链接 ---
target_link_libraries(simple_pick_place_5
    ${moveit_ros_planning_interface_LIBRARIES}
    ${moveit_core_LIBRARIES}
)

# --- [新增] 标定验证节点链接 ---
target_link_libraries(calibration_verify
    ${moveit_ros_planning_interface_LIBRARIES}
    ${moveit_core_LIBRARIES}
)

# --------------------------------------------------
# 6. 安装 (Install)
# --------------------------------------------------
install(TARGETS
    simple_pick_place_5
    calibration_verify  # <--- [新增] 将新节点加入安装列表
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
    launch
    config
    meshes
    DESTINATION share/${PROJECT_NAME}
)

# --------------------------------------------------
# 7. 导出依赖
# --------------------------------------------------
ament_export_dependencies(
    rclcpp
    geometry_msgs
    trajectory_msgs
    tf2_geometry_msgs
    moveit_ros_planning_interface
    moveit_core
    example_interfaces
)

ament_package()