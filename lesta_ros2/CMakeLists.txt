cmake_minimum_required(VERSION 3.8)
project(lesta_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# ---------------------------------------------------------------- dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(height_mapping_core REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# LibTorch (C++ API of PyTorch)
# Search order: system install (/opt/libtorch) -> CMake prefix path -> python package
if(EXISTS "/opt/libtorch/share/cmake/Torch/TorchConfig.cmake")
  list(APPEND CMAKE_PREFIX_PATH "/opt/libtorch")
endif()
find_package(Torch QUIET)
if(NOT Torch_FOUND)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    execute_process(
      COMMAND ${Python3_EXECUTABLE} -c "import torch; print(torch.utils.cmake_prefix_path)"
      OUTPUT_VARIABLE TORCH_CMAKE_PREFIX_PATH
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET)
    if(TORCH_CMAKE_PREFIX_PATH)
      list(APPEND CMAKE_PREFIX_PATH "${TORCH_CMAKE_PREFIX_PATH}")
    endif()
  endif()
  find_package(Torch REQUIRED)
endif()

# ------------------------------------------------------------------ interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SaveTrainingData.srv"
  DEPENDENCIES std_msgs
)

# ------------------------------------------------------------------- executables
set(LESTA_ROS_DEPENDENCIES
  rclcpp
  std_msgs
  sensor_msgs
  visualization_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  pcl_conversions
  grid_map_core
  grid_map_msgs
  grid_map_ros
  height_mapping_core
  ament_index_cpp
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

# Node: Label generation
add_executable(label_generation_node
  src/ros/label_generation_node.cpp
  src/core/HeightMapper.cpp
  src/core/GlobalMapper.cpp
  src/core/FeatureExtractor.cpp
  src/core/LabelGenerator.cpp
)
target_include_directories(label_generation_node PRIVATE include)
target_include_directories(label_generation_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${TORCH_INCLUDE_DIRS})
ament_target_dependencies(label_generation_node ${LESTA_ROS_DEPENDENCIES})
target_link_libraries(label_generation_node
  ${PCL_LIBRARIES}
  "${cpp_typesupport_target}"
)

# Node: Traversability prediction
add_executable(trav_prediction_node
  src/ros/trav_prediction_node.cpp
  src/core/HeightMapper.cpp
  src/core/FeatureExtractor.cpp
  src/core/TraversabilityNetwork.cpp
  src/core/TraversabilityEstimator.cpp
)
target_include_directories(trav_prediction_node PRIVATE include)
target_include_directories(trav_prediction_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${TORCH_INCLUDE_DIRS})
ament_target_dependencies(trav_prediction_node ${LESTA_ROS_DEPENDENCIES})
target_link_libraries(trav_prediction_node
  ${PCL_LIBRARIES}
  ${TORCH_LIBRARIES}
)

# Node: Traversability mapping
add_executable(trav_mapping_node
  src/ros/trav_mapping_node.cpp
  src/core/HeightMapper.cpp
  src/core/GlobalMapper.cpp
  src/core/FeatureExtractor.cpp
  src/core/TraversabilityNetwork.cpp
  src/core/TraversabilityEstimator.cpp
  src/core/TraversabilityMapper.cpp
)
target_include_directories(trav_mapping_node PRIVATE include)
target_include_directories(trav_mapping_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${TORCH_INCLUDE_DIRS})
ament_target_dependencies(trav_mapping_node ${LESTA_ROS_DEPENDENCIES})
target_link_libraries(trav_mapping_node
  ${PCL_LIBRARIES}
  ${TORCH_LIBRARIES}
)

# Node: Offline traversability mapping from PCD keyframes
add_executable(offline_trav_mapping_node
  src/ros/offline_trav_mapping_node.cpp
  src/core/HeightMapper.cpp
  src/core/FeatureExtractor.cpp
  src/core/TraversabilityNetwork.cpp
  src/core/TraversabilityEstimator.cpp
)
target_include_directories(offline_trav_mapping_node PRIVATE include)
target_include_directories(offline_trav_mapping_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${TORCH_INCLUDE_DIRS})
ament_target_dependencies(offline_trav_mapping_node rclcpp geometry_msgs grid_map_core height_mapping_core)
target_link_libraries(offline_trav_mapping_node ${PCL_LIBRARIES} ${TORCH_LIBRARIES})
set_target_properties(offline_trav_mapping_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

# --------------------------------------------------------------------- install
install(TARGETS
  label_generation_node
  trav_prediction_node
  trav_mapping_node
  offline_trav_mapping_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
