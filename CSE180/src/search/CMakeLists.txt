cmake_minimum_required(VERSION 3.8)
project(search)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# MRTP course package. Its installed CMake config exports the static library
# libnavigator.a as the imported target navigation::navigator
# (MRTP/install/navigation/share/navigation/cmake/navigatorlibExport.cmake).
find_package(navigation REQUIRED)

add_executable(search src/search.cpp)

ament_target_dependencies(search
  rclcpp
  geometry_msgs
  sensor_msgs
  vision_msgs
  visualization_msgs
  tf2
  tf2_ros
)

# Link the course Navigator through its exported target, not by path.
target_link_libraries(search
  navigation::navigator
)

# --- discover: person detector (YOLOv8n through ONNX Runtime) ---------------
find_package(cv_bridge REQUIRED)
find_package(ament_index_cpp REQUIRED)
# ROS-packaged ONNX Runtime; exports the imported target onnxruntime::onnxruntime.
# OpenCV 4.6's dnn module cannot run the YOLOv8 head (docs/discover_plan.md, step 1).
find_package(onnxruntime_vendor REQUIRED)
# dnn is still used, but only for blobFromImage and NMSBoxes, not for inference.
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs dnn)

add_executable(discover src/discover.cpp)

ament_target_dependencies(discover
  rclcpp
  sensor_msgs
  vision_msgs
  cv_bridge
  ament_index_cpp
)

target_link_libraries(discover
  onnxruntime::onnxruntime
  ${OpenCV_LIBS}
)

install(TARGETS
  search
  discover
  DESTINATION lib/${PROJECT_NAME}
)

# The model is found at runtime through ament_index_cpp (share/search/models).
# launch/search.launch.py starts discover and search together.
install(DIRECTORY
  models
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
