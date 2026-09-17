cmake_minimum_required(VERSION 3.0.2)
project(das_gui)

# C++14 standard
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  image_transport
  cv_bridge
  rosbag
  topic_tools
  nlink_parser
  tf
  tf2_geometry_msgs
  lslidar_cx_driver
)

# Find Qt5
find_package(Qt5 REQUIRED COMPONENTS Widgets Core Gui)

# Enable Qt5 MOC, UIC, and RCC
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

# Find yaml-cpp via pkg-config (avoid cmake module issues with 0.6)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)
include_directories(${YAMLCPP_INCLUDE_DIRS})
link_directories(${YAMLCPP_LIBRARY_DIRS})

# Find Qwt
find_library(QWT_LIBRARY qwt-qt5)
if(NOT QWT_LIBRARY)
  message(FATAL_ERROR "Qwt library (qwt-qt5) not found")
endif()
find_path(QWT_INCLUDE_DIR qwt_plot.h PATHS /usr/include/qwt)
if(NOT QWT_INCLUDE_DIR)
  message(FATAL_ERROR "Qwt headers not found in /usr/include/qwt")
endif()
message(STATUS "QWT_LIBRARY: ${QWT_LIBRARY}")
message(STATUS "QWT_INCLUDE_DIR: ${QWT_INCLUDE_DIR}")

# Package include directories
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES das_gui
  CATKIN_DEPENDS
    roscpp
    std_msgs
    sensor_msgs
    geometry_msgs
    nav_msgs
    image_transport
    cv_bridge
    rosbag
    topic_tools
    nlink_parser
    tf
    tf2_geometry_msgs
  DEPENDS Qt5Widgets
)

# Include directories
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Qt5Widgets_INCLUDE_DIRS}
  ${Qt5Core_INCLUDE_DIRS}
  ${Qt5Gui_INCLUDE_DIRS}
  ${QWT_INCLUDE_DIR}
)

# Qt UI files (if any)
# qt5_wrap_ui(DAS_UI ui/MainWindow.ui)

# Source files
set(DAS_SOURCES
  src/main.cpp
  src/MainWindow.cpp
  src/RosManager.cpp
  src/RosBagController.cpp
  src/ConfigManager.cpp
  src/TopicMonitor.cpp
  src/SensorPanelWidget.cpp
  src/SensorProcessManager.cpp
  src/RecordDialog.cpp
  src/FogImuPanel.cpp
  src/MemsImuPanel.cpp
  src/GnssPanel.cpp
  src/LiDARPanel.cpp
  src/CameraPanel.cpp
  src/UwbPanel.cpp
  src/ImuPlotWidget.cpp
  src/ImageViewWidget.cpp
  src/PointCloudWidget.cpp
)

# Headers with Q_OBJECT — needed for AUTOMOC
set(DAS_HEADERS
  include/das_gui/MainWindow.h
  include/das_gui/RosManager.h
  include/das_gui/RosBagController.h
  include/das_gui/ConfigManager.h
  include/das_gui/TopicMonitor.h
  include/das_gui/SensorPanelWidget.h
  include/das_gui/SensorProcessManager.h
  include/das_gui/RecordDialog.h
  include/das_gui/FogImuPanel.h
  include/das_gui/MemsImuPanel.h
  include/das_gui/GnssPanel.h
  include/das_gui/LiDARPanel.h
  include/das_gui/CameraPanel.h
  include/das_gui/UwbPanel.h
  include/das_gui/ImuPlotWidget.h
  include/das_gui/ImageViewWidget.h
  include/das_gui/PointCloudWidget.h
)

set(BAG_MERGE_SOURCES
  src/bag_merge_main.cpp
  src/BagMergeDialog.cpp
  src/BagMergeWorker.cpp
)

set(BAG_MERGE_HEADERS
  include/das_gui/BagMergeDialog.h
  include/das_gui/BagMergeWorker.h
)

# Build executable
add_executable(das_gui_node ${DAS_SOURCES} ${DAS_HEADERS})
add_executable(bag_merge_gui ${BAG_MERGE_SOURCES} ${BAG_MERGE_HEADERS})

# Link libraries
target_link_libraries(das_gui_node
  ${catkin_LIBRARIES}
  Qt5::Widgets
  Qt5::Core
  Qt5::Gui
  ${QWT_LIBRARY}
  ${YAMLCPP_LIBRARIES}
)

target_link_libraries(bag_merge_gui
  ${catkin_LIBRARIES}
  Qt5::Widgets
  Qt5::Core
  Qt5::Gui
)

# Install
install(TARGETS das_gui_node bag_merge_gui
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config/ launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
