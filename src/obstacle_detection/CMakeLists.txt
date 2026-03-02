cmake_minimum_required(VERSION 3.5.0)
project(obstacle_detection)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fPIC -Wl,--allow-shlib-undefined")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC -std=c++14 -Wl,--allow-shlib-undefined")

set(AI_VERSION_MAJOR AI_OBB)
set(AI_VERSION_MINOR 0617)
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/ai_version_in.h ${CMAKE_CURRENT_SOURCE_DIR}/ai_version.h)


find_package(catkin  REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  eigen_conversions
  tf
  image_transport
  cv_bridge
  ai_result_msgs
  actionlib
  actionlib_msgs
  pcl_conversions
  laser_geometry

  common
  common_proto
  common_module_status
)

find_package(PCL 1.10 REQUIRED QUIET)
find_package(Protobuf REQUIRED)
find_package(Boost REQUIRED)

INCLUDE_DIRECTORIES(${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  )



catkin_package(CATKIN_DEPENDS ${PACKAGE_DEPENDENCIES} roscpp std_msgs message_runtime geometry_msgs actionlib actionlib_msgs)

find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})


include_directories(include ${catkin_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/common/include
  
  ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/librknn_api/include
  ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/opencv/opencv-linux-aarch64/share/OpenCV
  ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/rga/include

  ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/rknn_cnn
  ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/sort_tracker

  ${CMAKE_CURRENT_SOURCE_DIR}/common_struct
  ${CMAKE_CURRENT_SOURCE_DIR}/pose_transition
  ${CMAKE_CURRENT_SOURCE_DIR}/object_detect
  ${CMAKE_CURRENT_SOURCE_DIR}/sub_pub_callback
  ${CMAKE_CURRENT_SOURCE_DIR}/obstacle_work
  )


file(GLOB_RECURSE ai_srcs 
    ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/rknn_cnn/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/sort_tracker/*.cpp

    ${CMAKE_CURRENT_SOURCE_DIR}/pose_transition/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/sub_pub_callback/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/obstacle_work/*.cpp

    ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp
    )

add_executable(${PROJECT_NAME}
               ${ai_srcs}
               )

target_link_libraries(
                      ${PROJECT_NAME}
                      ${catkin_LIBRARIES} 
                      ${OpenCV_LIBS}
                      ${PCL_LIBRARIES}
                      ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/librknn_api/aarch64/librknnrt.so 
                      ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/rga/lib/Linux/aarch64/librga.so
                    )

install(TARGETS 
        ${PROJECT_NAME}
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
        ) 

install(DIRECTORY
        config
        launch
        object_detect/model
        DESTINATION share/${PROJECT_NAME}
        )

install(FILES 
      ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/librknn_api/aarch64/librknnrt.so 
      ${CMAKE_CURRENT_SOURCE_DIR}/object_detect/thirdparty/rga/lib/Linux/aarch64/librga.so   
      DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
      )

install(FILES 
      ${CMAKE_CURRENT_SOURCE_DIR}/ai_version.h   
      DESTINATION share/${PROJECT_NAME}
      )
