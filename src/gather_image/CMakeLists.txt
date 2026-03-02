cmake_minimum_required(VERSION 3.5.0)
project(gather_image)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fPIC -Wl,--allow-shlib-undefined")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC -std=c++14 -Wl,--allow-shlib-undefined")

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
  ${CMAKE_CURRENT_SOURCE_DIR}/common_struct
  ${CMAKE_CURRENT_SOURCE_DIR}/gather_image
  )


file(GLOB_RECURSE native_srcs 
    ${CMAKE_CURRENT_SOURCE_DIR}/common_struct/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/gather_image/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp
    )

add_executable(${PROJECT_NAME}
               ${native_srcs}
               )

target_link_libraries(
                      ${PROJECT_NAME}
                      ${catkin_LIBRARIES} 
                      ${OpenCV_LIBS}
                      ${PCL_LIBRARIES}
                    )

install(TARGETS 
        ${PROJECT_NAME}
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
        ) 

install(DIRECTORY
        launch
        DESTINATION share/${PROJECT_NAME}
        )

install(FILES 
      DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
      )
