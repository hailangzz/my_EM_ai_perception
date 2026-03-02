cmake_minimum_required(VERSION 3.5)
project(utils)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(PERF_TEST "Turn on perfomance test" OFF)
if(PERF_TEST)
  add_definitions(-D PERF_TEST)
endif()
option(DEBUG_LOG "Turn on debug log" OFF)
if(DEBUG_LOG)
  add_definitions(-D DEBUG_LOG)
endif()

file(GLOB_RECURSE CORE_SRC "src/*.cpp")
file(GLOB_RECURSE PUB_HEADER "include/*.h")

add_library(${PROJECT_NAME} SHARED ${CORE_SRC})
target_link_libraries(${PROJECT_NAME} glog)
target_include_directories(${PROJECT_NAME} PUBLIC include)

install(TARGETS ${PROJECT_NAME}
  # EXPORT ${PROJECT_NAME}Config
  # LIBRARY DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib
  PUBLIC_HEADER DESTINATION include/${PROJECT_NAME}
)

# set_target_properties(${PROJECT_NAME} PROPERTIES PUBLIC_HEADER 
#   "include/euler_angle_for_ros.h;include/logging.h;include/perf_test.h;include/sample_rate.h;include/tictoc.h;include/utils.h")

# include (CMakePackageConfigHelpers)
# set (dest share/${PROJECT_NAME}/cmake)

# install(TARGETS ${PROJECT_NAME}
#   EXPORT ${PROJECT_NAME}Config
#   LIBRARY DESTINATION lib/${PROJECT_NAME}
#   PUBLIC_HEADER DESTINATION include/${PROJECT_NAME}
# )

# install (
#     EXPORT ${PROJECT_NAME}Config
#     DESTINATION ${CMAKE_CURRENT_LIST_DIR}/cmake
# )

# write_basic_package_version_file(
#   ${CMAKE_CURRENT_LIST_DIR}/cmake/${PROJECT_NAME}ConfigVersion.cmake
#   VERSION 1.0.0
#   COMPATIBILITY AnyNewerVersion
# )

# install (
#     FILES
#     ${CMAKE_CURRENT_LIST_DIR}/cmake/${PROJECT_NAME}Config.cmake
#     ${CMAKE_CURRENT_LIST_DIR}/cmake/${PROJECT_NAME}ConfigVersion.cmake
#     DESTINATION ${dest}
# )