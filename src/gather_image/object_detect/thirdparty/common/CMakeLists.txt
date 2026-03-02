cmake_minimum_required(VERSION 3.0)

set(CMAKE_CXX_STANDARD 14)

# if(NOT DEFINED DF_ROOT_DIR)
#     set(DF_ROOT_DIR ${CMAKE_CURRENT_LIST_DIR}/../../)
#     message(STATUS "DF_ROOT_DIR ${DF_ROOT_DIR}")
# endif()

# add_subdirectory(proto)

add_library(common INTERFACE)
target_include_directories(common INTERFACE
        include
        ${DF_ROOT_DIR}/piauto_common
        )
target_link_libraries(common INTERFACE
        pi_localization_client
        pi_msg_utils
        perception_proto_temp
        df_adaptor
        )