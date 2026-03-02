
file(GLOB proto_files ${CMAKE_CURRENT_LIST_DIR}/*.proto)
set(proto_gen_folder ${CMAKE_CURRENT_BINARY_DIR}/)
protobuf_380_generate_cpp_py(${proto_gen_folder} proto_srcs proto_hdrs proto_python ${proto_files})
message("protobuf_380_generate_cpp_py:\n"
        "   proto_gen_folder: ${proto_gen_folder} \n"
        "   proto_hdrs: ${proto_hdrs} \n"
        "   proto_srcs: ${proto_srcs} \n"
        "   proto_python: ${proto_python} \n"
        )

add_library(perception_proto_temp ${proto_hdrs} ${proto_srcs} ${proto_python})
target_link_libraries(perception_proto_temp PUBLIC protobuf_3.8.0)
target_include_directories(perception_proto_temp PUBLIC ${proto_gen_folder})
