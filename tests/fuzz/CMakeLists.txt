# libFuzzer targets for the code that takes data from the device, see tools/wsl/fuzz.sh

if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  message(FATAL_ERROR "BUILD_FUZZERS needs Clang, which has libFuzzer")
endif()

function(freenect2_add_fuzzer name) # further arguments: the sources under src/ it exercises or needs
  add_executable(${name} ${name}.cpp)
  foreach(source IN LISTS ARGN)
    target_sources(${name} PRIVATE ${PROJECT_SOURCE_DIR}/src/${source})
  endforeach()
  target_link_libraries(${name} PRIVATE freenect2_support freenect2_logging)
  target_compile_options(${name} PRIVATE -fsanitize=fuzzer)
  target_link_options(${name} PRIVATE -fsanitize=fuzzer)
  set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)
endfunction()

freenect2_add_fuzzer(depth_parser_fuzz depth_packet_stream_parser.cpp)
freenect2_add_fuzzer(rgb_parser_fuzz rgb_packet_stream_parser.cpp)
freenect2_add_fuzzer(cpu_depth_fuzz cpu_depth_packet_processor.cpp frame_listener_impl.cpp)
