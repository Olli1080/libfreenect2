# tests/CMakeLists.txt — library tests that need no Kinect

# Next to the library, so that Windows finds the DLLs
function(freenect2_add_test_executable name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE freenect2)
  set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)
endfunction()

freenect2_add_test_executable(pipeline_swap_test)
add_test(NAME pipeline_swap_test COMMAND pipeline_swap_test)

# The library does not export the device control, the test compiles it itself
freenect2_add_test_executable(device_test)
target_sources(device_test PRIVATE ${PROJECT_SOURCE_DIR}/src/device_impl.cpp)
add_test(NAME device_test COMMAND device_test)
set_tests_properties(device_test PROPERTIES TIMEOUT 60)

# One process per case: a broken replay device crashes or hangs rather than fails
freenect2_add_test_executable(replay_test)
foreach(case
    stop_without_start
    stop_twice
    start_twice
    documented_file_name
    underscores_in_path_and_prefix
    malformed_names_are_skipped
    all_frames_are_delivered
    binary_content)
  add_test(NAME replay_${case} COMMAND replay_test ${case})
  set_tests_properties(replay_${case} PROPERTIES TIMEOUT 20)
endforeach()
