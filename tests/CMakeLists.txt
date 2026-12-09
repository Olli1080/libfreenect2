# tests/CMakeLists.txt — library tests that need no Kinect

# Next to the library, so that Windows finds the DLLs
function(freenect2_add_test_executable name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE freenect2)
  set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)
endfunction()

freenect2_add_test_executable(pipeline_swap_test)
add_test(NAME pipeline_swap_test COMMAND pipeline_swap_test)
freenect2_add_test_executable(command_transaction_test)
add_test(NAME command_transaction_test COMMAND command_transaction_test)

# The library does not export the device control and search, these tests compile them themselves
freenect2_add_test_executable(device_test)
target_sources(device_test PRIVATE ${PROJECT_SOURCE_DIR}/src/device_impl.cpp)
freenect2_add_test_executable(context_test)
target_sources(context_test PRIVATE
  ${PROJECT_SOURCE_DIR}/src/context_impl.cpp
  ${PROJECT_SOURCE_DIR}/src/device_impl.cpp)
target_link_libraries(context_test PRIVATE freenect2_logging) # reset coordination
foreach(name device_test context_test)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES TIMEOUT 60)
endforeach()

# Data path: from USB transfers over the stream parsers to the listener
freenect2_add_test_executable(transfer_pool_test)
target_sources(transfer_pool_test PRIVATE ${PROJECT_SOURCE_DIR}/src/transfer_pool.cpp)
freenect2_add_test_executable(depth_parser_test)
target_sources(depth_parser_test PRIVATE ${PROJECT_SOURCE_DIR}/src/depth_packet_stream_parser.cpp)
target_link_libraries(depth_parser_test PRIVATE freenect2_support freenect2_logging) # allocators and processor base classes, log sink
freenect2_add_test_executable(frame_listener_test)
foreach(name transfer_pool_test depth_parser_test frame_listener_test)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES TIMEOUT 60)
endforeach()

if(LIBFREENECT2_WITH_OPENGL_SUPPORT)
  freenect2_add_test_executable(opengl_context_test) # needs a GPU
  add_test(NAME opengl_context_test COMMAND opengl_context_test)
  set_tests_properties(opengl_context_test PROPERTIES TIMEOUT 30)
endif()

freenect2_add_test_executable(async_processor_test)
target_link_libraries(async_processor_test PRIVATE freenect2_support) # allocators
add_test(NAME async_processor_test COMMAND async_processor_test)
set_tests_properties(async_processor_test PROPERTIES TIMEOUT 60)

freenect2_add_test_executable(registration_test)
add_test(NAME registration_test COMMAND registration_test)
set_tests_properties(registration_test PROPERTIES TIMEOUT 60)

if(LIBFREENECT2_WITH_AUDIO_SUPPORT)
  foreach(name audio_doa_test audio_ring_buffer_test audio_listener_test)
    freenect2_add_test_executable(${name})
    target_link_libraries(${name} PRIVATE freenect2_audio)
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES TIMEOUT 120)
  endforeach()
endif()

# Missing and replaced calibration tables, one process per depth backend
freenect2_add_test_executable(calibration_test)
set(calibration_backends cpu)
if(LIBFREENECT2_WITH_OPENGL_SUPPORT)
  list(APPEND calibration_backends gl)
endif()
if(LIBFREENECT2_WITH_OPENCL_SUPPORT)
  list(APPEND calibration_backends cl cl_kde)
endif()
if(LIBFREENECT2_WITH_CUDA_SUPPORT)
  list(APPEND calibration_backends cuda cuda_kde)
endif()
if(LIBFREENECT2_WITH_VULKAN_SUPPORT)
  list(APPEND calibration_backends vk)
endif()
foreach(backend IN LISTS calibration_backends)
  add_test(NAME calibration_${backend} COMMAND calibration_test ${backend})
  set_tests_properties(calibration_${backend} PROPERTIES TIMEOUT 90 SKIP_RETURN_CODE 77)
endforeach()

# Is every pixel computed with the x/z table entry made for it? Synthetic data
freenect2_add_test_executable(depth_orientation_test)
target_link_libraries(depth_orientation_test PRIVATE freenect2_logging) # ir_camera_tables.h logs
foreach(backend IN LISTS calibration_backends)
  add_test(NAME depth_orientation_${backend} COMMAND depth_orientation_test ${backend})
  set_tests_properties(depth_orientation_${backend} PROPERTIES TIMEOUT 120 SKIP_RETURN_CODE 77)
endforeach()

# Do the other depth backends compute what the CPU computes? Needs a recorded sample, skipped without one:
# set LIBFREENECT2_DEPTH_SAMPLE to its directory (see depth_equivalence_test.cpp for how to record one)
freenect2_add_test_executable(depth_equivalence_test)
foreach(backend IN LISTS calibration_backends)
  if(NOT backend STREQUAL "cpu" AND NOT backend MATCHES "kde") # KDE unwraps the phase differently on purpose
    add_test(NAME depth_equivalence_${backend} COMMAND depth_equivalence_test ${backend})
    set_tests_properties(depth_equivalence_${backend} PROPERTIES TIMEOUT 120 SKIP_RETURN_CODE 77)
  endif()
endforeach()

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
    binary_content
    cpu_decoding_without_calibration
    pipeline_ownership)
  add_test(NAME replay_${case} COMMAND replay_test ${case})
  set_tests_properties(replay_${case} PROPERTIES TIMEOUT 20)
endforeach()
