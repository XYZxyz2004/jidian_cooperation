# Native tests only. No board, serial port or cross toolchain is required.
# From 06_finnalsystem: cmake -S stm32_firmware/tests -B stm32_firmware/build/native
# cmake --build stm32_firmware/build/native --config Debug
# ctest --test-dir stm32_firmware/build/native -C Debug --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(path_transport_tests LANGUAGES CXX)
enable_testing()
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(mdk "${CMAKE_CURRENT_SOURCE_DIR}/../MDK-ARM")
set(drivers "${mdk}/Drivers")
if(MSVC)
    add_compile_options(/utf-8)
endif()

add_executable(test_path_request test_path_request.cpp "${drivers}/path_request.cpp")
target_include_directories(test_path_request PRIVATE "${drivers}")
add_test(NAME path_payload COMMAND test_path_request)

add_executable(test_usb_paths test_usb_paths.cpp "${drivers}/xusb.cpp"
    "${drivers}/path_request.cpp")
# Use production USB dispatch with mocks for motion, hardware and OS calls.
target_include_directories(test_usb_paths PRIVATE usb_stubs "${drivers}" "${mdk}/App")
add_test(NAME usb_commands_and_stream COMMAND test_usb_paths)

# Run the real XY control, interpolation and pulse loops with virtual timers.
add_executable(test_xy_motion test_xy_motion.cpp
    "${drivers}/xusb.cpp" "${drivers}/path_request.cpp"
    "${drivers}/XYplatform.cpp" "${drivers}/xLinearModule.cpp"
    "${drivers}/xstepper.cpp" "${drivers}/pid.cpp")
target_include_directories(test_xy_motion PRIVATE usb_stubs "${drivers}" "${mdk}/App")
add_test(NAME xy_motion_and_paths COMMAND test_xy_motion)
