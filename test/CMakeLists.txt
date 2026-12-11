# Enable ctest
enable_testing()

# Build Tests
add_executable(${PROJECT_NAME}_tests
    src/test.cpp
    src/test/actuator.cpp
    src/test/classifications.cpp
    src/test/imu.cpp
    src/test/json_convert.cpp
    src/test/measurement.cpp
    src/test/message_decoder.cpp
    src/test/pose.cpp
    src/test/pose_twist.cpp
    src/test/position.cpp
    src/test/random_walk_sensor.cpp
    src/test/sensor.cpp
    src/test/stiffness.cpp
    src/test/test_instances.cpp
    src/test/wrench.cpp
)

# Include Directories
target_include_directories(${PROJECT_NAME}_tests PUBLIC
    ../include
    include
)

# Properties
set_target_properties(${PROJECT_NAME}_tests PROPERTIES
    CXX_STANDARD 20
)

# Ensure the tests link to the built library, not installed library (this works by setting BUILD_RPATH, and then
# stopping the linker from setting RUNPATH instead of RPATH (RPATH is checked before LD_LIBRARY_PATH, while
# RUNPATH is checked after))
target_link_options(${PROJECT_NAME}_tests PUBLIC
    -Wl,--disable-new-dtags
)

# Compile Options
target_compile_options(${PROJECT_NAME}_tests PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    $<$<BOOL:${DEBUG_ENABLE_ADDRESS_SANITIZER}>:-fsanitize=address>
    $<$<BOOL:${DEBUG_NO_OMIT_FRAME_POINTER}>:-fno-omit-frame-pointer>
)

# Link Libraries
target_link_libraries(${PROJECT_NAME}_tests PUBLIC
    ${LIBRARY_NAME}
    mathbox::mathbox
    Eigen3::Eigen
    gtest_main
    gtest
    pthread
)

# Link Options
target_link_options(${PROJECT_NAME}_tests PRIVATE
    $<$<BOOL:${DEBUG_ENABLE_ADDRESS_SANITIZER}>:-fsanitize=address>
)

# Add test
add_test(NAME ${PROJECT_NAME}_tests COMMAND ${PROJECT_NAME}_tests)
