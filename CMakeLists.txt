cmake_minimum_required(VERSION 3.20)
project(Atlas VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_library(Atlas
    src/math/Vector2D.cpp
    src/math/Matrix2D.cpp
    src/math/Pose2D.cpp
    src/sensors/SensorMount2D.cpp
)

target_include_directories(Atlas
    PUBLIC  "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

target_compile_features(Atlas PUBLIC cxx_std_20)

target_compile_options(Atlas PUBLIC
    "$<$<CXX_COMPILER_ID:MSVC>:/W4;/permissive->"
    "$<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>"
)

# --- Main Application ---
add_executable(AtlasApp
    apps/main.cpp
)

target_link_libraries(AtlasApp PRIVATE Atlas)

# --- Unit Tests ---
include(CTest)

if(BUILD_TESTING)
    add_executable(test_vector2d
        tests/test_vector2d.cpp
    )

    add_executable(test_matrix2d
        tests/test_matrix2d.cpp
    )

    add_executable(test_pose2d
        tests/test_pose2d.cpp
    )

    add_executable(test_sensormount2d
        tests/test_sensormount2d.cpp
    )

    target_link_libraries(test_vector2d PRIVATE Atlas)
    target_link_libraries(test_matrix2d PRIVATE Atlas)
    target_link_libraries(test_pose2d PRIVATE Atlas)
    target_link_libraries(test_sensormount2d PRIVATE Atlas)

    add_test(NAME Vector2DTests COMMAND test_vector2d)
    add_test(NAME Matrix2DTests COMMAND test_matrix2d)
    add_test(NAME Pose2DTests COMMAND test_pose2d)
    add_test(NAME SensorMount2DTests COMMAND test_sensormount2d)
endif()
