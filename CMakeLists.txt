cmake_minimum_required(VERSION 3.12.0)
project(Atlas VERSION 0.1.0 LANGUAGES C CXX)

##Enforce C++20 standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_library(Atlas Atlas.cpp)

target_compile_features(Atlas PUBLIC cxx_std_20)

include(CTest)
enable_testing()

set(CPACK_PROJECT_NAME ${PROJECT_NAME})
set(CPACK_PROJECT_VERSION ${PROJECT_VERSION})
include(CPack)
