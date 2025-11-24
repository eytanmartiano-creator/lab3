cmake_minimum_required(VERSION 3.18)
project(bsk_example_plugin_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(pybind11 CONFIG QUIET)
if(NOT pybind11_FOUND)
  message(STATUS "Falling back to FetchContent for pybind11")
  include(FetchContent)
  FetchContent_Declare(
    pybind11
    GIT_REPOSITORY https://github.com/pybind/pybind11.git
    GIT_TAG v2.12.0
  )
  FetchContent_MakeAvailable(pybind11)
endif()

pybind11_add_module(_example_cpp MODULE src/cpp/example_plugin.cpp)
target_compile_features(_example_cpp PRIVATE cxx_std_17)

install(
  TARGETS _example_cpp
  DESTINATION bsk_example_plugin_cpp
  COMPONENT extensions
)

install(
  DIRECTORY src/python/bsk_example_plugin_cpp
  DESTINATION .
  COMPONENT python
)
