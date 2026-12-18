cmake_minimum_required(VERSION 3.13)
project(ism_decoder)

file(GLOB_RECURSE SRC "src/*.cpp" "src/*.c")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(ism_decoder PRIVATE "src/")
