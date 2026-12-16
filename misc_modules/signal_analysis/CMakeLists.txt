cmake_minimum_required(VERSION 3.13)
project(signal_analysis)

file(GLOB SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(signal_analysis PRIVATE "src/" "../../decoder_modules/radio/src")
