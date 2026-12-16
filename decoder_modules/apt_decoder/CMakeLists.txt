cmake_minimum_required(VERSION 3.13)
project(apt_decoder)

file(GLOB SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})
