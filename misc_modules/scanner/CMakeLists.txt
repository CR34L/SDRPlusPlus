cmake_minimum_required(VERSION 3.13)
project(scanner)

file(GLOB SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(scanner PRIVATE "src/" "../../decoder_modules/radio/src" "../../misc_modules/recorder/src" "../../misc_modules/frequency_manager/src" "../../misc_modules/signal_analysis/src")
