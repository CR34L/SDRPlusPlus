cmake_minimum_required(VERSION 3.13)
project(digital_voice_decoder)

# DMR / dPMR / NXDN / P25 phase 1 decoder (clear traffic only). Voice via mbelib.

file(GLOB_RECURSE SRC "src/*.cpp" "src/*.c")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(digital_voice_decoder PRIVATE "src/")

# mbelib (AMBE+2 / IMBE vocoder): Homebrew on macOS, system package elsewhere
find_path(MBELIB_INCLUDE_DIR mbelib.h HINTS /opt/homebrew/include /usr/local/include)
find_library(MBELIB_LIBRARY NAMES mbe libmbe HINTS /opt/homebrew/lib /usr/local/lib)
if (NOT MBELIB_INCLUDE_DIR OR NOT MBELIB_LIBRARY)
    message(FATAL_ERROR "digital_voice_decoder needs mbelib (brew install mbelib / libmbe-dev)")
endif ()
target_include_directories(digital_voice_decoder PRIVATE ${MBELIB_INCLUDE_DIR})
target_link_libraries(digital_voice_decoder PRIVATE ${MBELIB_LIBRARY})
