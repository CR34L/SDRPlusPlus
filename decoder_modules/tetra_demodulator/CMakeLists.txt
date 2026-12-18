cmake_minimum_required(VERSION 3.13)
project(tetra_demodulator)

# TETRA demodulator/decoder by cropinghigh (https://github.com/cropinghigh/sdrpp-tetra-demodulator),
# built in-tree in this fork. The ETSI TETRA speech codec (src/decoder/codec) is not part of the
# repository: build-mac.sh downloads it from etsi.org and patches it.

# The C decoder (osmo-tetra + ETSI ACELP codec) keeps its state in globals, so it is
# built as a separate shared library; every module instance loads a private copy of
# it at runtime (src/dsp/tetradec_lib.h). That lets several carriers be decoded in
# parallel without changing the decoder/codec sources.
file(GLOB TETRADEC_SRC LIST_DIRECTORIES false
    "src/decoder/src/*.c"
    "src/decoder/src/crypto/*.c"
    "src/decoder/src/lower_mac/*.c"
    "src/decoder/src/phy/*.c"
    "src/decoder/codec/c-code/cdec_tet.c"
    "src/decoder/codec/c-code/sub_cd.c"
    "src/decoder/codec/c-code/tetra_op.c"
    "src/decoder/codec/c-code/sdec_tet.c"
    "src/decoder/codec/c-code/sub_sc_d.c"
    "src/decoder/codec/c-code/sub_dsp.c"
    "src/decoder/codec/c-code/fbas_tet.c"
    "src/decoder/codec/c-code/fexp_tet.c"
    "src/decoder/codec/c-code/fmat_tet.c"
    )
add_library(tetradec SHARED ${TETRADEC_SRC})
target_compile_options(tetradec PRIVATE -O3)
target_include_directories(tetradec PRIVATE "src/decoder/src" "src/decoder/codec")
# next to the module in the build tree, where the module looks for it first
set_target_properties(tetradec PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
install(TARGETS tetradec DESTINATION lib/sdrpp)

# The module itself: C++ only, loads libtetradec at runtime
file(GLOB SRC LIST_DIRECTORIES false
    "src/*.cpp"
    "src/dsp/*.cpp"
    )

include(${SDRPP_MODULE_CMAKE})

# the module flags carry -std=c++17, which clang refuses for C files: apply them
# to C++ sources only
set_property(TARGET tetra_demodulator PROPERTY COMPILE_OPTIONS "")
target_compile_options(tetra_demodulator PRIVATE $<$<COMPILE_LANGUAGE:CXX>:${SDRPP_MODULE_COMPILER_FLAGS}>)

target_include_directories(tetra_demodulator PRIVATE BEFORE "src/" "src/decoder/src" "src/decoder/codec")

# the module needs libtetradec at runtime (dlopen), not at link time
add_dependencies(tetra_demodulator tetradec)
target_link_libraries(tetra_demodulator PRIVATE ${CMAKE_DL_LIBS})
