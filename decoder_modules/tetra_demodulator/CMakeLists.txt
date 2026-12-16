cmake_minimum_required(VERSION 3.13)
project(tetra_demodulator)

# TETRA demodulator/decoder by cropinghigh (https://github.com/cropinghigh/sdrpp-tetra-demodulator),
# built in-tree in this fork. The ETSI TETRA speech codec (src/decoder/codec) is not part of the
# repository: build-mac.sh downloads it from etsi.org and patches it.

file(GLOB SRC LIST_DIRECTORIES false
    "src/*.cpp"
    "src/*.c"
    "src/dsp/*.cpp"
    "src/decoder/src/*.cpp"
    "src/decoder/src/*.c"
    "src/decoder/src/crypto/*.cpp"
    "src/decoder/src/crypto/*.c"
    "src/decoder/src/lower_mac/*.cpp"
    "src/decoder/src/lower_mac/*.c"
    "src/decoder/src/phy/*.cpp"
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

include(${SDRPP_MODULE_CMAKE})

# the module flags carry -std=c++17, which clang refuses for C files: apply them
# to C++ sources only
set_property(TARGET tetra_demodulator PROPERTY COMPILE_OPTIONS "")
target_compile_options(tetra_demodulator PRIVATE $<$<COMPILE_LANGUAGE:CXX>:${SDRPP_MODULE_COMPILER_FLAGS}>)

target_include_directories(tetra_demodulator PRIVATE BEFORE "src/" "src/decoder/src" "src/decoder/codec")
