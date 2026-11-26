set(NAM_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../third_party/NeuralAmpModelerCore")

idf_component_register(
    SRCS
        "${NAM_ROOT}/NAM/activations.cpp"
        "${NAM_ROOT}/NAM/container.cpp"
        "${NAM_ROOT}/NAM/conv1d.cpp"
        "${NAM_ROOT}/NAM/convnet.cpp"
        "${NAM_ROOT}/NAM/dsp.cpp"
        "${NAM_ROOT}/NAM/get_dsp.cpp"
        "${NAM_ROOT}/NAM/linear.cpp"
        "${NAM_ROOT}/NAM/lstm.cpp"
        "${NAM_ROOT}/NAM/nam_file.cpp"
        "${NAM_ROOT}/NAM/ring_buffer.cpp"
        "${NAM_ROOT}/NAM/sequential.cpp"
        "${NAM_ROOT}/NAM/util.cpp"
        "${NAM_ROOT}/NAM/wav.cpp"
        "${NAM_ROOT}/NAM/wavenet/a2_fast.cpp"
        "${NAM_ROOT}/NAM/wavenet/model.cpp"
        "${NAM_ROOT}/NAM/wavenet/slimmable.cpp"
    INCLUDE_DIRS
        "${NAM_ROOT}"
        "${NAM_ROOT}/NAM"
        "${NAM_ROOT}/Dependencies/nlohmann"
        "${NAM_ROOT}/Dependencies/eigen"
    WHOLE_ARCHIVE
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    NAM_SAMPLE_FLOAT
    NAM_ENABLE_A2_FAST
    NAM_USE_INLINE_GEMM
    NDEBUG
    EIGEN_NO_DEBUG
    EIGEN_DONT_PARALLELIZE
)
target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -ffast-math
    -fno-finite-math-only
    -funroll-loops
    -fbuiltin
)
