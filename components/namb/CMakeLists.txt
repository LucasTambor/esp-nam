set(NAMB_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../third_party/nam-binary-loader")
set(NAM_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../third_party/NeuralAmpModelerCore")

idf_component_register(
    SRCS
        "${NAMB_ROOT}/namb/get_dsp_namb.cpp"
        "namb_init.cpp"
        "namb_wavenet_a2.cpp"
        "a2_lite_p4.cpp"
    INCLUDE_DIRS
        "include"
        "${NAMB_ROOT}"
        "${NAM_ROOT}"
        "${NAM_ROOT}/Dependencies/nlohmann"
    REQUIRES nam espressif__esp-dsp heap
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
