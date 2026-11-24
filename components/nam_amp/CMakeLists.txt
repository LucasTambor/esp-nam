idf_component_register(
    SRCS "nam_amp.cpp"
    INCLUDE_DIRS "include"
    REQUIRES nam esp_hw_support espressif__esp-dsp
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE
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
