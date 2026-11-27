idf_component_register(
    SRCS
        "nam_p4_a2.cpp"
        "p4_a2_kernels.S"
    INCLUDE_DIRS
        "include"
    REQUIRES
        nam
        espressif__esp-dsp
        heap
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    NAM_SAMPLE_FLOAT
    NAM_ENABLE_A2_FAST
    NDEBUG
)
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-O3 -ffast-math -fno-finite-math-only -funroll-loops -fbuiltin>
)
