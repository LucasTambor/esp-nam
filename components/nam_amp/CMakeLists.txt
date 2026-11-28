idf_component_register(
    SRCS
        "nam_amp.cpp"
        "nam_amp_rt.cpp"
    INCLUDE_DIRS
        "include"
    LDFRAGMENTS
        "linker.lf"
    REQUIRES
        nam_riscv
        esp_hw_support
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE NDEBUG)
target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -ffast-math
    -fno-finite-math-only
    -funroll-loops
    -fbuiltin
)
