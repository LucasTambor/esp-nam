if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(NOT CONFIG_SOC_CPU_HAS_PIE)
        message(FATAL_ERROR "nam_riscv requires a RISC-V SoC with PIE instructions (CONFIG_SOC_CPU_HAS_PIE)")
    endif()
endif()

idf_component_register(
    SRCS
        "nam_riscv_engine.cpp"
        "nam_riscv_rt.cpp"
        "nam_riscv_json.cpp"
        "nam_riscv_namb.cpp"
        "pie_a2_kernels.S"
    INCLUDE_DIRS
        "include"
    PRIV_INCLUDE_DIRS
        "."
    LDFRAGMENTS
        "linker.lf"
    REQUIRES
        esp_common
        soc
    PRIV_REQUIRES
        heap
        log
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
target_compile_definitions(${COMPONENT_LIB} PRIVATE NDEBUG)
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-O3 -ffast-math -fno-finite-math-only -funroll-loops -fbuiltin>
)
