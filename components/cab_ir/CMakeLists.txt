idf_component_register(
    SRCS
        "cab_ir.cpp"
    INCLUDE_DIRS
        "include"
    REQUIRES
        nam
        espressif__esp_audio_effects
        espressif__esp-dsp
        heap
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -funroll-loops
)
