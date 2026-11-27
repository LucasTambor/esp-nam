set(srcs "")
if(CONFIG_ESP_NAM_CAB_IR)
    list(APPEND srcs "cab_ir.cpp")
endif()

idf_component_register(
    SRCS
        ${srcs}
    INCLUDE_DIRS
        "include"
    REQUIRES
        esp_common
    PRIV_REQUIRES
        espressif__esp_audio_effects
        espressif__esp-dsp
        heap
)

if(srcs)
    target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
    target_compile_options(${COMPONENT_LIB} PRIVATE
        -O3
        -funroll-loops
    )
endif()
