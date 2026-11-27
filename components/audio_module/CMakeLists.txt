set(srcs "")
if(CONFIG_ESP_NAM_M144_CTRL)
    list(APPEND srcs "audio_module.c")
endif()

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c
)
