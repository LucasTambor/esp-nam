set(srcs "")
if(CONFIG_ESP_NAM_CODEC)
    list(APPEND srcs "es8388_audio.c")
endif()

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "include"
    REQUIRES espressif__esp_codec_dev esp_driver_i2s esp_driver_gpio esp_driver_i2c
)
