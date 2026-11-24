idf_component_register(
    SRCS "es8388_audio.c"
    INCLUDE_DIRS "include"
    REQUIRES espressif__esp_codec_dev esp_driver_i2s esp_driver_gpio esp_driver_i2c
)
