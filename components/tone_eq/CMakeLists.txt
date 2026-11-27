set(srcs "")
if(CONFIG_ESP_NAM_TONE_EQ)
    list(APPEND srcs "tone_eq.c")
endif()

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "include"
    REQUIRES espressif__esp_audio_effects
)
