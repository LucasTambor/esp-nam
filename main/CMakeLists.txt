idf_component_register(
    SRCS "main.cpp" "board_audio.c"
    INCLUDE_DIRS "."
    REQUIRES nam audio_module espressif__m5stack_core_s3 espressif__esp_codec_dev
)
