idf_component_register(
    SRCS "main.cpp" "board_audio.c" "audio_task.cpp" "console.cpp" "model_store.cpp"
    INCLUDE_DIRS "."
    REQUIRES nam nam_amp nam_s3 nam_banks namb es8388_audio audio_module console espressif__m5stack_core_s3 espressif__esp_codec_dev nvs_flash
)
