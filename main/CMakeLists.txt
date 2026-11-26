idf_component_register(
    SRCS "main.cpp" "board_audio.c" "audio_task.cpp" "console.cpp" "model_store.cpp"
    INCLUDE_DIRS "."
    REQUIRES nam nam_amp namb es8388_audio audio_module console espressif__esp32_p4_function_ev_board_noglib espressif__esp_codec_dev esp_lcd nvs_flash esp_timer esp_hw_support
)
