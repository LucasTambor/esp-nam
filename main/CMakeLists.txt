set(NAM_EXAMPLE_WAV "${CMAKE_CURRENT_LIST_DIR}/../third_party/NeuralAmpModelerCore/example_audio/input.wav")

idf_component_register(
    SRCS "main.cpp" "board_audio.c" "nam_blob.cpp" "wav_pcm.cpp"
    INCLUDE_DIRS "."
    REQUIRES nam nam_amp audio_module espressif__m5stack_core_s3 espressif__esp_codec_dev
    EMBED_FILES
        "blobs/wavenet_a1_standard.enb"
        "blobs/A2.enb"
        "${NAM_EXAMPLE_WAV}"
)
