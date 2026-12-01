set(main_srcs
    "main.cpp"
    "audio_task.cpp"
    "dsp_settings.c"
    "model_store.cpp"
)

if(CONFIG_ESP_NAM_CODEC OR CONFIG_ESP_NAM_UI)
    list(APPEND main_srcs "board_audio.c")
endif()

if(CONFIG_ESP_NAM_CONSOLE)
    list(APPEND main_srcs "console.cpp")
endif()

if(CONFIG_ESP_NAM_CAB_IR)
    list(APPEND main_srcs "ir_store.cpp")
endif()

if(CONFIG_ESP_NAM_SDCARD)
    list(APPEND main_srcs "sdcard.c")
endif()

if(CONFIG_ESP_NAM_REMOTE_LOAD)
    list(APPEND main_srcs "remote_load.cpp")
endif()

if(CONFIG_ESP_NAM_USB_AUDIO)
    list(APPEND main_srcs "usb_audio.c")
endif()

if(CONFIG_ESP_NAM_UI)
    list(APPEND main_srcs
        "hmi/display_init.c"
        "hmi/ui_core.c"
        "hmi/ui.cpp"
    )
endif()

set(main_reqs
    nam_riscv
    nam_amp
    cab_ir
    tone_eq
    es8388_audio
    audio_module
    uac_audio
    console
    espressif__esp_codec_dev
    fatfs
    sdmmc
    vfs
    nvs_flash
    esp_timer
    esp_hw_support
    esp_hal_i2c
)

if(CONFIG_ESP_NAM_UI)
    list(APPEND main_reqs
        espressif__esp-gsp
    )
endif()

if(IDF_TARGET STREQUAL "esp32p4")
    list(APPEND main_reqs
        espressif__esp32_p4_function_ev_board_noglib
        espressif__esp_lcd_touch_gt911
        esp_lcd
        web_loader
        esp_wifi
        esp_netif
        esp_event
        lwip
    )
endif()

idf_component_register(
    SRCS ${main_srcs}
    INCLUDE_DIRS "."
    REQUIRES ${main_reqs}
)

if(CONFIG_ESP_NAM_UI)
    gsp_add_bundle(${COMPONENT_LIB}
        COMPONENTS_DIR "../scenes/components"
    )
endif()
