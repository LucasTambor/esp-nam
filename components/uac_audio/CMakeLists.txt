set(uac_usb_targets esp32p4 esp32s3 esp32s2 esp32h4)

if(NOT IDF_TARGET IN_LIST uac_usb_targets)
    idf_component_register(INCLUDE_DIRS "include")
    return()
endif()

set(srcs "")
if(CONFIG_ESP_NAM_USB_AUDIO)
    list(APPEND srcs "uac_audio.c")
endif()

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "include"
    REQUIRES espressif__usb espressif__usb_host_uac
)
