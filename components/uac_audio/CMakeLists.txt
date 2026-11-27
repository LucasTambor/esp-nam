idf_component_register(
    SRCS "uac_audio.c"
    INCLUDE_DIRS "include"
    REQUIRES espressif__usb espressif__usb_host_uac
)
