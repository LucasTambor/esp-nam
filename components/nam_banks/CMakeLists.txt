# TLSF's headers are private to ESP-IDF's heap component. The aligned-bank
# allocator that wraps tlsf_memalign_offs has to be its own component.
idf_component_get_property(nam_banks_heap_dir heap COMPONENT_DIR)
idf_component_register(
    SRCS
        "bank_allocator.c"
    PRIV_INCLUDE_DIRS
        "${nam_banks_heap_dir}/tlsf/include"
    PRIV_REQUIRES
        heap
        esp_system
        freertos
        nam_s3)

target_link_libraries(${COMPONENT_LIB} INTERFACE
    "-Wl,--wrap=tlsf_memalign_offs"
    "-Wl,-u,__wrap_tlsf_memalign_offs"
    "-Wl,-u,coyopedal_nam_internal_batch")
