# A2-Full block-floating-point engine and its ESP32-S3 kernels.
#
# The split layer is the first A2-Full layer that runs on core 1. Core 0 runs
# layers 0..8 with the I2S period. Core 1 runs layers 9..22 and the head.
idf_component_register(
    SRCS
        nam_a2_full_s3_native.cpp
        s3_quantize8_q24.S
        s3_native_fused_layer8.S
        s3_native_head16.S
        runtime_allocation_plan.c
        namb_s3_loader.cpp
    INCLUDE_DIRS
        .
        include
    REQUIRES
        heap
        esp_timer
        esp_rom
        freertos
        esp_system
        esp_hw_support
        log)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
target_compile_definitions(${COMPONENT_LIB} PUBLIC COYOPEDAL_PEDAL_S3_SPLIT_LAYER=9)
target_compile_options(
    ${COMPONENT_LIB}
    PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-O3>
            $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
            $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
            $<$<COMPILE_LANGUAGE:CXX>:-fno-math-errno>
            $<$<COMPILE_LANGUAGE:CXX>:-ffp-contract=off>
            $<$<COMPILE_LANGUAGE:CXX>:-Wall>
            $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
            $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>
            $<$<COMPILE_LANGUAGE:CXX>:-Wno-error=pedantic>
            $<$<COMPILE_LANGUAGE:CXX>:-Werror>
            $<$<COMPILE_LANGUAGE:C>:-O3>
            $<$<COMPILE_LANGUAGE:C>:-Wall>
            $<$<COMPILE_LANGUAGE:C>:-Wextra>
            $<$<COMPILE_LANGUAGE:C>:-Werror>)
