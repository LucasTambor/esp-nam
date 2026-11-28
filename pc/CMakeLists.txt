cmake_minimum_required(VERSION 3.20)
project(esp_nam_pc LANGUAGES C)

if(NOT ESP_GSP_COMPONENT_DIR)
    if(DEFINED ENV{ESP_GSP_COMPONENT_DIR})
        set(ESP_GSP_COMPONENT_DIR "$ENV{ESP_GSP_COMPONENT_DIR}")
    else()
        set(ESP_GSP_COMPONENT_DIR
            "${CMAKE_CURRENT_LIST_DIR}/../managed_components/espressif__esp-gsp")
    endif()
endif()

add_subdirectory("${ESP_GSP_COMPONENT_DIR}/tools/sim_bridge" sim_bridge)

gsp_add_backend(esp_nam_sim
    SOURCES
        ../main/hmi/ui_core.c
        platform_pc.c
    INCLUDE_DIRECTORIES
        ../main
    COMPONENTS_DIR
        ../scenes/components
    SCENES
        ../scenes/main.json
)

if(UNIX AND NOT APPLE)
    target_link_libraries(esp_nam_sim PRIVATE m)
    target_link_libraries(esp_nam_sim_module PRIVATE m)
endif()
