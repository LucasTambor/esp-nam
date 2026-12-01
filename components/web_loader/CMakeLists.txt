idf_component_register(
    SRCS "web_loader.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp_http_server heap log
    EMBED_FILES "assets/index.html"
)
