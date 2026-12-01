#include "web_loader.h"

#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "web_loader";

extern const unsigned char s_index_html_start[] asm("_binary_index_html_start");
extern const unsigned char s_index_html_end[] asm("_binary_index_html_end");

struct web_loader {
    httpd_handle_t server;
    web_loader_cfg_t cfg;
};

static void *alloc_psram_or_default(size_t bytes)
{
#if CONFIG_SPIRAM
    void *p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p != NULL) {
        return p;
    }
#endif
    return heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    return -1;
}

static void url_decode_inplace(char *s)
{
    if (s == NULL) {
        return;
    }
    char *dst = s;
    for (const char *src = s; *src != '\0'; ++src) {
        if (*src == '%' && src[1] != '\0' && src[2] != '\0') {
            const int hi = hex_nibble(src[1]);
            const int lo = hex_nibble(src[2]);
            if (hi >= 0 && lo >= 0) {
                *dst++ = (char)((hi << 4) | lo);
                src += 2;
                continue;
            }
        }
        *dst++ = *src;
    }
    *dst = '\0';
}

static void json_escape_copy(const char *src, char *dst, size_t cap)
{
    if (cap == 0) {
        return;
    }
    size_t pos = 0;
    if (src != NULL) {
        for (const unsigned char *p = (const unsigned char *)src; *p != '\0' && pos + 2 < cap; ++p) {
            if (*p == '"' || *p == '\\') {
                if (pos + 3 >= cap) {
                    break;
                }
                dst[pos++] = '\\';
                dst[pos++] = (char)*p;
            } else if (*p >= 32U) {
                dst[pos++] = (char)*p;
            }
        }
    }
    dst[pos] = '\0';
}

static esp_err_t send_json_result(httpd_req_t *req, const char *status_code, bool ok, const char *msg)
{
    char esc[192];
    char body[256];
    json_escape_copy(msg != NULL ? msg : "", esc, sizeof(esc));
    snprintf(body, sizeof(body), "{\"ok\":%s,\"%s\":\"%s\"}", ok ? "true" : "false", ok ? "message" : "error", esc);
    httpd_resp_set_status(req, status_code);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

static bool extract_query_param(httpd_req_t *req, const char *key, char *out, size_t out_cap)
{
    if (out == NULL || out_cap == 0) {
        return false;
    }
    out[0] = '\0';
    const size_t qlen = httpd_req_get_url_query_len(req);
    if (qlen == 0 || qlen >= 512) {
        return false;
    }
    char qbuf[512];
    if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) != ESP_OK) {
        return false;
    }
    if (httpd_query_key_value(qbuf, key, out, out_cap) != ESP_OK) {
        return false;
    }
    url_decode_inplace(out);
    return out[0] != '\0';
}

static esp_err_t handle_index_get(httpd_req_t *req)
{
    const size_t len = (size_t)(s_index_html_end - s_index_html_start);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)s_index_html_start, (ssize_t)len);
}

static esp_err_t handle_status_get(httpd_req_t *req)
{
    web_loader_t *wl = (web_loader_t *)req->user_ctx;
    if (wl == NULL || wl->cfg.get_status_json == NULL) {
        return send_json_result(req, "500 Internal Server Error", false, "Status callback missing");
    }
    char *buf = (char *)alloc_psram_or_default(2048);
    if (buf == NULL) {
        return send_json_result(req, "500 Internal Server Error", false, "Out of memory");
    }
    buf[0] = '\0';
    const esp_err_t rc = wl->cfg.get_status_json(wl->cfg.user_ctx, buf, 2048);
    if (rc != ESP_OK) {
        heap_caps_free(buf);
        return send_json_result(req, "500 Internal Server Error", false, "Failed to query status");
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t send_rc = httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
    heap_caps_free(buf);
    return send_rc;
}

static esp_err_t handle_files_get(httpd_req_t *req)
{
    web_loader_t *wl = (web_loader_t *)req->user_ctx;
    if (wl == NULL || wl->cfg.get_files_json == NULL) {
        return send_json_result(req, "500 Internal Server Error", false, "Catalog callback missing");
    }
    const size_t cap = 24576;
    char *buf = (char *)alloc_psram_or_default(cap);
    if (buf == NULL) {
        return send_json_result(req, "500 Internal Server Error", false, "Out of memory");
    }
    buf[0] = '\0';
    const esp_err_t rc = wl->cfg.get_files_json(wl->cfg.user_ctx, buf, cap);
    if (rc != ESP_OK) {
        heap_caps_free(buf);
        return send_json_result(req, "503 Service Unavailable", false, "SD card unavailable");
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t send_rc = httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
    heap_caps_free(buf);
    return send_rc;
}

static esp_err_t handle_upload_post(httpd_req_t *req)
{
    web_loader_t *wl = (web_loader_t *)req->user_ctx;
    if (wl == NULL || wl->cfg.commit_upload == NULL) {
        return send_json_result(req, "500 Internal Server Error", false, "Upload handler missing");
    }

    char filename[160];
    if (!extract_query_param(req, "name", filename, sizeof(filename))) {
        return send_json_result(req, "400 Bad Request", false, "Missing ?name= query parameter");
    }

    char act_str[16] = "";
    bool activate = true;
    if (extract_query_param(req, "activate", act_str, sizeof(act_str))) {
        activate = (strcmp(act_str, "1") == 0 || strcasecmp(act_str, "true") == 0);
    }

    const size_t content_len = req->content_len;
    if (content_len == 0) {
        return send_json_result(req, "400 Bad Request", false, "Empty file body");
    }
    if (content_len > wl->cfg.max_upload_bytes) {
        return send_json_result(req, "413 Content Too Large", false, "File exceeds maximum upload size");
    }

    uint8_t *stage = (uint8_t *)alloc_psram_or_default(content_len + 1U);
    if (stage == NULL) {
        return send_json_result(req, "507 Insufficient Storage", false, "Insufficient PSRAM for upload buffer");
    }

    size_t received = 0;
    size_t next_report = 0;
    if (wl->cfg.on_upload_progress != NULL) {
        wl->cfg.on_upload_progress(wl->cfg.user_ctx, filename, 0, content_len);
    }

    while (received < content_len) {
        const size_t chunk = (content_len - received > 16384U) ? 16384U : (content_len - received);
        const int r = httpd_req_recv(req, (char *)(stage + received), chunk);
        if (r <= 0) {
            heap_caps_free(stage);
            if (r == HTTPD_SOCK_ERR_TIMEOUT) {
                httpd_resp_send_408(req);
            }
            return ESP_FAIL;
        }
        received += (size_t)r;
        if (wl->cfg.on_upload_progress != NULL && (received >= next_report || received == content_len)) {
            wl->cfg.on_upload_progress(wl->cfg.user_ctx, filename, received, content_len);
            next_report = received + 32768U;
        }
    }
    stage[content_len] = '\0';

    char summary[160] = "";
    char err_msg[160] = "";
    const esp_err_t rc = wl->cfg.commit_upload(wl->cfg.user_ctx, filename, stage, content_len, activate, summary,
                                               sizeof(summary), err_msg, sizeof(err_msg));
    heap_caps_free(stage);

    if (rc != ESP_OK) {
        const char *status = (rc == ESP_ERR_INVALID_ARG || rc == ESP_ERR_NOT_SUPPORTED) ? "400 Bad Request"
                                                                                         : "500 Internal Server Error";
        return send_json_result(req, status, false, err_msg[0] != '\0' ? err_msg : "Upload validation or write failed");
    }

    return send_json_result(req, "200 OK", true, summary[0] != '\0' ? summary : "Saved to /sdcard");
}

static esp_err_t handle_select_post(httpd_req_t *req)
{
    web_loader_t *wl = (web_loader_t *)req->user_ctx;
    if (wl == NULL || wl->cfg.select_active == NULL) {
        return send_json_result(req, "500 Internal Server Error", false, "Select handler missing");
    }

    char kind[24];
    char filename[160];
    if (!extract_query_param(req, "kind", kind, sizeof(kind)) ||
        !extract_query_param(req, "name", filename, sizeof(filename))) {
        return send_json_result(req, "400 Bad Request", false, "Missing kind or name parameter");
    }

    char err_msg[128] = "";
    const esp_err_t rc = wl->cfg.select_active(wl->cfg.user_ctx, kind, filename, err_msg, sizeof(err_msg));
    if (rc != ESP_OK) {
        return send_json_result(req, "400 Bad Request", false, err_msg[0] != '\0' ? err_msg : "Selection failed");
    }
    return send_json_result(req, "200 OK", true, "Queued for resume");
}

static esp_err_t handle_file_delete(httpd_req_t *req)
{
    web_loader_t *wl = (web_loader_t *)req->user_ctx;
    if (wl == NULL || wl->cfg.delete_file == NULL) {
        return send_json_result(req, "500 Internal Server Error", false, "Delete handler missing");
    }

    char filename[160];
    if (!extract_query_param(req, "name", filename, sizeof(filename))) {
        return send_json_result(req, "400 Bad Request", false, "Missing name parameter");
    }

    char err_msg[128] = "";
    const esp_err_t rc = wl->cfg.delete_file(wl->cfg.user_ctx, filename, err_msg, sizeof(err_msg));
    if (rc != ESP_OK) {
        return send_json_result(req, "400 Bad Request", false, err_msg[0] != '\0' ? err_msg : "Delete failed");
    }
    return send_json_result(req, "200 OK", true, "Deleted");
}

static esp_err_t handle_exit_post(httpd_req_t *req)
{
    web_loader_t *wl = (web_loader_t *)req->user_ctx;
    const esp_err_t rc = send_json_result(req, "200 OK", true, "Exiting Remote Load State");
    if (wl != NULL && wl->cfg.request_exit != NULL) {
        wl->cfg.request_exit(wl->cfg.user_ctx);
    }
    return rc;
}

esp_err_t web_loader_start(const web_loader_cfg_t *cfg, web_loader_t **out_loader)
{
    if (cfg == NULL || out_loader == NULL || cfg->max_upload_bytes == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_loader = NULL;

    web_loader_t *wl = (web_loader_t *)alloc_psram_or_default(sizeof(web_loader_t));
    if (wl == NULL) {
        return ESP_ERR_NO_MEM;
    }
    memset(wl, 0, sizeof(*wl));
    wl->cfg = *cfg;

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.server_port = (cfg->server_port != 0) ? cfg->server_port : 80;
    hcfg.stack_size = 16384;
    hcfg.task_priority = 4;
    hcfg.core_id = 0;
#if CONFIG_SPIRAM
    hcfg.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
#endif
    hcfg.max_uri_handlers = 8;
    hcfg.max_open_sockets = 5;
    hcfg.lru_purge_enable = true;
    hcfg.recv_wait_timeout = 15;
    hcfg.send_wait_timeout = 15;

    esp_err_t err = httpd_start(&wl->server, &hcfg);
#if CONFIG_SPIRAM
    if (err != ESP_OK) {
        hcfg.task_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
        err = httpd_start(&wl->server, &hcfg);
    }
#endif
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        heap_caps_free(wl);
        return err;
    }

    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = handle_index_get, .user_ctx = wl},
        {.uri = "/api/status", .method = HTTP_GET, .handler = handle_status_get, .user_ctx = wl},
        {.uri = "/api/files", .method = HTTP_GET, .handler = handle_files_get, .user_ctx = wl},
        {.uri = "/api/upload", .method = HTTP_POST, .handler = handle_upload_post, .user_ctx = wl},
        {.uri = "/api/select", .method = HTTP_POST, .handler = handle_select_post, .user_ctx = wl},
        {.uri = "/api/file", .method = HTTP_DELETE, .handler = handle_file_delete, .user_ctx = wl},
        {.uri = "/api/exit", .method = HTTP_POST, .handler = handle_exit_post, .user_ctx = wl},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); ++i) {
        (void)httpd_register_uri_handler(wl->server, &uris[i]);
    }

    *out_loader = wl;
    ESP_LOGI(TAG, "HTTP loader started on port %u (max upload %u KB)", (unsigned)hcfg.server_port,
             (unsigned)(cfg->max_upload_bytes / 1024U));
    return ESP_OK;
}

void web_loader_stop(web_loader_t *loader)
{
    if (loader == NULL) {
        return;
    }
    if (loader->server != NULL) {
        (void)httpd_stop(loader->server);
        loader->server = NULL;
    }
    heap_caps_free(loader);
}
