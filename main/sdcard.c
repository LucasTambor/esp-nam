#include "sdcard.h"

#include "bsp/esp-bsp.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#ifdef CONFIG_ESP_NAM_CAB_IR
#include "ir_store.h"
#endif
#include "model_store.h"
#include "sdmmc_cmd.h"

#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

static const char *TAG = "sdcard";

static SemaphoreHandle_t s_lock = NULL;
static TaskHandle_t s_worker = NULL;
static bool s_mounted = false;
static sdcard_status_t s_cached = {0};

static void ensure_lock(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }
}

static void update_cached_locked(bool mounted, bool probing, const char *name, uint64_t total, uint64_t free_b,
                                 uint32_t files)
{
    s_cached.mounted = mounted;
    s_cached.probing = probing;
    if (name != NULL) {
        snprintf(s_cached.card_name, sizeof(s_cached.card_name), "%s", name);
    } else {
        s_cached.card_name[0] = '\0';
    }
    s_cached.total_bytes = total;
    s_cached.free_bytes = free_b;
    s_cached.file_count = files;
}

static esp_err_t mount_locked(void)
{
    if (s_mounted) {
        DIR *probe = opendir(BSP_SD_MOUNT_POINT);
        if (probe != NULL) {
            closedir(probe);
            return ESP_OK;
        }
        /* Card was removed after mount; release VFS and LDO_VO4 so re-insert works. */
        ESP_LOGW(TAG, "SD card removed; unmounting %s", BSP_SD_MOUNT_POINT);
        (void)bsp_sdcard_unmount();
        s_mounted = false;
    }

    const esp_err_t err = bsp_sdcard_mount();
    if (err != ESP_OK) {
        /* Release LDO_VO4 acquired inside bsp_sdcard_sdmmc_mount on failure. */
        (void)bsp_sdcard_unmount();
        update_cached_locked(false, false, NULL, 0, 0, 0);
        return err;
    }

    s_mounted = true;
    return ESP_OK;
}

static void refresh_status_locked(void)
{
    const esp_err_t err = mount_locked();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed: %s", esp_err_to_name(err));
        return;
    }

    uint64_t total = 0;
    uint64_t free_b = 0;
    (void)esp_vfs_fat_info(BSP_SD_MOUNT_POINT, &total, &free_b);

    uint32_t files = 0;
    DIR *dir = opendir(BSP_SD_MOUNT_POINT);
    if (dir != NULL) {
        struct dirent *entry = NULL;
        while ((entry = readdir(dir)) != NULL) {
            if (entry->d_name[0] == '.') {
                continue;
            }
            files++;
        }
        closedir(dir);
    }

    const sdmmc_card_t *card = bsp_sdcard_get_handle();
    const char *cname = (card != NULL) ? card->cid.name : "SD";
    update_cached_locked(true, false, cname, total, free_b, files);
    ESP_LOGI(TAG, "SD mounted at %s (%s, %.1f MB total, %lu files)", BSP_SD_MOUNT_POINT, cname,
             (double)total / (1024.0 * 1024.0), (unsigned long)files);
}

static void sdcard_worker_task(void *arg)
{
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_cached.probing = true;
        refresh_status_locked();
        const bool mounted = s_cached.mounted;
        s_cached.probing = true;
        xSemaphoreGive(s_lock);

        if (mounted) {
            (void)model_store_scan_files(NULL, 0);
#ifdef CONFIG_ESP_NAM_CAB_IR
            (void)ir_store_scan_files(NULL, 0);
#endif
        } else {
            model_store_mark_sd_absent();
#ifdef CONFIG_ESP_NAM_CAB_IR
            ir_store_mark_sd_absent();
#endif
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_cached.probing = false;
        xSemaphoreGive(s_lock);
    }
}

void sdcard_init(void)
{
    ensure_lock();
    if (s_worker == NULL) {
        const uint32_t stack_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        if (xTaskCreatePinnedToCoreWithCaps(sdcard_worker_task, "sd_worker", 6144, NULL, 3, &s_worker, 0,
                                            stack_caps) != pdPASS) {
            xTaskCreatePinnedToCore(sdcard_worker_task, "sd_worker", 4096, NULL, 3, &s_worker, 0);
        }
    }
    sdcard_request_refresh();
}

esp_err_t sdcard_mount(void)
{
    ensure_lock();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const esp_err_t err = mount_locked();
    if (err == ESP_OK && !s_cached.mounted) {
        refresh_status_locked();
    }
    xSemaphoreGive(s_lock);
    return err;
}

bool sdcard_is_mounted(void)
{
    return s_cached.mounted;
}

void sdcard_get_cached_status(sdcard_status_t *out)
{
    if (out == NULL) {
        return;
    }
    ensure_lock();
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) == pdTRUE) {
        *out = s_cached;
        xSemaphoreGive(s_lock);
    } else {
        *out = s_cached;
    }
}

void sdcard_request_refresh(void)
{
    ensure_lock();
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) == pdTRUE) {
        s_cached.probing = true;
        xSemaphoreGive(s_lock);
    } else {
        s_cached.probing = true;
    }
    if (s_worker != NULL) {
        xTaskNotifyGive(s_worker);
    }
}

int sdcard_console_report(void)
{
    ensure_lock();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    refresh_status_locked();
    const sdcard_status_t snap = s_cached;
    if (!snap.mounted) {
        xSemaphoreGive(s_lock);
        printf("sd mounted 0\n");
        return 1;
    }

    printf("sd mounted 1\n");
    printf("mount_point %s\n", BSP_SD_MOUNT_POINT);
    printf("card_name %s\n", snap.card_name);
    printf("total_mb %.1f\n", (double)snap.total_bytes / (1024.0 * 1024.0));
    printf("free_mb %.1f\n", (double)snap.free_bytes / (1024.0 * 1024.0));
    printf("files %lu\n", (unsigned long)snap.file_count);

    DIR *dir = opendir(BSP_SD_MOUNT_POINT);
    if (dir != NULL) {
        struct dirent *entry = NULL;
        while ((entry = readdir(dir)) != NULL) {
            if (entry->d_name[0] == '.') {
                continue;
            }
            char full[300];
            snprintf(full, sizeof(full), "%s/%s", BSP_SD_MOUNT_POINT, entry->d_name);
            struct stat st = {0};
            if (stat(full, &st) == 0 && S_ISDIR(st.st_mode)) {
                printf("  [DIR]  %s\n", entry->d_name);
            } else {
                printf("  %8lu  %s\n", (unsigned long)st.st_size, entry->d_name);
            }
        }
        closedir(dir);
    }
    xSemaphoreGive(s_lock);
    return 0;
}
