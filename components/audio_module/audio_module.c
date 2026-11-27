#include "audio_module.h"

#include "esp_rom_sys.h"

#define AUDIO_MODULE_I2C_HZ      50000U
#define AUDIO_MODULE_TIMEOUT_MS  100
#define AUDIO_MODULE_MAX_RETRIES 4
#define AUDIO_MODULE_RETRY_US    1500
#define AUDIO_MODULE_SETTLE_US   3000

static i2c_master_dev_handle_t s_dev;

esp_err_t audio_module_init(i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_dev != NULL) {
        (void)i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AUDIO_MODULE_I2C_ADDR,
        .scl_speed_hz = AUDIO_MODULE_I2C_HZ,
    };
    return i2c_master_bus_add_device(bus, &cfg, &s_dev);
}

void audio_module_deinit(void)
{
    if (s_dev != NULL) {
        (void)i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t payload[2] = {reg, value};
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < AUDIO_MODULE_MAX_RETRIES; ++attempt) {
        err = i2c_master_transmit(s_dev, payload, sizeof(payload), AUDIO_MODULE_TIMEOUT_MS);
        if (err == ESP_OK) {
            /* STM32G030 STOP ISR masks I2C interrupts briefly while applying GPIO state. */
            esp_rom_delay_us(AUDIO_MODULE_SETTLE_US);
            return ESP_OK;
        }
        esp_rom_delay_us(AUDIO_MODULE_RETRY_US);
    }
    return err;
}

esp_err_t audio_module_set_mic_enabled(bool enabled)
{
    return write_reg(AUDIO_MODULE_REG_MIC, enabled ? 1 : 0);
}

esp_err_t audio_module_set_hp_omtp(bool omtp)
{
    return write_reg(AUDIO_MODULE_REG_HP_MODE, omtp ? 1 : 0);
}

esp_err_t audio_module_set_headset_mic_enabled(bool enabled)
{
    return write_reg(AUDIO_MODULE_REG_HP_MIC, enabled ? 1 : 0);
}

esp_err_t audio_module_headphone_inserted(bool *inserted)
{
    if (s_dev == NULL || inserted == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t reg = AUDIO_MODULE_REG_HP_INSERT;
    uint8_t value = 0;
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < AUDIO_MODULE_MAX_RETRIES; ++attempt) {
        err = i2c_master_transmit_receive(s_dev, &reg, 1, &value, 1, AUDIO_MODULE_TIMEOUT_MS);
        if (err == ESP_OK) {
            *inserted = (value & 0x01) != 0;
            return ESP_OK;
        }
        esp_rom_delay_us(AUDIO_MODULE_RETRY_US);
    }
    return err;
}
