#include "audio_module.h"

#include "freertos/FreeRTOS.h"

#define AUDIO_MODULE_TIMEOUT_MS 100

static i2c_master_dev_handle_t s_dev;

esp_err_t audio_module_init(i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AUDIO_MODULE_I2C_ADDR,
        .scl_speed_hz = 100000,
    };
    return i2c_master_bus_add_device(bus, &cfg, &s_dev);
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t payload[2] = {reg, value};
    return i2c_master_transmit(s_dev, payload, sizeof(payload),
                               pdMS_TO_TICKS(AUDIO_MODULE_TIMEOUT_MS));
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
    const esp_err_t err = i2c_master_transmit_receive(s_dev, &reg, 1, &value, 1,
                                                      pdMS_TO_TICKS(AUDIO_MODULE_TIMEOUT_MS));
    if (err != ESP_OK) {
        return err;
    }
    *inserted = (value & 0x01) != 0;
    return ESP_OK;
}
