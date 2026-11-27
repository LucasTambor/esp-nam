#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* M144 module MCU. 7-bit address. Register map is the M144 I2C protocol. */
#define AUDIO_MODULE_I2C_ADDR 0x33
#define AUDIO_MODULE_REG_MIC 0x00
#define AUDIO_MODULE_REG_HP_MODE 0x10
#define AUDIO_MODULE_REG_HP_MIC 0x11
#define AUDIO_MODULE_REG_HP_INSERT 0x20

esp_err_t audio_module_init(i2c_master_bus_handle_t bus);
void audio_module_deinit(void);
esp_err_t audio_module_set_mic_enabled(bool enabled);
/* Register 0x10. true = national, ground on the ring. false = CTIA, mic on the ring.
 * A stereo TRS plug uses national. M5Module-Audio writes AUDIO_HPMODE_NATIONAL (1). */
esp_err_t audio_module_set_hp_omtp(bool omtp);
/* Register 0x11. Headset microphone on the TRRS jack. */
esp_err_t audio_module_set_headset_mic_enabled(bool enabled);
esp_err_t audio_module_headphone_inserted(bool *inserted);

#ifdef __cplusplus
}
#endif
