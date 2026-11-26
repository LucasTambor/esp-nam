#include "audio_task.h"
#include "board_audio.h"
#include "model_store.h"

#include "esp_console.h"
#include "esp_err.h"
#include "esp_log.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

static const char *TAG = "console";

static int cmd_gain(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        printf("gain %.1f dB\n", stats.input_gain_db);
        return 0;
    }
    if (argc != 2) {
        printf("gain <dB>\n");
        return 1;
    }
    char *end = nullptr;
    const float db = strtof(argv[1], &end);
    if (end == argv[1] || db < -20.0f || db > 20.0f) {
        printf("gain is -20 to 20 dB\n");
        return 1;
    }
    audio_task_set_input_gain_db(db);
    printf("gain %.1f dB\n", db);
    return 0;
}

static int cmd_bypass(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        printf("bypass %d\n", stats.bypass);
        return 0;
    }
    if (argc != 2 || (argv[1][0] != '0' && argv[1][0] != '1') || argv[1][1] != '\0') {
        printf("bypass <0|1>\n");
        return 1;
    }
    const int bypass = argv[1][0] == '1';
    audio_task_set_bypass(bypass);
    printf("bypass %d\n", bypass);
    return 0;
}

static int cmd_gate(int argc, char **argv)
{
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    if (argc == 1) {
        if (stats.gate_enabled == 0) {
            printf("gate off\n");
        } else {
            printf("gate %.1f dB release %.0f ms open %d\n", stats.gate_threshold_db, stats.gate_release_ms,
                   stats.gate_open);
        }
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "off") == 0) {
        audio_task_set_gate(0, stats.gate_threshold_db, stats.gate_release_ms);
        printf("gate off\n");
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "on") == 0) {
        audio_task_set_gate(1, stats.gate_threshold_db, stats.gate_release_ms);
        printf("gate %.1f dB release %.0f ms\n", stats.gate_threshold_db, stats.gate_release_ms);
        return 0;
    }
    if (argc != 2 && argc != 3) {
        printf("gate <dB> [release_ms] | on | off\n");
        return 1;
    }
    char *end = nullptr;
    const float db = strtof(argv[1], &end);
    if (end == argv[1] || db < -80.0f || db > -20.0f) {
        printf("gate threshold is -80 to -20 dB\n");
        return 1;
    }
    float release = stats.gate_release_ms;
    if (argc == 3) {
        end = nullptr;
        release = strtof(argv[2], &end);
        if (end == argv[2] || release < 20.0f || release > 500.0f) {
            printf("gate release is 20 to 500 ms\n");
            return 1;
        }
    }
    audio_task_set_gate(1, db, release);
    printf("gate %.1f dB release %.0f ms\n", db, release);
    return 0;
}

static int cmd_stats(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    const uint32_t cpu_hz = 240000000;
    const double process_ms =
        stats.cycles_mean == 0 ? 0.0 : (static_cast<double>(stats.cycles_mean) * 1000.0) / cpu_hz;
    const double block_ms = (1000.0 * BOARD_AUDIO_BLOCK_FRAMES) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    /* Two-stage NAM adds one 64-frame hop on top of the I2S DMA depth. */
    const double i2s_latency_ms = BOARD_AUDIO_DMA_DESC * block_ms;
    constexpr double kCodecGroupDelayMs = 0.60;
    const double pipeline_ms = stats.output_nam != 0 ? block_ms : 0.0;
    const double total_latency_ms = i2s_latency_ms + kCodecGroupDelayMs + pipeline_ms;
    const double stage_a_ms =
        stats.stage_a_cycles == 0 ? 0.0 : (static_cast<double>(stats.stage_a_cycles) * 1000.0) / cpu_hz;
    const double stage_b_ms =
        stats.stage_b_cycles == 0 ? 0.0 : (static_cast<double>(stats.stage_b_cycles) * 1000.0) / cpu_hz;
    printf("blocks %lu\n", static_cast<unsigned long>(stats.blocks));
    printf("nam_blocks %lu\n", static_cast<unsigned long>(stats.nam_blocks));
    printf("nam_played %lu\n", static_cast<unsigned long>(stats.nam_played));
    printf("missed %lu\n", static_cast<unsigned long>(stats.missed));
    printf("io_errors %lu\n", static_cast<unsigned long>(stats.io_errors));
    printf("cycles_max %lu\n", static_cast<unsigned long>(stats.cycles_max));
    printf("cycles_mean %lu\n", static_cast<unsigned long>(stats.cycles_mean));
    printf("stage_a_cycles %lu\n", static_cast<unsigned long>(stats.stage_a_cycles));
    printf("stage_b_cycles %lu\n", static_cast<unsigned long>(stats.stage_b_cycles));
    printf("stage_a_ms %.3f\n", stage_a_ms);
    printf("stage_b_ms %.3f\n", stage_b_ms);
    printf("overflows %lu\n", static_cast<unsigned long>(stats.overflows));
    printf("budget_cycles %lu\n", static_cast<unsigned long>(stats.budget_cycles));
    printf("process_ms %.2f\n", process_ms);
    printf("i2s_latency_ms %.2f\n", i2s_latency_ms);
    printf("total_latency_ms %.2f\n", total_latency_ms);
    printf("cpu0_busy_pct %d\n", stats.cpu0_busy_pct);
    printf("cpu1_busy_pct %d\n", stats.cpu1_busy_pct);
    printf("gain_db %.1f\n", stats.input_gain_db);
    printf("gate_enabled %d\n", stats.gate_enabled);
    printf("gate_db %.1f\n", stats.gate_threshold_db);
    printf("gate_release_ms %.0f\n", stats.gate_release_ms);
    printf("gate_open %d\n", stats.gate_open);
    printf("output_db %.2f\n", stats.output_gain_db);
    printf("bypass %d\n", stats.bypass);
    printf("output_nam %d\n", stats.output_nam);
    printf("model %s\n", model_store_name());
    return 0;
}

static int cmd_models(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return model_store_list();
}

static int cmd_model(int argc, char **argv)
{
    if (argc == 1) {
        printf("model %s\n", model_store_name());
        return 0;
    }
    /* The console splits on spaces. A card name may contain spaces, so the
     * remaining arguments are one filename. */
    char name[64];
    size_t used = 0;
    name[0] = '\0';
    for (int i = 1; i < argc; i++) {
        const size_t part = strlen(argv[i]);
        const size_t gap = i > 1 ? 1 : 0;
        if (used + gap + part >= sizeof(name)) {
            printf("model name too long\n");
            return 1;
        }
        if (gap != 0) {
            name[used++] = ' ';
        }
        memcpy(name + used, argv[i], part);
        used += part;
        name[used] = '\0';
    }
    return model_store_load(name);
}

void console_start(void)
{
    const esp_console_cmd_t gain = {
        .command = "gain",
        .help = "Input gain in dB, -20 to 20",
        .hint = "<dB>",
        .func = cmd_gain,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t bypass = {
        .command = "bypass",
        .help = "1 copies the input to the output",
        .hint = "<0|1>",
        .func = cmd_bypass,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t gate = {
        .command = "gate",
        .help = "Input noise gate ahead of NAM. Threshold -80 to -20 dB",
        .hint = "<dB> [release_ms] | on | off",
        .func = cmd_gate,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t stats = {
        .command = "stats",
        .help = "Blocks, missed deadlines, CPU, latency",
        .hint = nullptr,
        .func = cmd_stats,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t models = {
        .command = "models",
        .help = "List .namb files in the card root",
        .hint = nullptr,
        .func = cmd_models,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    const esp_console_cmd_t model = {
        .command = "model",
        .help = "Load a .namb file, or none for bypass",
        .hint = "<file.namb|none>",
        .func = cmd_model,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&gain));
    ESP_ERROR_CHECK(esp_console_cmd_register(&gate));
    ESP_ERROR_CHECK(esp_console_cmd_register(&bypass));
    ESP_ERROR_CHECK(esp_console_cmd_register(&stats));
    ESP_ERROR_CHECK(esp_console_cmd_register(&models));
    ESP_ERROR_CHECK(esp_console_cmd_register(&model));

    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "nam> ";
    /* Model load and S3 tuning run on this task. The tuner workspace is in PSRAM. */
    repl_config.task_stack_size = 16384;
    repl_config.task_priority = 2;
    repl_config.task_core_id = 0;
    const esp_err_t repl_err = esp_console_new_repl_stdio(&repl_config, &repl);
    if (repl_err != ESP_OK) {
        ESP_LOGE(TAG, "console repl failed: %s", esp_err_to_name(repl_err));
        return;
    }
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
