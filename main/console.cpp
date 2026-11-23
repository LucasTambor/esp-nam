#include "audio_task.h"
#include "board_audio.h"

#include "esp_console.h"
#include "esp_err.h"

#include <cstdio>
#include <cstdlib>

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

static int cmd_stats(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    audio_task_stats stats = {};
    audio_task_copy_stats(&stats);
    const uint32_t cpu_hz = 240000000;
    const double process_ms =
        stats.cycles_mean == 0 ? 0.0 : (static_cast<double>(stats.cycles_mean) * 1000.0) / cpu_hz;
    const double dma_ms =
        (2.0 * BOARD_AUDIO_DMA_DESC * BOARD_AUDIO_BLOCK_FRAMES * 1000.0) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    const double block_ms = (1000.0 * BOARD_AUDIO_BLOCK_FRAMES) / BOARD_AUDIO_SAMPLE_RATE_HZ;
    const double latency_ms = dma_ms + (stats.output_nam ? block_ms : 0.0);
    printf("blocks %lu\n", static_cast<unsigned long>(stats.blocks));
    printf("nam_blocks %lu\n", static_cast<unsigned long>(stats.nam_blocks));
    printf("nam_played %lu\n", static_cast<unsigned long>(stats.nam_played));
    printf("missed %lu\n", static_cast<unsigned long>(stats.missed));
    printf("io_errors %lu\n", static_cast<unsigned long>(stats.io_errors));
    printf("cycles_max %lu\n", static_cast<unsigned long>(stats.cycles_max));
    printf("cycles_mean %lu\n", static_cast<unsigned long>(stats.cycles_mean));
    printf("budget_cycles %lu\n", static_cast<unsigned long>(stats.budget_cycles));
    printf("process_ms %.2f\n", process_ms);
    printf("dma_ms %.2f\n", dma_ms);
    printf("latency_ms %.2f\n", latency_ms);
    printf("cpu0_busy_pct %d\n", stats.cpu0_busy_pct);
    printf("cpu1_busy_pct %d\n", stats.cpu1_busy_pct);
    printf("gain_db %.1f\n", stats.input_gain_db);
    printf("output_db %.2f\n", stats.output_gain_db);
    printf("bypass %d\n", stats.bypass);
    printf("output_nam %d\n", stats.output_nam);
    return 0;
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
    const esp_console_cmd_t stats = {
        .command = "stats",
        .help = "Blocks, missed deadlines, CPU, latency",
        .hint = nullptr,
        .func = cmd_stats,
        .argtable = nullptr,
        .func_w_context = nullptr,
        .context = nullptr,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&gain));
    ESP_ERROR_CHECK(esp_console_cmd_register(&bypass));
    ESP_ERROR_CHECK(esp_console_cmd_register(&stats));

    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "nam> ";
    repl_config.task_stack_size = 6144;
    repl_config.task_priority = 2;
    repl_config.task_core_id = 0;
    ESP_ERROR_CHECK(esp_console_new_repl_stdio(&repl_config, &repl));
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
