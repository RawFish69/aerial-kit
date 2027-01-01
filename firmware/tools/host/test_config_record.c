/*
 * The saved configuration with every value at its longest, on the table the
 * firmware itself builds: this compiles main.c, boots it against empty board
 * functions (the Makefile generates them) and takes over when it asks for the
 * saved record, which is the first thing it does after the table is complete.
 */
#include "../../src/core/main.c"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int with_wifi;
static char wifi[3][64];
static uint32_t wifi_mode;
static int failures;

static void expect(const char *what, int ok)
{
    printf("%s    %s\n", ok ? "ok" : "FAIL", what);
    failures += !ok;
}

/* The ESP32's own rows, as src/arch/esp32/net.c registers them: that file
 * needs the vendor SDK, so their names and lengths are repeated here. */
unsigned ak_board_param_table(ak_param_t *items, unsigned count)
{
    if (!with_wifi) {
        return count;
    }
    count = ak_params_add_text(items, count, "wifi_ssid", "", wifi[0], 32u, 0u,
                               "", AK_PARAM_GROUP_NETWORK);
    count = ak_params_add_text(items, count, "wifi_pass", "", wifi[1], 63u,
                               AK_PARAM_SECRET, "", AK_PARAM_GROUP_NETWORK);
    count = ak_params_add_text(items, count, "wifi_ap_ssid", "", wifi[2], 32u,
                               0u, "", AK_PARAM_GROUP_NETWORK);
    return ak_params_add_u32(items, count, "wifi_mode", "", &wifi_mode, 0u, 2u,
                             AK_PARAM_GROUP_NETWORK);
}

/* The length of one parameter's line in the record, at its current value. */
static unsigned line_length(ak_param_t *item)
{
    ak_params_t one;
    char line[AK_PARAM_NAME_MAX + AK_PARAM_VALUE_MAX + 4];
    ak_params_init(&one, item, 1u);
    return ak_params_serialize(&one, line, sizeof line);
}

/* Leaves the parameter at the value in its range that spells longest. */
static void widen(ak_param_t *item)
{
    if (item->type == AK_PARAM_TEXT) {
        memset(item->value, 'x', item->max_len);
        ((char *)item->value)[item->max_len] = '\0';
    } else if (item->type == AK_PARAM_U32) {
        *(uint32_t *)item->value = item->max.u;
    } else {
        float *value = item->value;
        const float lo = item->min.f, hi = item->max.f;
        float widest = lo;
        unsigned length = 0u;
        /* Both ends, and a spread between them that reaches the small
         * magnitudes, which are written with the most decimals. */
        for (int i = 0; i < 20000; i++) {
            const float t = (float)rand() / (float)RAND_MAX;
            const float from = (i & 1) ? lo : hi;
            float v = i == 0 ? lo : i == 1 ? hi
                    : (i & 2) ? lo + t * (hi - lo)
                    : from * powf(10.0f, -8.0f * t);
            if (v < lo || v > hi) {
                continue;
            }
            *value = v;
            const unsigned n = line_length(item);
            if (n > length) {
                length = n;
                widest = v;
            }
        }
        *value = widest;
    }
}

static void measure(const char *board)
{
    static char text[8192], msg[96];
    for (unsigned i = 0; i < params.count; i++) {
        widen(&params.items[i]);
    }
    const unsigned length = ak_params_serialize(&params, text, sizeof text);
    printf("      %s: %u parameters of %u slots, %u bytes of %u at their widest\n",
           board, params.count, (unsigned)AK_PARAMS_MAX, length,
           (unsigned)AK_PARAMS_TEXT_MAX);
    expect("the widest record is saved whole",
           ak_params_store(&params, config_scratch, AK_PARAMS_TEXT_MAX) ==
               (int)length);
    expect("and loads with every parameter set",
           ak_params_deserialize(&params, config_scratch, msg, sizeof msg) == 0 &&
               params.load_applied == params.count && params.load_unknown == 0u);
    /* What an older build wrote: fewer names, loaded over today's table. */
    expect("a short record from an older build still loads",
           ak_params_deserialize(&params, "rate_kp_roll=0.250\nmanual_channel=7\n",
                                 msg, sizeof msg) == 0 &&
               params.load_applied == 2u);
}

int ak_board_config_read(void *buf, uint32_t len)
{
    (void)buf;
    (void)len;
    expect("every parameter the firmware registers fitted the table",
           ak_params_overflow() == 0u);
    measure(with_wifi ? "ESP32" : "F405");
    printf("config record: %s\n", failures ? "FAILED" : "all ok");
    exit(failures != 0);
}

int main(int argc, char **argv)
{
    with_wifi = argc > 1 && strcmp(argv[1], "esp32") == 0;
    ak_firmware_main();
    return 1;
}
