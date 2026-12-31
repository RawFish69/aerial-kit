#include "ak_dshot_bidir.h"

#include "ak_dshot_capture.h"
#include "ak_dshot_gcr.h"

uint16_t ak_dshot_bidir_frame(uint16_t frame)
{
    return (uint16_t)(frame ^ 0x000Fu);
}

static int is_rate(uint32_t khz)
{
    return khz == 150u || khz == 300u || khz == 600u;
}

uint32_t ak_dshot_bidir_reply_bit_ticks(uint32_t tick_hz, uint32_t khz)
{
    if (!is_rate(khz)) {
        return 0u;
    }
    const uint32_t bit_hz = khz * 1250u; /* 5/4 of the command rate */

    return (tick_hz + bit_hz / 2u) / bit_hz;
}

uint32_t ak_dshot_bidir_listen_us(uint32_t khz)
{
    if (!is_rate(khz)) {
        return 0u;
    }
    /* 21 reply bits and one spare, at 5/4 of khz: 22 * 800 / khz us. */
    return AK_DSHOT_BIDIR_TURNAROUND_US + (17600u + khz - 1u) / khz;
}

uint32_t ak_dshot_bidir_window_us(uint32_t khz)
{
    if (!is_rate(khz)) {
        return 0u;
    }
    return (16000u + khz - 1u) / khz + ak_dshot_bidir_listen_us(khz);
}

ak_dshot_reply_t ak_dshot_bidir_decode(const uint16_t *edges, unsigned count,
                                       uint32_t bit_ticks, uint16_t *value)
{
    ak_dshot_run_t runs[AK_DSHOT_BIDIR_EDGES_MAX];
    uint8_t bits[AK_DSHOT_GCR_BITS];
    uint16_t decoded = 0u;

    if (count == 0u) {
        return AK_DSHOT_REPLY_MISSING;
    }
    /* The line starts idle high and a whole reply leaves it high again, so the
     * edges come in pairs. An odd number is a reply joined late or cut off. */
    if ((count & 1u) != 0u || count > AK_DSHOT_BIDIR_EDGES_MAX ||
        bit_ticks < 2u * AK_DSHOT_CAPTURE_OVERSAMPLE) {
        return AK_DSHOT_REPLY_BAD_FRAME;
    }

    for (unsigned i = 0u; i + 1u < count; i++) {
        const uint32_t ticks = (uint16_t)(edges[i + 1u] - edges[i]);
        const uint32_t samples =
            (ticks * AK_DSHOT_CAPTURE_OVERSAMPLE + bit_ticks / 2u) / bit_ticks;

        /* Under about half a bit is a glitch, which the slicer would count as
         * a whole bit. */
        if (samples < 2u) {
            return AK_DSHOT_REPLY_BAD_FRAME;
        }
        runs[i].level = (uint8_t)(i & 1u);
        runs[i].samples = (uint16_t)(samples > 0xFFFFu ? 0xFFFFu : samples);
    }

    if (ak_dshot_capture_slice(runs, count - 1u, bits) !=
        AK_DSHOT_CAPTURE_OK) {
        return AK_DSHOT_REPLY_BAD_FRAME;
    }
    switch (ak_dshot_gcr_decode(bits, &decoded)) {
    case AK_DSHOT_GCR_OK:
        *value = decoded;
        return AK_DSHOT_REPLY_OK;
    case AK_DSHOT_GCR_BAD_CRC:
        return AK_DSHOT_REPLY_BAD_CHECKSUM;
    default:
        return AK_DSHOT_REPLY_BAD_FRAME;
    }
}

void ak_dshot_telem_reset(ak_dshot_telem_t *telem)
{
    telem->erpm = 0u;
    telem->erpm_ms = 0u;
    telem->good = 0u;
    telem->missing = 0u;
    telem->bad_frame = 0u;
    telem->bad_checksum = 0u;
    telem->have_erpm = 0u;
    telem->last = (uint8_t)AK_DSHOT_REPLY_MISSING;
}

void ak_dshot_telem_update(ak_dshot_telem_t *telem, ak_dshot_reply_t reply,
                           uint16_t value, uint32_t now_ms)
{
    uint32_t erpm = 0u;

    if (reply == AK_DSHOT_REPLY_OK &&
        ak_dshot_erpm_from_value(value, &erpm) == AK_DSHOT_ERPM_INVALID) {
        reply = AK_DSHOT_REPLY_BAD_FRAME;
    }
    telem->last = (uint8_t)reply;

    switch (reply) {
    case AK_DSHOT_REPLY_OK:
        telem->erpm = erpm;
        telem->erpm_ms = now_ms;
        telem->have_erpm = 1u;
        telem->good++;
        break;
    case AK_DSHOT_REPLY_MISSING:
        telem->missing++;
        break;
    case AK_DSHOT_REPLY_BAD_CHECKSUM:
        telem->bad_checksum++;
        break;
    default:
        telem->bad_frame++;
        break;
    }
}

ak_dshot_telem_state_t ak_dshot_telem_state(const ak_dshot_telem_t *telem,
                                            uint32_t now_ms)
{
    if (telem->have_erpm != 0u &&
        (uint32_t)(now_ms - telem->erpm_ms) > AK_DSHOT_TELEM_STALE_MS) {
        return AK_DSHOT_TELEM_STALE;
    }
    if (telem->last == (uint8_t)AK_DSHOT_REPLY_BAD_CHECKSUM) {
        return AK_DSHOT_TELEM_BAD_CHECKSUM;
    }
    if (telem->last == (uint8_t)AK_DSHOT_REPLY_BAD_FRAME) {
        return AK_DSHOT_TELEM_BAD_FRAME;
    }
    return telem->have_erpm != 0u ? AK_DSHOT_TELEM_VALID : AK_DSHOT_TELEM_NONE;
}

const char *ak_dshot_telem_state_name(ak_dshot_telem_state_t state)
{
    switch (state) {
    case AK_DSHOT_TELEM_VALID:
        return "valid";
    case AK_DSHOT_TELEM_STALE:
        return "stale";
    case AK_DSHOT_TELEM_BAD_CHECKSUM:
        return "bad checksum";
    case AK_DSHOT_TELEM_BAD_FRAME:
        return "bad frame";
    default:
        return "no reply";
    }
}
