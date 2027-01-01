/*
 * The custom radio, and which channel arms.
 *
 * "Our custom radio" is the ESP-NOW link in the public aerial-kit repository
 * (firmware/legacy/espnow, read at b4412ac). Its receiver does not speak a
 * private format to the flight controller: it speaks CRSF by default, or SBUS,
 * PPM, iBus or S.Port, selected by OUTPUT_PROTOCOL in its config.h. So it needs
 * no new protocol here - it shares the receiver port (Feather D0/D1) with
 * ExpressLRS, one radio at a time, as `rc_protocol 0`.
 *
 * What it does need is the channel it arms on. Its arm button is AUX1, which is
 * rcChannels[4] - CH5 - and ExpressLRS puts its arm switch on CH5 by convention
 * too. This firmware read the arm switch on CH6 and the mode switch on CH5,
 * fixed, so with either radio the arm switch toggled angle mode and nothing
 * armed. `arm_channel` and `mode_channel` (ak_rc.h) make both configurable,
 * with the old order as the default.
 *
 * **And the radio's encoder has a packing defect, found writing this test.**
 * Four of its 22 payload bytes mask the next channel's low bits too narrowly:
 * bytes 1 and 12 take `ch & 0x07` where CRSF needs `ch & 0x1F` (bits 3-4 of
 * CH2 - **pitch** - and CH10 are dropped), and bytes 8 and 19 take `ch & 0x3`
 * where it needs `ch & 0x3F` (bits 2-5 of CH7 and CH15). The pitch stick
 * therefore arrives with up to 24 counts of error, in steps, and no flight
 * controller can recover bits that never left the radio. The fix is those
 * two masks in crsf_bridge.cpp (lines 145 and 153 at b4412ac, and the same two
 * for the second eight channels); the test below pins the defect, and shows
 * that correcting exactly those masks makes all sixteen channels exact.
 *
 * The frame below is built by a transcription of the radio's own encoder -
 * CRSFBridge::sendRcChannels and packRcChannels in crsf_bridge.cpp, byte for
 * byte, including its address (0xC8), its length byte (24) and its CRC (DVB-S2
 * over type and payload). It is deliberately *not* built with this firmware's
 * own CRSF helpers: a test that encodes with the decoder's idea of the format
 * can only show the decoder agrees with itself.
 */

#include <string.h>

#include "ak_crsf.h"
#include "ak_rc.h"
#include "tests.h"

/* --- the radio's encoder, transcribed (crsf_bridge.cpp) ------------------- */

#define RADIO_CRSF_ADDRESS_FLIGHT_CONTROLLER 0xC8u
#define RADIO_CRSF_FRAMETYPE_RC_CHANNELS     0x16u
#define RADIO_CRSF_CHANNEL_VALUE_MIN         172u
#define RADIO_CRSF_CHANNEL_VALUE_MAX         1811u

static uint8_t radio_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80u) {
                crc = (uint8_t)((crc << 1) ^ 0xD5u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void radio_pack(const uint16_t *channels, uint8_t *payload)
{
    uint16_t ch[16];
    for (int i = 0; i < 16; i++) {
        ch[i] = channels[i];
        if (ch[i] < RADIO_CRSF_CHANNEL_VALUE_MIN) {
            ch[i] = RADIO_CRSF_CHANNEL_VALUE_MIN;
        }
        if (ch[i] > RADIO_CRSF_CHANNEL_VALUE_MAX) {
            ch[i] = RADIO_CRSF_CHANNEL_VALUE_MAX;
        }
    }
    payload[0]  = (uint8_t)(ch[0] & 0xFF);
    payload[1]  = (uint8_t)((ch[0] >> 8) | (uint8_t)((ch[1] & 0x07) << 3));
    payload[2]  = (uint8_t)((ch[1] >> 5) | (uint8_t)((ch[2] & 0x3F) << 6));
    payload[3]  = (uint8_t)(ch[2] >> 2);
    payload[4]  = (uint8_t)((ch[2] >> 10) | (uint8_t)((ch[3] & 0x01FF) << 1));
    payload[5]  = (uint8_t)((ch[3] >> 7) | (uint8_t)((ch[4] & 0x0F) << 4));
    payload[6]  = (uint8_t)((ch[4] >> 4) | (uint8_t)((ch[5] & 0x01) << 7));
    payload[7]  = (uint8_t)(ch[5] >> 1);
    payload[8]  = (uint8_t)((ch[5] >> 9) | (uint8_t)((ch[6] & 0x3) << 2));
    payload[9]  = (uint8_t)((ch[6] >> 6) | (uint8_t)((ch[7] & 0x1F) << 5));
    payload[10] = (uint8_t)(ch[7] >> 3);
    payload[11] = (uint8_t)(ch[8] & 0xFF);
    payload[12] = (uint8_t)((ch[8] >> 8) | (uint8_t)((ch[9] & 0x07) << 3));
    payload[13] = (uint8_t)((ch[9] >> 5) | (uint8_t)((ch[10] & 0x3F) << 6));
    payload[14] = (uint8_t)(ch[10] >> 2);
    payload[15] = (uint8_t)((ch[10] >> 10) | (uint8_t)((ch[11] & 0x01FF) << 1));
    payload[16] = (uint8_t)((ch[11] >> 7) | (uint8_t)((ch[12] & 0x0F) << 4));
    payload[17] = (uint8_t)((ch[12] >> 4) | (uint8_t)((ch[13] & 0x01) << 7));
    payload[18] = (uint8_t)(ch[13] >> 1);
    payload[19] = (uint8_t)((ch[13] >> 9) | (uint8_t)((ch[14] & 0x3) << 2));
    payload[20] = (uint8_t)((ch[14] >> 6) | (uint8_t)((ch[15] & 0x1F) << 5));
    payload[21] = (uint8_t)(ch[15] >> 3);
}

/* The same encoder with the two masks corrected (0x07 -> 0x1F, 0x3 -> 0x3F),
 * which is the whole of the fix this file proposes. */
static void radio_pack_fixed(const uint16_t *channels, uint8_t *payload)
{
    radio_pack(channels, payload);
    payload[1]  = (uint8_t)((channels[0] >> 8) | (uint8_t)((channels[1] & 0x1F) << 3));
    payload[8]  = (uint8_t)((channels[5] >> 9) | (uint8_t)((channels[6] & 0x3F) << 2));
    payload[12] = (uint8_t)((channels[8] >> 8) | (uint8_t)((channels[9] & 0x1F) << 3));
    payload[19] = (uint8_t)((channels[13] >> 9) | (uint8_t)((channels[14] & 0x3F) << 2));
}

/* CRSFBridge::sendRcChannels: [address][length 24][type][22 bytes][crc]. */
static void radio_frame(const uint16_t *channels, uint8_t frame[26])
{
    uint8_t *payload = &frame[2];
    frame[0] = RADIO_CRSF_ADDRESS_FLIGHT_CONTROLLER;
    frame[1] = 24;
    payload[0] = RADIO_CRSF_FRAMETYPE_RC_CHANNELS;
    radio_pack(channels, &payload[1]);
    frame[25] = radio_crc8(&frame[2], 23);
}

/* The radio's channel layout (main.cpp): AETR, then AUX1 (the arm button),
 * AUX2, AUX3 on indices 4..6, the rest at the minimum. */
static void radio_channels(uint16_t ch[16], float throttle, int aux1, int aux2)
{
    for (int i = 0; i < 16; i++) {
        ch[i] = 172u;
    }
    ch[0] = 992u;                                       /* roll */
    ch[1] = 992u;                                       /* pitch */
    ch[2] = (uint16_t)(172.0f + throttle * 1639.0f);    /* throttle */
    ch[3] = 992u;                                       /* yaw */
    ch[4] = aux1 ? 1811u : 172u;                        /* AUX1: arm */
    ch[5] = aux2 ? 1811u : 172u;                        /* AUX2 */
}

static int feed_frame(ak_crsf_t *crsf, const uint8_t *frame, ak_rc_input_t *rc)
{
    int done = 0;
    for (int i = 0; i < 26; i++) {
        done = ak_crsf_feed(crsf, frame[i], rc, 1000u);
    }
    return done;
}

void test_custom_radio(void)
{
    uint16_t ch[16];
    uint8_t frame[26];
    ak_crsf_t crsf;
    ak_rc_input_t rc;
    ak_rc_command_t cmd;
    ak_rc_config_t cfg;

    /* --- the radio's frame is CRSF this firmware reads ----------------- */

    radio_channels(ch, 0.0f, 1, 0);
    radio_frame(ch, frame);
    ak_crsf_init(&crsf);
    memset(&rc, 0, sizeof rc);
    expect("the custom radio's RC frame, built by its own encoder, is accepted",
           feed_frame(&crsf, frame, &rc) == 1 && crsf.crc_errors == 0u &&
               crsf.rejected == 0u && rc.valid);
    /* The frame above is all centres and ends, whose low bits happen to be
     * ones the defect does not touch - which is why a centred-stick test
     * passes. A pitch of 1000 counts sets bit 3; an AUX3 of 1500 sets bits
     * 2-5. Every channel is given a value that exercises its bits. */
    {
        uint16_t probe[16];
        uint8_t payload[22];
        uint16_t got[AK_CRSF_CHANNELS];
        for (int i = 0; i < 16; i++) {
            probe[i] = (uint16_t)(173u + 97u * (unsigned)i);
        }
        probe[1] = 1000u;
        probe[6] = 1500u;

        radio_pack(probe, payload);
        ak_crsf_unpack(payload, got);
        int intact = got[0] == probe[0] && got[2] == probe[2] &&
                     got[3] == probe[3] && got[4] == probe[4] &&
                     got[5] == probe[5] && got[7] == probe[7];
        expect("roll, throttle, yaw, AUX1, AUX2 and AUX4 arrive exactly as the "
               "radio set them", intact);
        expect("pitch does not: the radio drops bits 3-4 of CH2 (1000 counts "
               "arrive as 992)", got[1] != probe[1] && got[1] == 992u);
        expect("and AUX3 (CH7) loses bits 2-5 the same way",
               got[6] != probe[6]);

        radio_pack_fixed(probe, payload);
        ak_crsf_unpack(payload, got);
        int all = 1;
        for (int i = 0; i < 16; i++) {
            if (got[i] != probe[i]) {
                all = 0;
            }
        }
        expect("with the radio's two masks corrected, all sixteen channels "
               "arrive exactly - the fix is in the radio, not here", all);
    }

    /* --- the hazard: the old fixed order ------------------------------- */

    ak_rc_default_config(&cfg);
    expect("by default the arm switch is CH6 and the mode switch CH5, as "
           "before", cfg.arm_channel == 6u && cfg.mode_channel == 5u);
    expect("so the radio's arm button (AUX1, CH5) does not arm by default",
           ak_rc_decode(&rc, &cfg, &cmd) == 1 && cmd.arm_request == 0);
    expect("it selects angle mode instead - the switch a pilot thinks arms",
           cmd.angle_mode == 1);

    /* --- configured for the radio -------------------------------------- */

    cfg.arm_channel = 5u;
    cfg.mode_channel = 6u;
    expect("with arm_channel 5, the radio's arm button arms",
           ak_rc_decode(&rc, &cfg, &cmd) == 1 && cmd.arm_request == 1 &&
               cmd.angle_mode == 0);

    radio_channels(ch, 0.0f, 0, 1);
    radio_frame(ch, frame);
    expect("and with the button released and AUX2 up, it is disarmed in "
           "angle mode",
           feed_frame(&crsf, frame, &rc) == 1 &&
               ak_rc_decode(&rc, &cfg, &cmd) == 1 && cmd.arm_request == 0 &&
               cmd.angle_mode == 1);

    radio_channels(ch, 0.5f, 1, 0);
    radio_frame(ch, frame);
    expect("and the sticks are unaffected by where the switches are: half "
           "throttle reads as half",
           feed_frame(&crsf, frame, &rc) == 1 &&
               ak_rc_decode(&rc, &cfg, &cmd) == 1 &&
               cmd.throttle > 0.49f && cmd.throttle < 0.51f &&
               cmd.roll == 0.0f && cmd.pitch == 0.0f && cmd.yaw == 0.0f);

    /* --- a configuration that cannot be right is not guessed at -------- */

    /* Full throttle, so the stick sits above the arm threshold: a check on a
     * stick at its minimum would pass whether or not sticks were refused,
     * which is what the first version of this did (the falsification found
     * it). */
    radio_channels(ch, 1.0f, 1, 1);
    radio_frame(ch, frame);
    (void)feed_frame(&crsf, frame, &rc);
    cfg.arm_channel = 3u; /* the throttle stick */
    cfg.mode_channel = 6u;
    expect("an arm channel on a stick never arms",
           ak_rc_decode(&rc, &cfg, &cmd) == 1 && cmd.arm_request == 0);
    cfg.arm_channel = 9u; /* past the eight the core reads */
    expect("nor does one past the channels the core reads",
           ak_rc_decode(&rc, &cfg, &cmd) == 1 && cmd.arm_request == 0);
    cfg.arm_channel = 5u;
    cfg.mode_channel = 5u;
    expect("and arm and mode on one channel is neither an arm request nor "
           "angle mode",
           ak_rc_decode(&rc, &cfg, &cmd) == 1 && cmd.arm_request == 0 &&
               cmd.angle_mode == 0);
}
