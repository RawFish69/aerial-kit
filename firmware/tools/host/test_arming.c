/*
 * What main.c does with the arming gates: the console's `arming` list, in the
 * words `status` uses, and the same answer on the wire. main.c is compiled in,
 * which firmware/tests does not do; the gates themselves are tested there.
 */
#include "../../src/core/main.c"

#include <stdarg.h>

#include "flight_fixture.h"

static char printed[2048];

static int capture(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    const size_t used = strlen(printed);
    const int n = vsnprintf(printed + used, sizeof printed - used, format, args);
    va_end(args);
    return n;
}

static void test_arming_list(void)
{
    expect("the console's `arming` is this list", cli_io.arm_list == arm_list_report);

    /* No outputs, no IMU, no link, and the switch off. */
    ak_flight_init(&flight, &ak_mixer_quad_x);
    memset(&flight.cmd, 0, sizeof flight.cmd);
    flight.board_outputs_known = 0;
    flight.imu_valid = 0;
    imu_ok = 1;
    printed[0] = '\0';
    arm_list_report(capture);
    fputs(printed, stdout);
    expect("three hardware gates are counted, before any request",
           strstr(printed, "3 things are in the way before it is asked") != 0);
    expect("each in the sentence `status` uses",
           strstr(printed, "the board has not said what its outputs are") != 0 &&
           strstr(printed, "no receiver has spoken") != 0 &&
           strstr(printed, "the inertial sensor opened at boot") != 0);

    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.link_live = 1;
    flight.est.converged = 1;
    printed[0] = '\0';
    arm_list_report(capture);
    expect("a healthy aircraft with the switch off says so",
           strstr(printed, "nothing is in the way; the arm switch is off") != 0);
}

/* The same answer on the wire: the last eight bytes of a telemetry frame,
 * filled by main.c's own status callback. */
static void test_arming_word(void)
{
    flight_with_outputs(&flight, &ak_mixer_quad_x);
    flight.link_live = 1;
    flight.est.converged = 1;
    flight.est.roll = ak_deg2rad(40.0f);
    flight.arm_released = 0;
    ak_rc_input_t rc = rc_at(0.0f, 0.5f, 1, 1, 0);
    ak_rc_decode(&rc, &flight.rc_cfg, &flight.cmd);

    ak_proto_io_t io = { 0 };
    io.status = proto_status;
    uint8_t frame[64];
    const unsigned length = ak_proto_telemetry_frame(&io, 0u, frame, sizeof frame);
    const uint8_t *body = frame + 9;
    expect("a telemetry frame is 41 bytes, a 30-byte status body in it",
           length == 41u && frame[4] == 34u);
    const uint32_t flags = (uint32_t)body[22] | ((uint32_t)body[23] << 8) |
                           ((uint32_t)body[24] << 16) | ((uint32_t)body[25] << 24);
    expect("the flags are the gate's bits",
           flags == (AK_ARM_FLAG(AK_ARM_SWITCH_HELD) |
                     AK_ARM_FLAG(AK_ARM_THROTTLE) |
                     AK_ARM_FLAG(AK_ARM_NOT_LEVEL)));
    expect("then the request, the throttle and the tilt",
           body[26] == 1 && body[27] == 50 && body[28] == 40 && body[29] == 0);
}

int main(void)
{
    test_arming_word();
    test_arming_list();
    printf("arming: %s\n", failures ? "FAILED" : "all ok");
    return failures != 0;
}
