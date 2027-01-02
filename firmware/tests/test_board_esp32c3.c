/*
 * The ESP32C3DEV board file, run on the host against the ESP32 port stubs.
 *
 * The C3 has two RMT transmit channels and two LEDC servo channels
 * (AK_BOARD_MOTORS = 2u, AK_BOARD_SERVOS = 2u), so its default airframe must
 * match those pads rather than inheriting the 4-motor quad-X default (0u),
 * which fails preflight and the arming fit check on a fresh boot.
 */

#include <string.h>

#include "board.h"
#include "esp.h"

#include "ak_board.h"
#include "ak_flight.h"
#include "ak_mixer.h"
#include "tests.h"

/* Stubs for the ESP32 platform files not compiled into host unit tests
 * (console.c, nvs.c, flashlog.c). */
void ak_esp_console_init(uint32_t baud) { (void)baud; }
int ak_esp_console_poll_rx(uint8_t *byte) { (void)byte; return 0; }
uint32_t AK_ESP_CONSOLE_UART(void) { return 0u; }
int ak_esp_config_read(void *buf, uint32_t len) { (void)buf; (void)len; return 0; }
int ak_esp_config_write(const void *buf, uint32_t len) { (void)buf; (void)len; return 0; }
const ak_flashlog_store_t *ak_esp_log_store(void) { return 0; }

void test_board_esp32c3(void)
{
    unsigned shape_motors = 0u;
    unsigned shape_servos = 0u;
    const uint32_t airframe = ak_board_default_airframe();
    const ak_mixer_t *mix = ak_mixer_for_airframe(airframe);

    ak_board_output_shape(&shape_motors, &shape_servos);
    expect("ESP32C3DEV declares 2 motor and 2 servo channels",
           shape_motors == 2u && shape_servos == 2u &&
               AK_BOARD_MOTORS == 2u && AK_BOARD_SERVOS == 2u);

    expect("ESP32C3DEV defaults to airframe 1 (twin-motor elevon wing)",
           airframe == 1u && mix == &ak_mixer_elevon_wing &&
               strcmp(mix->name, "elevon-wing") == 0);

    unsigned mix_motors = 0u;
    unsigned mix_servos = 0u;
    for (uint8_t i = 0u; i < mix->count; i++) {
        if (mix->kind[i] == AK_OUT_SERVO) {
            mix_servos++;
        } else {
            mix_motors++;
        }
    }
    expect("ESP32C3DEV default airframe is an exact 1:1 hardware match",
           mix_motors == shape_motors && mix_servos == shape_servos);

    /* Airframe 7 (single-motor wing) also fits; airframe 0 (quad-X) does not. */
    expect("airframe 7 also fits ESP32C3DEV pads",
           ak_mixer_for_airframe(7u) == &ak_mixer_elevon_wing_single);
    expect("airframe 0 (quad-X) needs 4 motors and exceeds C3 hardware",
           ak_mixer_for_airframe(0u)->count == 4u && shape_motors < 4u);

    ak_flight_t flight;
    ak_arm_state_t arm_state;
    ak_rc_command_t cmd;
    memset(&cmd, 0, sizeof cmd);
    cmd.arm_request = 1;

    ak_flight_init(&flight, mix);
    flight.airframe = airframe;
    ak_flight_apply_airframe(&flight);
    ak_flight_set_board_outputs(&flight, shape_motors, shape_servos);
    ak_flight_arm_state(&flight, &cmd, &arm_state);
    expect("flight core accepts ESP32C3DEV default airframe on C3 shape",
           (arm_state.flags & AK_ARM_FLAG(AK_ARM_OUTPUTS)) == 0u);

    ak_flight_init(&flight, ak_mixer_for_airframe(0u));
    ak_flight_set_board_outputs(&flight, shape_motors, shape_servos);
    flight.link_live = 1;
    flight.imu_valid = 1;
    flight.arm_released = 1;
    flight.est.converged = 1;
    ak_flight_arm_state(&flight, &cmd, &arm_state);
    expect("flight core refuses quad-X (airframe 0) on C3 shape",
           (arm_state.flags & AK_ARM_FLAG(AK_ARM_OUTPUTS)) != 0u &&
               ak_flight_arm_check(&flight, &cmd, 0) == AK_ARM_OUTPUTS);
}
