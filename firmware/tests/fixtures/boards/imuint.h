/* The IMU's data-ready line, on the pad the receiver already uses.
 *
 * The collision is not the point - clash.h is that, with an LED and a motor.
 * The point is that `AK_BOARD_IMU_INT` is read as a pin at all.
 *
 * A validator whose PIN_TAILS did not name INT would skip this macro in
 * silence: no collision found, no refusal raised, exit 0, and a board that
 * looks clean. That is a one-word omission with a failure mode that reports
 * success, which is why the word is in the set and why this fixture exists.
 * Its tail is INT rather than the generic GPIO deliberately - an
 * `AK_BOARD_IMU_INT_GPIO` would be read through the GPIO tail that was already
 * there and would prove nothing about the one that was added.
 */
#define AK_BOARD_RC_RX_GPIO 10
#define AK_BOARD_IMU_CS_GPIO 9
#define AK_BOARD_IMU_INT 10
#ifndef AK_BOARD_IMU_FITTED
#define AK_BOARD_IMU_FITTED 1
#endif
