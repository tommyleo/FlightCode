/*
 * PC regression for arming and the two-stage receiver failsafe.
 * Builds the real flight_control.c against small mocks of the board,
 * DShot, settings and flight log modules.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "flight_control.h"
#include "flight_log.h"
#include "flight_settings.h"
#include "dshot.h"
#include "board.h"
#include "arm_failsafe.h"

static uint32_t now_us = 1000U;
static flight_settings_t settings;
static int log_starts, log_stops, log_rx_stops;
static bool log_rx_failsafe;
static float last_logged_throttle;
static float last_logged_setpoint[3];

uint32_t board_micros(void) { return now_us; }
const flight_settings_t *flight_settings_get(void) { return &settings; }
uint16_t dshot_from_percent(float percent)
{
    if (percent <= 0.0f) return 0U;
    if (percent >= 100.0f) return 2047U;
    return (uint16_t)(48.0f + percent * 19.99f);
}
void flight_log_init(void) {}
void flight_log_start(void) { ++log_starts; }
void flight_log_stop(uint8_t flag) { (void)flag; ++log_stops; }
void flight_log_stop_rx(bool failsafe) { log_rx_failsafe = failsafe; ++log_rx_stops; }
void flight_log_record(const float gyro_raw[3], const float gyro_filtered[3],
                       const float setpoint[3], const float p_term[3],
                       const float i_term[3], const float d_unfiltered[3],
                       const float d_filtered[3], const float ff_term[3],
                       const uint16_t motors[4], float throttle_percent,
                       bool mixer_saturated, uint16_t main_loop_us,
                       uint16_t gyro_loop_us, const float pid_output[3])
{
    (void)gyro_raw; (void)gyro_filtered; (void)p_term; (void)i_term;
    (void)d_unfiltered; (void)d_filtered; (void)ff_term; (void)motors;
    (void)mixer_saturated; (void)main_loop_us; (void)gyro_loop_us;
    (void)pid_output;
    last_logged_throttle = throttle_percent;
    memcpy(last_logged_setpoint, setpoint, sizeof(last_logged_setpoint));
}

/* AETR: ch0 roll, ch1 pitch, ch2 throttle, ch3 yaw, ch4 arm. */
static sbus_data_t rx;
static const imu_sample_t still = {0};
static uint16_t motors[4];

static void set_link(bool valid, bool arm_high, uint16_t throttle_us)
{
    rx.valid = valid;
    rx.loss_reason = valid ? SBUS_LOSS_NONE : SBUS_LOSS_TIMEOUT;
    rx.channel_us[2] = throttle_us;
    rx.channel_us[4] = arm_high ? 2000U : 1000U;
}

/* Run the 8 kHz loop for the given time. */
static void run_us(uint32_t duration_us)
{
    for (uint32_t t = 0; t < duration_us; t += 125U) {
        now_us += 125U;
        flight_control_update(&still, &rx, 0.000125f, 125U, 125U, motors);
    }
}

static bool motors_running(void)
{
    return motors[0] || motors[1] || motors[2] || motors[3];
}

static void boot(void)
{
    memset(&rx, 0, sizeof(rx));
    for (int i = 0; i < 16; ++i) rx.channel_us[i] = 1500U;
    settings.receiver_channel_order = RECEIVER_ORDER_AETR1234;
    settings.arm_channel = 4U;
    settings.arm_min_us = 1700U;
    settings.arm_max_us = 2100U;
    settings.gyro_lpf_hz = 100.0f;
    settings.dterm_lpf_hz = 100.0f;
    flight_control_init();
    set_link(true, false, 1000U);
    run_us(1100000U);              /* boot gyro calibration */
    assert(flight_control_is_calibrated());
}

static void arm(void)
{
    set_link(true, false, 1000U);
    run_us(10000U);
    set_link(true, true, 1000U);
    run_us(1100000U);              /* arm gyro calibration */
    assert(flight_control_is_armed());
}

static void test_short_glitch_keeps_flying(void)
{
    boot(); arm();
    set_link(true, true, 1500U);   /* 50 % throttle, roll right */
    rx.channel_us[0] = 1800U;
    run_us(100000U);
    set_link(false, false, 1000U); /* link lost: stale/garbage frames */
    rx.channel_us[0] = 1000U;
    run_us(500000U);
    assert(flight_control_is_armed());
    assert(motors_running());
    assert(last_logged_throttle == 50.0f);       /* throttle held */
    assert(last_logged_setpoint[0] == 0.0f);     /* sticks centred */
    assert(log_rx_stops == 0);
    set_link(true, true, 1400U);   /* link back, switch still up */
    rx.channel_us[0] = 1500U;
    run_us(10000U);
    assert(flight_control_is_armed());
    assert(last_logged_throttle == 40.0f);
}

static void test_long_loss_disarms(void)
{
    boot(); arm();
    log_rx_stops = 0;
    set_link(true, true, 1500U);
    run_us(10000U);
    set_link(false, false, 1000U);
    run_us(ARM_FAILSAFE_STAGE1_US - 2000U);
    assert(flight_control_is_armed());
    run_us(4000U);
    assert(!flight_control_is_armed());
    assert(!motors_running());
    assert(log_rx_stops == 1 && !log_rx_failsafe);
}

static void test_no_auto_rearm_after_failsafe(void)
{
    boot(); arm();
    set_link(false, false, 1000U);
    run_us(ARM_FAILSAFE_STAGE1_US + 10000U);
    assert(!flight_control_is_armed());
    /* Link returns with arm switch still up and throttle low. */
    set_link(true, true, 1000U);
    run_us(2000000U);
    assert(!flight_control_is_armed());
    assert(!motors_running());
    /* Pilot cycles the arm switch: arming works again. */
    arm();
}

static void test_link_loss_while_disarmed_needs_switch_cycle(void)
{
    boot();
    set_link(true, false, 1000U);
    run_us(10000U);
    set_link(false, false, 1000U);  /* switch raised while link is down */
    run_us(300000U);
    set_link(true, true, 1000U);
    run_us(2000000U);
    assert(!flight_control_is_armed());
    arm();
}

static void test_switch_low_on_recovery_disarms(void)
{
    boot(); arm();
    set_link(false, false, 1000U);
    run_us(300000U);
    assert(flight_control_is_armed());
    set_link(true, false, 1000U);
    run_us(1000U);
    assert(!flight_control_is_armed());
}

static void test_aborted_arm_needs_switch_cycle(void)
{
    boot();
    set_link(true, false, 1000U);
    run_us(10000U);
    set_link(true, true, 1000U);
    run_us(200000U);
    set_link(true, true, 1500U);    /* throttle raised during arm calibration */
    run_us(10000U);
    set_link(true, true, 1000U);
    run_us(2000000U);
    assert(!flight_control_is_armed());
}

static void test_throttle_high_blocks_arming(void)
{
    boot();
    set_link(true, false, 1000U);
    run_us(10000U);
    set_link(true, true, 1200U);
    run_us(2000000U);
    assert(!flight_control_is_armed());
}

int main(void)
{
    test_short_glitch_keeps_flying();
    test_long_loss_disarms();
    test_no_auto_rearm_after_failsafe();
    test_link_loss_while_disarmed_needs_switch_cycle();
    test_switch_low_on_recovery_disarms();
    test_aborted_arm_needs_switch_cycle();
    test_throttle_high_blocks_arming();
    puts("arm_failsafe_test: OK");
    return 0;
}
