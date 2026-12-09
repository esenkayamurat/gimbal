#include "app.h"

#include <math.h>
#include <string.h>

#define TWO_PI_F 6.28318531f
#define RAD_TO_DEG 57.29578f
#define IMU_FLAG(i) ((uint8_t)((i) == APP_IMU_PLATFORM ? PROTO_FLAG_PLATFORM_IMU : PROTO_FLAG_BASE_IMU))

static void queue_frame(app_t *a, uint8_t type, const uint8_t *payload, uint8_t length)
{
    uint8_t frame[PROTO_MAX_FRAME];
    const size_t size = proto_encode(type, a->tx_seq++, payload, length, frame);
    /* Dolu kuyrukta çerçeve atılır; sıra numarası boşluğu yer istasyonunda kayıp görünür. */
    if (byte_ring_write(&a->tx, frame, size) == 0) {
        a->tx_dropped++;
    }
}

static bool is_stabilizing(const app_t *a)
{
    return a->mode == PROTO_MODE_FB || a->mode == PROTO_MODE_FB_FF;
}

static bool can_change_mode(const app_t *a)
{
    return a->mode != PROTO_MODE_CALIBRATING && a->mode != PROTO_MODE_FAULT;
}

static void set_mode(app_t *a, uint8_t mode)
{
    if (mode != a->mode) {
        controller_reset(&a->controller);
    }
    a->mode = mode;
}

static bool apply_command(app_t *a, const proto_command_t *c)
{
    switch (c->id) {
    case PROTO_CMD_SET_MODE:
        if (!can_change_mode(a)) {
            return false;
        }
        set_mode(a, c->mode);
        return true;
    case PROTO_CMD_SET_FILTER:
        a->filter_kind = c->filter;
        return true;
    case PROTO_CMD_SET_GAINS:
        a->controller.gains.kp = c->kp;
        a->controller.gains.ki = c->ki;
        a->controller.gains.kd = c->kd;
        return true;
    case PROTO_CMD_SET_LEAD:
        a->controller.gains.lead_s = c->lead_s;
        return true;
    case PROTO_CMD_SET_REF:
        a->ref_deg[CTRL_ROLL] = c->ref_roll_deg;
        a->ref_deg[CTRL_PITCH] = c->ref_pitch_deg;
        return true;
    case PROTO_CMD_SET_SHAKE:
        a->shake_target_deg = c->shake_amp_deg;
        a->shake_freq_hz = c->shake_freq_hz;
        return true;
    default:
        return false;
    }
}

static void handle_frame(app_t *a, const proto_frame_t *frame)
{
    proto_command_t command;
    uint8_t ack[PROTO_ACK_SIZE];
    uint8_t status = PROTO_STATUS_REJECTED;

    if (frame->type != PROTO_TYPE_COMMAND) {
        return;
    }
    if (proto_command_parse(frame, &command) && apply_command(a, &command)) {
        status = PROTO_STATUS_OK;
    }
    proto_ack_pack(frame->length > 0 ? frame->payload[0] : 0u, status, frame->seq, ack);
    queue_frame(a, PROTO_TYPE_ACK, ack, PROTO_ACK_SIZE);
}

void app_init(app_t *a, const ctrl_gains_t *gains, uint8_t initial_flags)
{
    memset(a, 0, sizeof(*a));
    a->mode = PROTO_MODE_CALIBRATING;
    a->sticky_flags = initial_flags;
    a->shake_freq_hz = 1.0f;
    controller_init(&a->controller, gains);
    proto_parser_init(&a->parser);
    byte_ring_init(&a->tx);
    for (int i = 0; i < APP_IMU_COUNT; i++) {
        tilt_filter_init(&a->filter[i], APP_FILTER_TAU_S);
        madgwick_init(&a->madgwick[i], APP_MADGWICK_BETA);
    }
}

void app_set_cycle_counter(app_t *a, app_cycle_counter_t counter)
{
    a->cycle_counter = counter;
}

void app_rx(app_t *a, const uint8_t *data, size_t length)
{
    for (size_t i = 0; i < length; i++) {
        if (proto_parser_feed(&a->parser, data[i])) {
            handle_frame(a, &a->parser.frame);
        }
    }
}

void app_button(app_t *a)
{
    if (!can_change_mode(a)) {
        return;
    }
    switch (a->mode) {
    case PROTO_MODE_PARK:
        set_mode(a, PROTO_MODE_FB);
        break;
    case PROTO_MODE_FB:
        set_mode(a, PROTO_MODE_FB_FF);
        break;
    case PROTO_MODE_FB_FF:
        set_mode(a, PROTO_MODE_OFF);
        break;
    default:
        set_mode(a, PROTO_MODE_PARK);
        break;
    }
}

/* Taban sabit dururken jiroskop sapmasını ölçer; hareket algılanırsa baştan başlar. */
static void calibrate(app_t *a, const app_imu_t imu[APP_IMU_COUNT])
{
    for (int i = 0; i < APP_IMU_COUNT; i++) {
        if (!imu[i].valid || fabsf(imu[i].gx_dps) > APP_CALIBRATION_MAX_DPS ||
            fabsf(imu[i].gy_dps) > APP_CALIBRATION_MAX_DPS ||
            fabsf(imu[i].gz_dps) > APP_CALIBRATION_MAX_DPS) {
            memset(a->gyro_sum_x, 0, sizeof(a->gyro_sum_x));
            memset(a->gyro_sum_y, 0, sizeof(a->gyro_sum_y));
            memset(a->gyro_sum_z, 0, sizeof(a->gyro_sum_z));
            memset(a->base_accel_sum, 0, sizeof(a->base_accel_sum));
            a->calibration_count = 0;
            return;
        }
    }
    for (int i = 0; i < APP_IMU_COUNT; i++) {
        a->gyro_sum_x[i] += imu[i].gx_dps;
        a->gyro_sum_y[i] += imu[i].gy_dps;
        a->gyro_sum_z[i] += imu[i].gz_dps;
    }
    a->base_accel_sum[0] += imu[APP_IMU_BASE].ax_g;
    a->base_accel_sum[1] += imu[APP_IMU_BASE].ay_g;
    a->base_accel_sum[2] += imu[APP_IMU_BASE].az_g;
    a->calibration_count++;
    if (a->calibration_count >= APP_CALIBRATION_STEPS) {
        for (int i = 0; i < APP_IMU_COUNT; i++) {
            a->gyro_bias_x[i] = a->gyro_sum_x[i] / (float)a->calibration_count;
            a->gyro_bias_y[i] = a->gyro_sum_y[i] / (float)a->calibration_count;
            a->gyro_bias_z[i] = a->gyro_sum_z[i] / (float)a->calibration_count;
        }
        /* Kalibrasyonda MG996R ortadadır: tabanın o anki eğimi sıfır kabul edilir.
         * IMU'nun tabana yamuk yapışmasından gelen sabit sapma böylece silinir. */
        const float ax = a->base_accel_sum[0];
        const float ay = a->base_accel_sum[1];
        const float az = a->base_accel_sum[2];
        a->base_offset_deg[CTRL_ROLL] = atan2f(ay, az) * RAD_TO_DEG;
        a->base_offset_deg[CTRL_PITCH] = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
        a->mode = PROTO_MODE_PARK;
    }
}

static uint32_t read_cycles(const app_t *a)
{
    return a->cycle_counter ? a->cycle_counter() : 0u;
}

static uint16_t clamp_cycles(uint32_t cycles)
{
    return cycles > 0xFFFFu ? 0xFFFFu : (uint16_t)cycles;
}

/* İki filtre de hep çalışır: karşılaştırma aynı veriyle yapılır, geçişte açı sıçramaz. */
static void update_estimates(app_t *a, const app_imu_t imu[APP_IMU_COUNT])
{
    for (int i = 0; i < APP_IMU_COUNT; i++) {
        if (!imu[i].valid) {
            continue; /* tek kayıp örnekte son kestirim korunur */
        }
        const float gx = imu[i].gx_dps - a->gyro_bias_x[i];
        const float gy = imu[i].gy_dps - a->gyro_bias_y[i];
        const float gz = imu[i].gz_dps - a->gyro_bias_z[i];
        const uint32_t t0 = read_cycles(a);
        tilt_filter_update(&a->filter[i], imu[i].ax_g, imu[i].ay_g, imu[i].az_g, gx, gy, APP_DT_S);
        const uint32_t t1 = read_cycles(a);
        madgwick_update(&a->madgwick[i], imu[i].ax_g, imu[i].ay_g, imu[i].az_g, gx, gy, gz, APP_DT_S);
        const uint32_t t2 = read_cycles(a);
        if (i == APP_IMU_PLATFORM) {
            a->comp_cycles = clamp_cycles(t1 - t0);
            a->madgwick_cycles = clamp_cycles(t2 - t1);
        }
        const bool use_madgwick = a->filter_kind == PROTO_FILTER_MADGWICK;
        a->motion[i][CTRL_ROLL].angle_deg = use_madgwick ? a->madgwick[i].roll_deg : a->filter[i].roll_deg;
        a->motion[i][CTRL_ROLL].rate_dps = gx;
        a->motion[i][CTRL_PITCH].angle_deg = use_madgwick ? a->madgwick[i].pitch_deg : a->filter[i].pitch_deg;
        a->motion[i][CTRL_PITCH].rate_dps = gy;
        if (i == APP_IMU_BASE) {
            a->motion[i][CTRL_ROLL].angle_deg -= a->base_offset_deg[CTRL_ROLL];
            a->motion[i][CTRL_PITCH].angle_deg -= a->base_offset_deg[CTRL_PITCH];
        }
    }
}

static void update_health(app_t *a, const app_imu_t imu[APP_IMU_COUNT])
{
    bool all_valid = true;

    for (int i = 0; i < APP_IMU_COUNT; i++) {
        a->misses[i] = imu[i].valid ? 0u : a->misses[i] + 1u;
        all_valid = all_valid && imu[i].valid;
        if (a->misses[i] >= APP_FAULT_MISSES && a->mode != PROTO_MODE_CALIBRATING) {
            a->sticky_flags |= IMU_FLAG(i);
            set_mode(a, PROTO_MODE_FAULT);
        }
    }
    if (a->mode != PROTO_MODE_FAULT) {
        return;
    }
    /* İyileşince önceki moda değil, güvenli PARK'a dönülür. */
    a->healthy_steps = all_valid ? a->healthy_steps + 1u : 0u;
    if (a->healthy_steps >= APP_RECOVERY_STEPS) {
        a->healthy_steps = 0;
        a->sticky_flags &= (uint8_t)~(PROTO_FLAG_PLATFORM_IMU | PROTO_FLAG_BASE_IMU);
        set_mode(a, PROTO_MODE_PARK);
    }
}

static float move_toward(float value, float target, float max_step)
{
    const float diff = target - value;
    if (fabsf(diff) <= max_step) {
        return target;
    }
    return value + (diff > 0.0f ? max_step : -max_step);
}

static void update_shake(app_t *a)
{
    const bool enabled = a->mode == PROTO_MODE_OFF || is_stabilizing(a);
    const float target = enabled ? a->shake_target_deg : 0.0f;

    a->shake_amp_deg = move_toward(a->shake_amp_deg, target, APP_SHAKE_RAMP_DPS * APP_DT_S);
    a->shake_phase_rad += TWO_PI_F * a->shake_freq_hz * APP_DT_S;
    if (a->shake_phase_rad > TWO_PI_F) {
        a->shake_phase_rad -= TWO_PI_F;
    }
    a->shake_deg = a->shake_amp_deg * sinf(a->shake_phase_rad);
}

static void update_output(app_t *a)
{
    if (is_stabilizing(a)) {
        const ctrl_mode_t mode = a->mode == PROTO_MODE_FB_FF ? CTRL_FB_FF : CTRL_FB;
        for (int axis = 0; axis < 2; axis++) {
            a->output_deg[axis] = controller_update(
                &a->controller, axis, mode, a->ref_deg[axis], a->motion[APP_IMU_PLATFORM][axis],
                a->motion[APP_IMU_BASE][axis], APP_DT_S);
        }
    } else {
        /* Kontrol kapalıyken servolar sıçramadan ortaya döner. */
        for (int axis = 0; axis < 2; axis++) {
            a->output_deg[axis] = move_toward(a->output_deg[axis], 0.0f, APP_CENTERING_DPS * APP_DT_S);
        }
    }
}

static int16_t to_cdeg(float deg)
{
    if (deg > 327.0f) {
        deg = 327.0f;
    } else if (deg < -327.0f) {
        deg = -327.0f;
    }
    return (int16_t)lroundf(deg * 100.0f);
}

static void queue_telemetry(app_t *a, uint16_t loop_us, uint8_t flags)
{
    proto_telemetry_t t;
    uint8_t payload[PROTO_TELEMETRY_SIZE];
    const bool stabilizing = is_stabilizing(a);

    memset(&t, 0, sizeof(t));
    t.time_ms = a->step * 2u;
    t.mode = a->mode;
    t.flags = flags;
    t.platform_roll_cdeg = to_cdeg(a->motion[APP_IMU_PLATFORM][CTRL_ROLL].angle_deg);
    t.platform_pitch_cdeg = to_cdeg(a->motion[APP_IMU_PLATFORM][CTRL_PITCH].angle_deg);
    t.base_roll_cdeg = to_cdeg(a->motion[APP_IMU_BASE][CTRL_ROLL].angle_deg);
    t.base_pitch_cdeg = to_cdeg(a->motion[APP_IMU_BASE][CTRL_PITCH].angle_deg);
    t.ref_roll_cdeg = stabilizing ? to_cdeg(a->ref_deg[CTRL_ROLL]) : 0;
    t.ref_pitch_cdeg = stabilizing ? to_cdeg(a->ref_deg[CTRL_PITCH]) : 0;
    t.cmd_roll_cdeg = to_cdeg(a->output_deg[CTRL_ROLL]);
    t.cmd_pitch_cdeg = to_cdeg(a->output_deg[CTRL_PITCH]);
    t.loop_us = loop_us;
    {
        const bool madgwick_selected = a->filter_kind == PROTO_FILTER_MADGWICK;
        t.alt_platform_roll_cdeg = to_cdeg(madgwick_selected ? a->filter[APP_IMU_PLATFORM].roll_deg
                                                             : a->madgwick[APP_IMU_PLATFORM].roll_deg);
        t.alt_platform_pitch_cdeg = to_cdeg(madgwick_selected ? a->filter[APP_IMU_PLATFORM].pitch_deg
                                                              : a->madgwick[APP_IMU_PLATFORM].pitch_deg);
        if (madgwick_selected) {
            t.flags |= PROTO_FLAG_FILTER_MADGWICK;
        }
    }
    t.comp_cycles = a->comp_cycles;
    t.madgwick_cycles = a->madgwick_cycles;
    proto_telemetry_pack(&t, payload);
    queue_frame(a, PROTO_TYPE_TELEMETRY, payload, PROTO_TELEMETRY_SIZE);
}

void app_step(app_t *a, const app_imu_t imu[APP_IMU_COUNT], uint16_t loop_us, bool overrun,
              app_output_t *out)
{
    if (overrun) {
        a->pending_flags |= PROTO_FLAG_OVERRUN;
    }
    update_health(a, imu);

    if (a->mode == PROTO_MODE_CALIBRATING) {
        calibrate(a, imu);
    } else {
        update_estimates(a, imu);
    }
    update_shake(a);
    update_output(a);

    if (a->step % APP_TELEMETRY_DIVIDER == 0u) {
        queue_telemetry(a, loop_us, (uint8_t)(a->sticky_flags | a->pending_flags));
        a->pending_flags = 0u;
    }
    a->step++;

    out->roll_deg = a->output_deg[CTRL_ROLL];
    out->pitch_deg = a->output_deg[CTRL_PITCH];
    out->shake_deg = a->shake_deg;
}

uint8_t app_leds(const app_t *a)
{
    const bool blink = ((a->step / 125u) % 2u) == 0u; /* 2 Hz */

    switch (a->mode) {
    case PROTO_MODE_CALIBRATING:
        return blink ? APP_LED_BLUE : 0u;
    case PROTO_MODE_FAULT:
        return APP_LED_RED;
    case PROTO_MODE_PARK:
        return APP_LED_BLUE;
    case PROTO_MODE_FB:
    case PROTO_MODE_FB_FF: {
        const bool tracking = a->ref_deg[CTRL_ROLL] != 0.0f || a->ref_deg[CTRL_PITCH] != 0.0f;
        return tracking ? APP_LED_ORANGE : APP_LED_GREEN;
    }
    default:
        return 0u;
    }
}
