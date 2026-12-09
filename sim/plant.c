#include "plant.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265f
#define DEG_TO_RAD (PI_F / 180.0f)

static float uniform(sim_t *s)
{
    /* xorshift32: testlerin her çalıştırmada aynı sonucu vermesi için */
    uint32_t x = s->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s->rng = x;
    return (float)x / 4294967296.0f;
}

static float noise(sim_t *s, float sigma)
{
    const float u1 = uniform(s) + 1e-7f;
    const float u2 = uniform(s);
    return sigma * sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI_F * u2);
}

static void servo_step(servo_model_t *m, const plant_params_t *p, float dt)
{
    float target = m->held_cmd_deg * p->gain;
    if (fabsf(target - m->pos_deg) < p->deadband_deg) {
        target = m->pos_deg;
    }
    float rate = (target - m->pos_deg) / p->tau_s;
    if (rate > p->rate_dps) {
        rate = p->rate_dps;
    } else if (rate < -p->rate_dps) {
        rate = -p->rate_dps;
    }
    m->rate_dps = rate;
    m->pos_deg += rate * dt;
}

/* Verilen açı ve hızı ölçen ideal olmayan bir IMU okuması üretip filtreyi günceller. */
void plant_imu_sample(sim_t *s, float roll_deg, float roll_rate_dps, float roll_acc_dps2,
                      float pitch_deg, float pitch_rate_dps, app_imu_t *out)
{
    const plant_params_t *p = &s->params;
    const float r = roll_deg * DEG_TO_RAD;
    const float th = pitch_deg * DEG_TO_RAD;
    /* Teğetsel ivme: IMU eksene uzaksa ivmeölçer sadece yerçekimini görmez. */
    const float tangential_g = p->lever_arm_m * roll_acc_dps2 * DEG_TO_RAD / 9.81f;

    const float ax = -sinf(th) * cosf(r) + noise(s, p->accel_noise_g);
    const float ay = sinf(r) + tangential_g + noise(s, p->accel_noise_g);
    const float az = cosf(r) * cosf(th) + noise(s, p->accel_noise_g);
    const float gx = roll_rate_dps * cosf(th) + p->gyro_bias_dps + noise(s, p->gyro_noise_dps);
    const float gy = pitch_rate_dps - p->gyro_bias_dps + noise(s, p->gyro_noise_dps);
    const float gz = roll_rate_dps * sinf(th) + 0.5f * p->gyro_bias_dps + noise(s, p->gyro_noise_dps);

    out->ax_g = ax;
    out->ay_g = ay;
    out->az_g = az;
    out->gx_dps = gx;
    out->gy_dps = gy;
    out->gz_dps = gz;
    out->valid = true;
}

static void imu_measure(sim_t *s, tilt_filter_t *f, float roll_deg, float roll_rate_dps,
                        float roll_acc_dps2, float pitch_deg, float pitch_rate_dps,
                        ctrl_motion_t out[2], float dt)
{
    app_imu_t sample;
    plant_imu_sample(s, roll_deg, roll_rate_dps, roll_acc_dps2, pitch_deg, pitch_rate_dps, &sample);
    const float gx = sample.gx_dps;
    const float gy = sample.gy_dps;
    tilt_filter_update(f, sample.ax_g, sample.ay_g, sample.az_g, gx, gy, dt);
    out[CTRL_ROLL].angle_deg = f->roll_deg;
    out[CTRL_ROLL].rate_dps = gx;
    out[CTRL_PITCH].angle_deg = f->pitch_deg;
    out[CTRL_PITCH].rate_dps = gy;
}

plant_params_t plant_default_params(void)
{
    plant_params_t p;
    p.tau_s = 0.05f;
    p.rate_dps = 600.0f;
    p.gain = 0.97f;
    p.deadband_deg = 0.5f;
    p.gyro_noise_dps = 0.15f;
    p.gyro_bias_dps = 0.05f;
    p.accel_noise_g = 0.01f;
    p.shake_amp_deg = 10.0f;
    p.shake_freq_hz = 1.0f;
    p.lever_arm_m = 0.03f;
    return p;
}

void sim_init(sim_t *s, const plant_params_t *params, const ctrl_gains_t *gains, uint32_t seed)
{
    memset(s, 0, sizeof(*s));
    s->params = *params;
    s->rng = seed ? seed : 1u;
    tilt_filter_init(&s->filter_platform, 0.5f);
    tilt_filter_init(&s->filter_base, 0.5f);
    controller_init(&s->ctrl, gains);
}

void sim_step(sim_t *s, ctrl_mode_t mode, float ref_roll_deg, float ref_pitch_deg)
{
    const plant_params_t *p = &s->params;
    const float dt = SIM_DT_S;
    const float w = 2.0f * PI_F * p->shake_freq_hz;

    s->phase_rad += w * dt;
    if (s->phase_rad > 2.0f * PI_F) {
        s->phase_rad -= 2.0f * PI_F;
    }
    s->base_angle_deg = p->shake_amp_deg * sinf(s->phase_rad);
    s->base_rate_dps = p->shake_amp_deg * w * cosf(s->phase_rad);
    const float base_acc = -p->shake_amp_deg * w * w * sinf(s->phase_rad);

    servo_step(&s->servo[CTRL_ROLL], p, dt);
    servo_step(&s->servo[CTRL_PITCH], p, dt);

    const float plat_rate = s->base_rate_dps + s->servo[CTRL_ROLL].rate_dps;
    const float plat_acc = base_acc + (s->servo[CTRL_ROLL].rate_dps - s->prev_rel_rate_dps) / dt;
    s->prev_rel_rate_dps = s->servo[CTRL_ROLL].rate_dps;

    imu_measure(s, &s->filter_base, s->base_angle_deg, s->base_rate_dps, base_acc, 0.0f, 0.0f,
                s->est_base, dt);
    imu_measure(s, &s->filter_platform, sim_true_platform_roll(s), plat_rate, plat_acc,
                sim_true_platform_pitch(s), s->servo[CTRL_PITCH].rate_dps, s->est_platform, dt);

    s->cmd_deg[CTRL_ROLL] = controller_update(&s->ctrl, CTRL_ROLL, mode, ref_roll_deg,
                                              s->est_platform[CTRL_ROLL], s->est_base[CTRL_ROLL], dt);
    s->cmd_deg[CTRL_PITCH] = controller_update(&s->ctrl, CTRL_PITCH, mode, ref_pitch_deg,
                                               s->est_platform[CTRL_PITCH], s->est_base[CTRL_PITCH], dt);

    s->step++;
    if (s->step % SIM_SERVO_DIVIDER == 0) {
        s->servo[CTRL_ROLL].held_cmd_deg = s->cmd_deg[CTRL_ROLL];
        s->servo[CTRL_PITCH].held_cmd_deg = s->cmd_deg[CTRL_PITCH];
    }
}

void plant_advance(sim_t *s, float cmd_roll_deg, float cmd_pitch_deg, float cmd_shake_deg,
                   app_imu_t imu[APP_IMU_COUNT])
{
    const plant_params_t *p = &s->params;
    const float dt = SIM_DT_S;

    s->step++;
    if (s->step % SIM_SERVO_DIVIDER == 0) {
        s->servo[CTRL_ROLL].held_cmd_deg = cmd_roll_deg;
        s->servo[CTRL_PITCH].held_cmd_deg = cmd_pitch_deg;
        s->shake_servo.held_cmd_deg = cmd_shake_deg;
    }
    servo_step(&s->servo[CTRL_ROLL], p, dt);
    servo_step(&s->servo[CTRL_PITCH], p, dt);
    servo_step(&s->shake_servo, p, dt);

    s->base_angle_deg = s->shake_servo.pos_deg;
    s->base_rate_dps = s->shake_servo.rate_dps;
    const float base_acc = (s->base_rate_dps - s->prev_base_rate_dps) / dt;
    s->prev_base_rate_dps = s->base_rate_dps;

    const float plat_rate = s->base_rate_dps + s->servo[CTRL_ROLL].rate_dps;
    const float plat_acc = base_acc + (s->servo[CTRL_ROLL].rate_dps - s->prev_rel_rate_dps) / dt;
    s->prev_rel_rate_dps = s->servo[CTRL_ROLL].rate_dps;

    plant_imu_sample(s, sim_true_platform_roll(s), plat_rate, plat_acc, sim_true_platform_pitch(s),
               s->servo[CTRL_PITCH].rate_dps, &imu[APP_IMU_PLATFORM]);
    plant_imu_sample(s, s->base_angle_deg, s->base_rate_dps, base_acc, 0.0f, 0.0f, &imu[APP_IMU_BASE]);
}

float sim_true_platform_roll(const sim_t *s)
{
    return s->base_angle_deg + s->servo[CTRL_ROLL].pos_deg;
}

float sim_true_platform_pitch(const sim_t *s)
{
    return s->servo[CTRL_PITCH].pos_deg;
}
