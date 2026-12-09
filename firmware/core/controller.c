#include "controller.h"

static float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    return v > hi ? hi : v;
}

void controller_init(controller_t *c, const ctrl_gains_t *gains)
{
    c->gains = *gains;
    controller_reset(c);
}

void controller_reset(controller_t *c)
{
    c->integral_deg[CTRL_ROLL] = 0.0f;
    c->integral_deg[CTRL_PITCH] = 0.0f;
}

float controller_update(controller_t *c, int axis, ctrl_mode_t mode, float ref_deg,
                        ctrl_motion_t platform, ctrl_motion_t base, float dt_s)
{
    const ctrl_gains_t *g = &c->gains;

    if (mode == CTRL_OFF) {
        c->integral_deg[axis] = 0.0f;
        return 0.0f;
    }

    const float error = ref_deg - platform.angle_deg;
    /* Türev için gürültülü farkı değil, doğrudan jiroskobu kullan. */
    float output = g->kp * error - g->kd * platform.rate_dps;
    if (mode == CTRL_FB_FF) {
        output += ref_deg - (base.angle_deg + base.rate_dps * g->lead_s);
    }

    /* Anti-windup: integral yalnızca çıkış doymuyorsa büyür. */
    const float candidate = c->integral_deg[axis] + g->ki * error * dt_s;
    const float unsaturated = output + candidate;
    if (unsaturated > -g->limit_deg && unsaturated < g->limit_deg) {
        c->integral_deg[axis] = candidate;
    }

    return clampf(output + c->integral_deg[axis], -g->limit_deg, g->limit_deg);
}

float servo_angle_to_us(float angle_deg, float center_us, float us_per_deg)
{
    return clampf(center_us + angle_deg * us_per_deg, 1000.0f, 2000.0f);
}
