/* İki eksenli gimbal kontrolcüsü: PID geri besleme + gecikme telafili ileri besleme.
 * Konum kontrollü serva için platform açısı ≈ taban açısı + servo açısıdır, bu yüzden:
 *   u_ff = hedef - (taban_acisi + taban_hizi * lead)
 *   u_fb = PID(hedef - platform_acisi)
 *   u    = u_ff + u_fb  (FF kapalıyken yalnızca u_fb) */
#ifndef CONTROLLER_H
#define CONTROLLER_H

typedef enum {
    CTRL_OFF = 0, /* servolar ortada, stabilizasyon yok */
    CTRL_FB = 1,  /* yalnız geri besleme */
    CTRL_FB_FF = 2 /* geri + ileri besleme */
} ctrl_mode_t;

typedef struct {
    float kp;
    float ki;
    float kd;
    float lead_s;    /* ileri beslemenin telafi ettiği gecikme */
    float limit_deg; /* servo komutunun mekanik sınırı */
} ctrl_gains_t;

typedef struct {
    float angle_deg;
    float rate_dps;
} ctrl_motion_t;

typedef struct {
    ctrl_gains_t gains;
    float integral_deg[2];
} controller_t;

enum { CTRL_ROLL = 0, CTRL_PITCH = 1 };

void controller_init(controller_t *c, const ctrl_gains_t *gains);
void controller_reset(controller_t *c);

/* Bir eksen için servo açı komutunu (derece) döndürür. */
float controller_update(controller_t *c, int axis, ctrl_mode_t mode, float ref_deg,
                        ctrl_motion_t platform, ctrl_motion_t base, float dt_s);

/* Servo açısını PWM darbe genişliğine çevirir; 1000–2000 µs aralığında kırpar.
 * us_per_deg gerçek servoda ölçülerek ayarlanmalıdır. */
float servo_angle_to_us(float angle_deg, float center_us, float us_per_deg);

#endif
