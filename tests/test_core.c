#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../firmware/app/app.h"
#include "../firmware/core/byte_ring.h"
#include "../firmware/core/controller.h"
#include "../firmware/core/madgwick.h"
#include "../firmware/core/protocol.h"
#include "../firmware/core/tilt_filter.h"
#include "../sim/plant.h"

static int failures = 0;

#define CHECK(cond)                                                   \
    do {                                                              \
        if (!(cond)) {                                                \
            printf("BASARISIZ %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                               \
        }                                                             \
    } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

static const ctrl_gains_t GAINS = {1.0f, 8.0f, 0.0f, 0.065f, 45.0f};

static void test_crc(void)
{
    /* CRC-16/CCITT-FALSE için standart kontrol değeri */
    CHECK(proto_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
}

static int feed_all(proto_parser_t *p, const uint8_t *data, size_t n, proto_frame_t *last)
{
    int frames = 0;
    for (size_t i = 0; i < n; i++) {
        if (proto_parser_feed(p, data[i])) {
            frames++;
            *last = p->frame;
        }
    }
    return frames;
}

static void test_protocol(void)
{
    const uint8_t payload[3] = {0xAA, 0x55, 0x07}; /* veri içinde senkron deseni */
    uint8_t buf[PROTO_MAX_FRAME * 2 + 4];
    proto_parser_t p;
    proto_frame_t f;

    size_t n = proto_encode(PROTO_TYPE_COMMAND, 513, payload, 3, buf);
    CHECK(n == 3 + PROTO_OVERHEAD);

    proto_parser_init(&p);
    CHECK(feed_all(&p, buf, n, &f) == 1);
    CHECK(f.type == PROTO_TYPE_COMMAND && f.seq == 513 && f.length == 3);
    CHECK(memcmp(f.payload, payload, 3) == 0);

    /* Başta çöp ve yarım senkron varken yakalanır */
    uint8_t noisy[PROTO_MAX_FRAME + 4] = {0x01, 0xAA, 0xAA};
    memcpy(&noisy[3], buf, n);
    noisy[1] = 0x12;
    proto_parser_init(&p);
    CHECK(feed_all(&p, noisy, n + 3, &f) == 1);

    /* Bozuk bayt reddedilir ve sayılır; sonraki çerçeve kaybolmaz */
    size_t n2 = proto_encode(PROTO_TYPE_ACK, 7, payload, 3, &buf[n]);
    buf[7] ^= 0x40;
    proto_parser_init(&p);
    CHECK(feed_all(&p, buf, n + n2, &f) == 1);
    CHECK(f.seq == 7 && p.crc_errors == 1);

    /* Sınırı aşan uzunluk kabul edilmez */
    const uint8_t oversize[] = {0xAA, 0x55, 1, 0, 0, 200};
    proto_parser_init(&p);
    CHECK(feed_all(&p, oversize, sizeof(oversize), &f) == 0);
    CHECK(p.crc_errors == 1);
    CHECK(proto_encode(1, 0, payload, 200, buf) == 0);
}

static proto_frame_t command_frame(const uint8_t *payload, uint8_t length)
{
    proto_frame_t f;
    memset(&f, 0, sizeof(f));
    f.type = PROTO_TYPE_COMMAND;
    f.length = length;
    memcpy(f.payload, payload, length);
    return f;
}

static void test_commands(void)
{
    proto_command_t c;
    proto_frame_t f;

    const uint8_t mode[] = {PROTO_CMD_SET_MODE, PROTO_MODE_FB_FF};
    f = command_frame(mode, 2);
    CHECK(proto_command_parse(&f, &c) && c.mode == PROTO_MODE_FB_FF);

    const uint8_t bad_mode[] = {PROTO_CMD_SET_MODE, 4};
    f = command_frame(bad_mode, 2);
    CHECK(!proto_command_parse(&f, &c));

    /* -150 ve 200 cdeg */
    const uint8_t ref[] = {PROTO_CMD_SET_REF, 0x6A, 0xFF, 0xC8, 0x00};
    f = command_frame(ref, 5);
    CHECK(proto_command_parse(&f, &c));
    CHECK_NEAR(c.ref_roll_deg, -1.5, 1e-4);
    CHECK_NEAR(c.ref_pitch_deg, 2.0, 1e-4);

    /* Güvenlik sınırı: ±15 dereceyi aşan sarsıntı reddedilir (1501 cdeg) */
    const uint8_t shake_ok[] = {PROTO_CMD_SET_SHAKE, 0xDC, 0x05, 0x64, 0x00};
    const uint8_t shake_big[] = {PROTO_CMD_SET_SHAKE, 0xDD, 0x05, 0x64, 0x00};
    f = command_frame(shake_ok, 5);
    CHECK(proto_command_parse(&f, &c));
    CHECK_NEAR(c.shake_amp_deg, 15.0, 1e-4);
    f = command_frame(shake_big, 5);
    CHECK(!proto_command_parse(&f, &c));

    /* NaN ve negatif katsayı reddedilir */
    uint8_t gains[13] = {PROTO_CMD_SET_GAINS};
    const float values[3] = {1.0f, 2.0f, 0.5f};
    memcpy(&gains[1], values, sizeof(values));
    f = command_frame(gains, 13);
    CHECK(proto_command_parse(&f, &c));
    CHECK_NEAR(c.ki, 2.0, 1e-6);
    const float nan_value = NAN;
    memcpy(&gains[1], &nan_value, sizeof(nan_value));
    f = command_frame(gains, 13);
    CHECK(!proto_command_parse(&f, &c));
    const float negative = -1.0f;
    memcpy(&gains[1], &negative, sizeof(negative));
    f = command_frame(gains, 13);
    CHECK(!proto_command_parse(&f, &c));

    /* Eksik bayt, bilinmeyen kimlik, boş veri */
    f = command_frame(gains, 5);
    CHECK(!proto_command_parse(&f, &c));
    const uint8_t unknown[] = {99};
    f = command_frame(unknown, 1);
    CHECK(!proto_command_parse(&f, &c));
    f = command_frame(unknown, 0);
    CHECK(!proto_command_parse(&f, &c));

    uint8_t ack[PROTO_ACK_SIZE];
    proto_ack_pack(PROTO_CMD_SET_REF, PROTO_STATUS_REJECTED, 0x0201, ack);
    CHECK(ack[0] == PROTO_CMD_SET_REF && ack[1] == 1 && ack[2] == 0x01 && ack[3] == 0x02);
}

static void test_telemetry_layout(void)
{
    proto_telemetry_t t = {0};
    uint8_t out[PROTO_TELEMETRY_SIZE];
    t.time_ms = 0x01020304u;
    t.platform_roll_cdeg = -2;
    t.loop_us = 0x1234;
    proto_telemetry_pack(&t, out);
    CHECK(out[0] == 0x04 && out[3] == 0x01);
    CHECK(out[6] == 0xFE && out[7] == 0xFF);
    CHECK(out[22] == 0x34 && out[23] == 0x12);
}

static void test_filter(void)
{
    tilt_filter_t f;
    const float r = 20.0f * 3.14159265f / 180.0f;
    tilt_filter_init(&f, 0.5f);

    tilt_filter_update(&f, 0.0f, sinf(r), cosf(r), 0.0f, 0.0f, 0.002f);
    CHECK_NEAR(f.roll_deg, 20.0, 0.01); /* ilk örnekle başlar */
    CHECK_NEAR(f.pitch_deg, 0.0, 0.01);

    /* Jiroskop sapması sınırlı kalır (saf integral sonsuza gider) */
    for (int i = 0; i < 30000; i++) {
        tilt_filter_update(&f, 0.0f, sinf(r), cosf(r), 1.0f, 0.0f, 0.002f);
    }
    CHECK_NEAR(f.roll_deg, 20.5, 0.05);

    /* Ani ivmede ivmeölçer devre dışı, açı jiroskopla sürer */
    const float before = f.roll_deg;
    tilt_filter_update(&f, 0.0f, 0.0f, 3.0f, 0.0f, 0.0f, 0.002f);
    CHECK_NEAR(f.roll_deg, before, 1e-4);

    /* +pitch, -ax ile tanımlıdır */
    tilt_filter_init(&f, 0.5f);
    tilt_filter_update(&f, -sinf(r), 0.0f, cosf(r), 0.0f, 0.0f, 0.002f);
    CHECK_NEAR(f.pitch_deg, 20.0, 0.01);
}

static void test_madgwick(void)
{
    madgwick_t f;
    const float r = 20.0f * 3.14159265f / 180.0f;
    const float dt = 0.002f;

    /* İlk örnekle başlar; ivmeölçerle aynı açıyı verir, yerinde kalır */
    madgwick_init(&f, 0.1f);
    madgwick_update(&f, 0.0f, sinf(r), cosf(r), 0.0f, 0.0f, 0.0f, dt);
    CHECK(f.initialized);
    CHECK_NEAR(f.roll_deg, 20.0, 0.01);
    CHECK_NEAR(f.pitch_deg, 0.0, 0.01);
    for (int i = 0; i < 5000; i++) {
        madgwick_update(&f, 0.0f, sinf(r), cosf(r), 0.0f, 0.0f, 0.0f, dt);
    }
    CHECK_NEAR(f.roll_deg, 20.0, 0.05);

    /* Pitch işareti tamamlayıcı filtreyle aynı: +pitch, -ax */
    madgwick_init(&f, 0.1f);
    madgwick_update(&f, -sinf(r), 0.0f, cosf(r), 0.0f, 0.0f, 0.0f, dt);
    CHECK_NEAR(f.pitch_deg, 20.0, 0.01);

    /* Yanlış başlangıçtan gerçek açıya yakınsar */
    madgwick_init(&f, 0.3f);
    madgwick_update(&f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, dt);
    for (int i = 0; i < 2500; i++) {
        madgwick_update(&f, 0.0f, sinf(r), cosf(r), 0.0f, 0.0f, 0.0f, dt);
    }
    CHECK_NEAR(f.roll_deg, 20.0, 0.1);

    /* Jiroskop tek başına doğru yönde ve miktarda döndürür (ivme devre dışı: 3 g) */
    madgwick_init(&f, 0.1f);
    madgwick_update(&f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, dt);
    for (int i = 0; i < 500; i++) {
        madgwick_update(&f, 0.0f, 0.0f, 3.0f, 10.0f, 0.0f, 0.0f, dt);
    }
    CHECK_NEAR(f.roll_deg, 10.0, 0.05);
    madgwick_init(&f, 0.1f);
    madgwick_update(&f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, dt);
    for (int i = 0; i < 500; i++) {
        madgwick_update(&f, 0.0f, 0.0f, 3.0f, 0.0f, 10.0f, 0.0f, dt);
    }
    CHECK_NEAR(f.pitch_deg, 10.0, 0.05);

    /* Quaternion birim kalır; sıfır ivmede sayısal hata yok */
    for (int i = 0; i < 20000; i++) {
        madgwick_update(&f, 0.3f, -0.2f, 0.9f, 30.0f, -20.0f, 45.0f, dt);
    }
    madgwick_update(&f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, dt);
    CHECK_NEAR(f.q0 * f.q0 + f.q1 * f.q1 + f.q2 * f.q2 + f.q3 * f.q3, 1.0, 1e-4);
    CHECK(isfinite(f.roll_deg) && isfinite(f.pitch_deg));

    /* Hiç ivme gelmeden başlatılmaz */
    madgwick_init(&f, 0.1f);
    madgwick_update(&f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, dt);
    CHECK(!f.initialized);
}

static void test_controller(void)
{
    controller_t c;
    const ctrl_motion_t still = {0.0f, 0.0f};
    ctrl_motion_t tilted = {10.0f, 0.0f};
    controller_init(&c, &GAINS);

    /* Kapalıyken komut sıfır, integral temiz */
    CHECK(controller_update(&c, CTRL_ROLL, CTRL_OFF, 5.0f, tilted, tilted, 0.002f) == 0.0f);
    CHECK(c.integral_deg[CTRL_ROLL] == 0.0f);

    /* Yük pozitif eğikse düzeltme negatif olmalı */
    CHECK(controller_update(&c, CTRL_ROLL, CTRL_FB, 0.0f, tilted, still, 0.002f) < 0.0f);

    /* İleri besleme tabanı ters yönde karşılar, hızı lead kadar öne alır */
    controller_reset(&c);
    ctrl_motion_t moving = {10.0f, 100.0f};
    float u = controller_update(&c, CTRL_ROLL, CTRL_FB_FF, 0.0f, still, moving, 0.002f);
    CHECK_NEAR(u, -(10.0 + 100.0 * 0.065), 1e-3);

    /* Eksenler birbirini etkilemez */
    controller_reset(&c);
    controller_update(&c, CTRL_ROLL, CTRL_FB, 0.0f, tilted, still, 0.002f);
    CHECK(c.integral_deg[CTRL_PITCH] == 0.0f);

    /* Çıkış sınırlanır, integral doyumda şişmez */
    controller_reset(&c);
    ctrl_motion_t far_off = {500.0f, 0.0f};
    for (int i = 0; i < 5000; i++) {
        u = controller_update(&c, CTRL_ROLL, CTRL_FB, 0.0f, far_off, still, 0.002f);
    }
    CHECK(u == -GAINS.limit_deg);
    CHECK(fabsf(c.integral_deg[CTRL_ROLL]) <= GAINS.limit_deg + 1.0f);

    /* PWM dönüşümü merkez, yön ve kırpma */
    CHECK_NEAR(servo_angle_to_us(0.0f, 1500.0f, 11.11f), 1500.0, 1e-3);
    CHECK(servo_angle_to_us(10.0f, 1500.0f, 11.11f) > 1500.0f);
    CHECK(servo_angle_to_us(90.0f, 1500.0f, 20.0f) == 2000.0f);
    CHECK(servo_angle_to_us(-90.0f, 1500.0f, 20.0f) == 1000.0f);
}

static double closed_loop_rms(ctrl_mode_t mode)
{
    plant_params_t p = plant_default_params();
    sim_t s;
    double sum = 0.0;
    sim_init(&s, &p, &GAINS, 42u);
    for (int i = 0; i < 15000; i++) {
        sim_step(&s, mode, 0.0f, 0.0f);
        if (i >= 1500) {
            const double e = sim_true_platform_roll(&s);
            sum += e * e;
        }
    }
    return sqrt(sum / (15000 - 1500));
}

static void test_closed_loop(void)
{
    const double off = closed_loop_rms(CTRL_OFF);
    const double fb = closed_loop_rms(CTRL_FB);
    const double ff = closed_loop_rms(CTRL_FB_FF);
    CHECK_NEAR(off, 7.07, 0.05); /* 10 derecelik sinüsün RMS değeri */
    CHECK(fb < off);
    CHECK(ff < fb);

    /* Sallanma yokken hedefe oturur ve kararlı kalır */
    plant_params_t p = plant_default_params();
    sim_t s;
    p.shake_amp_deg = 0.0f;
    sim_init(&s, &p, &GAINS, 7u);
    for (int i = 0; i < 5000; i++) {
        sim_step(&s, CTRL_FB, 15.0f, -10.0f);
    }
    CHECK_NEAR(sim_true_platform_roll(&s), 15.0, 1.0);
    CHECK_NEAR(sim_true_platform_pitch(&s), -10.0, 1.0);
}

static app_imu_t level_imu(void)
{
    app_imu_t imu;
    memset(&imu, 0, sizeof(imu));
    imu.az_g = 1.0f;
    imu.valid = true;
    return imu;
}

static void app_run(app_t *a, const app_imu_t *platform, const app_imu_t *base, int steps, app_output_t *out)
{
    const app_imu_t imu[APP_IMU_COUNT] = {*platform, *base};
    for (int i = 0; i < steps; i++) {
        app_step(a, imu, 500u, false, out);
    }
}

static int send_cmd(app_t *a, const uint8_t *payload, uint8_t length, uint16_t seq)
{
    uint8_t frame[PROTO_MAX_FRAME];
    uint8_t buffer[BYTE_RING_SIZE];
    proto_parser_t parser;
    int status = -1;

    byte_ring_read(&a->tx, buffer, sizeof(buffer));
    const size_t n = proto_encode(PROTO_TYPE_COMMAND, seq, payload, length, frame);
    app_rx(a, frame, n);
    const size_t got = byte_ring_read(&a->tx, buffer, sizeof(buffer));
    proto_parser_init(&parser);
    for (size_t i = 0; i < got; i++) {
        if (proto_parser_feed(&parser, buffer[i]) && parser.frame.type == PROTO_TYPE_ACK) {
            CHECK(parser.frame.payload[2] == (seq & 0xFF));
            status = parser.frame.payload[1];
        }
    }
    return status;
}

static void app_ready(app_t *a, const ctrl_gains_t *g)
{
    const app_imu_t still = level_imu();
    app_output_t out;
    app_init(a, g, 0u);
    app_run(a, &still, &still, APP_CALIBRATION_STEPS, &out);
}

static app_t test_app;

static void test_app_calibration(void)
{
    app_t *a = &test_app;
    app_imu_t still = level_imu();
    app_output_t out;
    const uint8_t mode_ff[] = {PROTO_CMD_SET_MODE, PROTO_MODE_FB_FF};

    app_init(a, &GAINS, 0u);
    CHECK(a->mode == PROTO_MODE_CALIBRATING);
    CHECK(send_cmd(a, mode_ff, 2, 1) == PROTO_STATUS_REJECTED);

    /* Sapma ölçülür ve sonra çıkarılır: filtre sürüklenmez */
    still.gx_dps = 3.0f;
    still.gy_dps = -2.0f;
    app_run(a, &still, &still, APP_CALIBRATION_STEPS - 1, &out);
    CHECK(a->mode == PROTO_MODE_CALIBRATING);
    app_run(a, &still, &still, 1, &out);
    CHECK(a->mode == PROTO_MODE_PARK);
    CHECK_NEAR(a->gyro_bias_x[APP_IMU_PLATFORM], 3.0, 1e-3);
    CHECK_NEAR(a->gyro_bias_y[APP_IMU_BASE], -2.0, 1e-3);
    app_run(a, &still, &still, 5000, &out);
    CHECK_NEAR(a->filter[APP_IMU_BASE].roll_deg, 0.0, 0.01);
    CHECK_NEAR(a->motion[APP_IMU_BASE][CTRL_ROLL].rate_dps, 0.0, 1e-3);

    /* Kalibrasyonda hareket edilirse baştan başlar */
    app_imu_t moving = level_imu();
    moving.gx_dps = 50.0f;
    app_init(a, &GAINS, 0u);
    still = level_imu();
    app_run(a, &still, &still, APP_CALIBRATION_STEPS - 10, &out);
    app_run(a, &moving, &still, 1, &out);
    CHECK(a->calibration_count == 0);
    app_run(a, &still, &still, APP_CALIBRATION_STEPS - 1, &out);
    CHECK(a->mode == PROTO_MODE_CALIBRATING);
    app_run(a, &still, &still, 1, &out);
    CHECK(a->mode == PROTO_MODE_PARK);
}

static void test_app_fault(void)
{
    app_t *a = &test_app;
    const app_imu_t good = level_imu();
    app_imu_t bad = good;
    app_output_t out;
    const uint8_t mode_fb[] = {PROTO_CMD_SET_MODE, PROTO_MODE_FB};
    const uint8_t shake[] = {PROTO_CMD_SET_SHAKE, 0xE8, 0x03, 0x64, 0x00}; /* 10 derece, 1 Hz */

    bad.valid = false;
    app_ready(a, &GAINS);
    CHECK(send_cmd(a, shake, 5, 2) == PROTO_STATUS_OK);
    CHECK(send_cmd(a, mode_fb, 2, 3) == PROTO_STATUS_OK);
    app_run(a, &good, &good, 2000, &out);
    CHECK_NEAR(a->shake_amp_deg, 10.0, 0.01);

    /* Tek kayıp örnek arızaya yol açmaz */
    app_run(a, &bad, &good, APP_FAULT_MISSES - 1, &out);
    CHECK(a->mode == PROTO_MODE_FB);
    app_run(a, &good, &good, 1, &out);
    app_run(a, &bad, &good, APP_FAULT_MISSES - 1, &out);
    CHECK(a->mode == PROTO_MODE_FB);

    /* Üst üste kayıp güvenli moda geçirir; sarsıntı ve komutlar durur */
    app_run(a, &good, &bad, APP_FAULT_MISSES, &out);
    CHECK(a->mode == PROTO_MODE_FAULT);
    CHECK(a->sticky_flags & PROTO_FLAG_BASE_IMU);
    CHECK(!(a->sticky_flags & PROTO_FLAG_PLATFORM_IMU));
    CHECK(app_leds(a) == APP_LED_RED);
    CHECK(send_cmd(a, mode_fb, 2, 4) == PROTO_STATUS_REJECTED);
    app_button(a);
    CHECK(a->mode == PROTO_MODE_FAULT);
    app_run(a, &good, &bad, 3000, &out);
    CHECK_NEAR(out.shake_deg, 0.0, 1e-3);
    CHECK_NEAR(out.roll_deg, 0.0, 1e-3);

    /* İyileşince önceki moda değil PARK'a döner */
    app_run(a, &good, &good, APP_RECOVERY_STEPS - 1, &out);
    CHECK(a->mode == PROTO_MODE_FAULT);
    app_run(a, &good, &good, 1, &out);
    CHECK(a->mode == PROTO_MODE_PARK);
    CHECK(a->sticky_flags == 0);
}

static uint32_t fake_cycles_value;

static uint32_t fake_cycles(void)
{
    fake_cycles_value += 100u;
    return fake_cycles_value;
}

static void test_app_filter_selection(void)
{
    app_t *a = &test_app;
    const float r = 12.0f * 3.14159265f / 180.0f;
    app_imu_t tilted = level_imu();
    app_output_t out;
    uint8_t buffer[BYTE_RING_SIZE];
    const uint8_t use_madgwick[] = {PROTO_CMD_SET_FILTER, PROTO_FILTER_MADGWICK};
    const uint8_t use_comp[] = {PROTO_CMD_SET_FILTER, PROTO_FILTER_COMPLEMENTARY};
    const uint8_t bad_filter[] = {PROTO_CMD_SET_FILTER, 2};

    tilted.ay_g = sinf(r);
    tilted.az_g = cosf(r);
    app_ready(a, &GAINS);
    app_set_cycle_counter(a, fake_cycles);
    CHECK(a->filter_kind == PROTO_FILTER_COMPLEMENTARY);
    CHECK(send_cmd(a, bad_filter, 2, 1) == PROTO_STATUS_REJECTED);

    /* İkisi de çalışır, aynı açıyı bulur; geçişte kestirim sıçramaz */
    app_run(a, &tilted, &tilted, 5000, &out);
    CHECK_NEAR(a->motion[APP_IMU_PLATFORM][CTRL_ROLL].angle_deg, 12.0, 0.05);
    const float before = a->motion[APP_IMU_PLATFORM][CTRL_ROLL].angle_deg;
    CHECK(send_cmd(a, use_madgwick, 2, 2) == PROTO_STATUS_OK);
    app_run(a, &tilted, &tilted, 1, &out);
    CHECK_NEAR(a->motion[APP_IMU_PLATFORM][CTRL_ROLL].angle_deg, before, 0.1);

    /* Telemetri bayrağı, diğer filtrenin açısı ve ölçülen süre */
    byte_ring_read(&a->tx, buffer, sizeof(buffer));
    app_run(a, &tilted, &tilted, 2, &out);
    CHECK(byte_ring_read(&a->tx, buffer, sizeof(buffer)) > 0);
    const uint8_t *payload = &buffer[6];
    CHECK(payload[5] & PROTO_FLAG_FILTER_MADGWICK);
    CHECK_NEAR((int16_t)(payload[24] | (payload[25] << 8)) / 100.0, 12.0, 0.1);
    CHECK((payload[28] | (payload[29] << 8)) == 100);
    CHECK((payload[30] | (payload[31] << 8)) == 100);

    /* Seçim kontrol açısını gerçekten değiştirir: ivme bozuluyorsa filtreler ayrışır */
    CHECK(send_cmd(a, use_comp, 2, 3) == PROTO_STATUS_OK);
    app_run(a, &tilted, &tilted, 1, &out);
    CHECK(a->motion[APP_IMU_PLATFORM][CTRL_ROLL].angle_deg == a->filter[APP_IMU_PLATFORM].roll_deg);
    CHECK(send_cmd(a, use_madgwick, 2, 4) == PROTO_STATUS_OK);
    app_run(a, &tilted, &tilted, 1, &out);
    CHECK(a->motion[APP_IMU_PLATFORM][CTRL_ROLL].angle_deg == a->madgwick[APP_IMU_PLATFORM].roll_deg);
    CHECK(a->motion[APP_IMU_BASE][CTRL_ROLL].angle_deg == a->madgwick[APP_IMU_BASE].roll_deg);
}

static void test_app_shake_and_output(void)
{
    app_t *a = &test_app;
    const app_imu_t still = level_imu();
    app_imu_t tilted = still;
    app_output_t out;
    const uint8_t shake[] = {PROTO_CMD_SET_SHAKE, 0xE8, 0x03, 0x32, 0x00}; /* 10 derece, 0,5 Hz */
    const uint8_t mode_off[] = {PROTO_CMD_SET_MODE, PROTO_MODE_OFF};
    const uint8_t mode_park[] = {PROTO_CMD_SET_MODE, PROTO_MODE_PARK};
    const uint8_t mode_fb[] = {PROTO_CMD_SET_MODE, PROTO_MODE_FB};

    app_ready(a, &GAINS);
    CHECK_NEAR(a->shake_target_deg, 0.0, 1e-6); /* komut gelmeden sarsıntı başlamaz */
    app_run(a, &still, &still, 1000, &out);
    CHECK(out.shake_deg == 0.0f);

    /* PARK'tayken ayar yapılır ama tablo hareket etmez */
    CHECK(send_cmd(a, shake, 5, 1) == PROTO_STATUS_OK);
    app_run(a, &still, &still, 1000, &out);
    CHECK(out.shake_deg == 0.0f);

    /* Genlik sıçramaz: adım başına değişim sinüsün doğal eğimini (0,063 derece) aşmaz */
    CHECK(send_cmd(a, mode_off, 2, 2) == PROTO_STATUS_OK);
    float previous = 0.0f, peak = 0.0f, largest_step = 0.0f;
    for (int i = 0; i < 10000; i++) {
        app_run(a, &still, &still, 1, &out);
        largest_step = fmaxf(largest_step, fabsf(out.shake_deg - previous));
        peak = fmaxf(peak, fabsf(out.shake_deg));
        previous = out.shake_deg;
    }
    CHECK_NEAR(peak, 10.0, 0.05);
    CHECK(largest_step < 0.07f);

    /* Yük eğikse FB düzeltir; PARK'a geçince servo sıçramadan ortaya döner */
    CHECK(send_cmd(a, mode_fb, 2, 3) == PROTO_STATUS_OK);
    const float r = 15.0f * 3.14159265f / 180.0f;
    tilted.ay_g = sinf(r);
    tilted.az_g = cosf(r);
    app_run(a, &tilted, &still, 500, &out);
    CHECK(out.roll_deg < -10.0f);
    const float before = out.roll_deg;
    CHECK(send_cmd(a, mode_park, 2, 4) == PROTO_STATUS_OK);
    app_run(a, &tilted, &still, 1, &out);
    CHECK(fabsf(out.roll_deg - before) < 0.5f);
    app_run(a, &tilted, &still, 2000, &out);
    CHECK(out.roll_deg == 0.0f);
    CHECK(out.shake_deg == 0.0f);
    CHECK(app_leds(a) == APP_LED_BLUE);
}

static void test_app_button_and_telemetry(void)
{
    app_t *a = &test_app;
    const app_imu_t still = level_imu();
    app_output_t out;
    uint8_t buffer[BYTE_RING_SIZE];
    proto_parser_t parser;

    app_ready(a, &GAINS);
    app_button(a);
    CHECK(a->mode == PROTO_MODE_FB);
    CHECK(app_leds(a) == APP_LED_GREEN);
    app_button(a);
    CHECK(a->mode == PROTO_MODE_FB_FF);
    app_button(a);
    CHECK(a->mode == PROTO_MODE_OFF);
    CHECK(app_leds(a) == 0);
    app_button(a);
    CHECK(a->mode == PROTO_MODE_PARK);

    /* Takip modunda turuncu */
    const uint8_t ref[] = {PROTO_CMD_SET_REF, 0x6A, 0xFF, 0x00, 0x00};
    app_button(a);
    CHECK(send_cmd(a, ref, 5, 7) == PROTO_STATUS_OK);
    CHECK(app_leds(a) == APP_LED_ORANGE);

    /* Telemetri her iki adımda bir; döngü süresi ve mod taşınır */
    byte_ring_read(&a->tx, buffer, sizeof(buffer));
    app_run(a, &still, &still, 20, &out);
    const size_t got = byte_ring_read(&a->tx, buffer, sizeof(buffer));
    proto_parser_init(&parser);
    int frames = 0;
    for (size_t i = 0; i < got; i++) {
        if (proto_parser_feed(&parser, buffer[i])) {
            frames++;
            CHECK(parser.frame.type == PROTO_TYPE_TELEMETRY);
            CHECK(parser.frame.payload[4] == PROTO_MODE_FB);
            CHECK(parser.frame.payload[22] == (500 & 0xFF));
        }
    }
    CHECK(frames == 10);

    /* Kuyruk dolarsa kart takılmaz, atılan çerçeve sayılır, sıra no ilerler */
    const uint16_t seq_before = a->tx_seq;
    app_run(a, &still, &still, 400, &out);
    CHECK(a->tx_dropped > 0);
    CHECK(a->tx_seq == (uint16_t)(seq_before + 200));

    /* Açılış bayrağı (ör. watchdog) telemetride kalır */
    app_init(a, &GAINS, PROTO_FLAG_WATCHDOG_RESET);
    app_run(a, &still, &still, 1, &out);
    CHECK(byte_ring_read(&a->tx, buffer, sizeof(buffer)) > 0);
    CHECK(buffer[6 + 5] == PROTO_FLAG_WATCHDOG_RESET);
    const app_imu_t imu[APP_IMU_COUNT] = {still, still};
    /* Telemetrisiz adımda oluşan döngü aşımı kaybolmaz, sonraki pakette bildirilir */
    app_step(a, imu, 0u, true, &out);
    app_step(a, imu, 0u, false, &out);
    CHECK(byte_ring_read(&a->tx, buffer, sizeof(buffer)) > 0);
    CHECK(buffer[6 + 5] == (PROTO_FLAG_WATCHDOG_RESET | PROTO_FLAG_OVERRUN));
    app_step(a, imu, 0u, false, &out);
    app_step(a, imu, 0u, false, &out);
    CHECK(byte_ring_read(&a->tx, buffer, sizeof(buffer)) > 0);
    CHECK(buffer[6 + 5] == PROTO_FLAG_WATCHDOG_RESET);
}

static void test_byte_ring(void)
{
    static byte_ring_t r;
    uint8_t in[BYTE_RING_SIZE + 1];
    uint8_t out[BYTE_RING_SIZE + 1];

    for (size_t i = 0; i < sizeof(in); i++) {
        in[i] = (uint8_t)i;
    }
    byte_ring_init(&r);
    CHECK(byte_ring_write(&r, in, BYTE_RING_SIZE + 1) == 0); /* yarım yazmaz */
    /* Sayaç taşması ve kuyruk sonu sarması boyunca veri bozulmaz */
    for (int cycle = 0; cycle < 70000; cycle++) {
        CHECK(byte_ring_write(&r, in, 300) == 300);
        CHECK(byte_ring_read(&r, out, 300) == 300);
        if (memcmp(in, out, 300) != 0) {
            failures++;
            break;
        }
    }
    CHECK(byte_ring_write(&r, in, BYTE_RING_SIZE) == BYTE_RING_SIZE);
    CHECK(byte_ring_write(&r, in, 1) == 0);
    CHECK(byte_ring_read(&r, out, 5) == 5);
    CHECK(byte_ring_free(&r) == 5);
}

int main(void)
{
    test_crc();
    test_protocol();
    test_commands();
    test_telemetry_layout();
    test_filter();
    test_madgwick();
    test_controller();
    test_closed_loop();
    test_byte_ring();
    test_app_calibration();
    test_app_fault();
    test_app_filter_selection();
    test_app_shake_and_output();
    test_app_button_and_telemetry();
    if (failures) {
        printf("%d kontrol BASARISIZ\n", failures);
        return 1;
    }
    printf("Tum testler gecti\n");
    return 0;
}
