/* STM32 <-> Raspberry Pi paket protokolü.
 * Çerçeve: 0xAA 0x55 | tip (1) | sıra no (2, LE) | uzunluk (1) | veri | CRC-16 (2, LE)
 * CRC-16/CCITT-FALSE; tip alanından verinin sonuna kadar hesaplanır. */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTO_SYNC0 0xAAu
#define PROTO_SYNC1 0x55u
#define PROTO_MAX_PAYLOAD 64u
#define PROTO_OVERHEAD 8u
#define PROTO_MAX_FRAME (PROTO_MAX_PAYLOAD + PROTO_OVERHEAD)
#define PROTO_TELEMETRY_SIZE 32u
#define PROTO_ACK_SIZE 4u

typedef enum {
    PROTO_TYPE_TELEMETRY = 1,
    PROTO_TYPE_COMMAND = 2,
    PROTO_TYPE_ACK = 3,
    PROTO_TYPE_ERROR = 4
} proto_type_t;

/* Komut verisi: ilk bayt komut kimliği, ardından argümanlar (LE). */
typedef enum {
    PROTO_CMD_SET_MODE = 1,  /* u8 mod */
    PROTO_CMD_SET_GAINS = 2, /* f32 kp, ki, kd */
    PROTO_CMD_SET_LEAD = 3,  /* f32 saniye */
    PROTO_CMD_SET_REF = 4,   /* i16 roll, pitch (0,01 derece) */
    PROTO_CMD_SET_SHAKE = 5, /* u16 genlik (0,01 derece), u16 frekans (0,01 Hz) */
    PROTO_CMD_SET_FILTER = 6 /* u8 filtre */
} proto_command_id_t;

typedef enum {
    PROTO_MODE_OFF = 0,
    PROTO_MODE_FB = 1,
    PROTO_MODE_FB_FF = 2,
    PROTO_MODE_PARK = 3,
    PROTO_MODE_CALIBRATING = 4, /* komutla seçilemez */
    PROTO_MODE_FAULT = 5        /* komutla seçilemez */
} proto_mode_t;

enum {
    PROTO_FLAG_PLATFORM_IMU = 1u << 0,
    PROTO_FLAG_BASE_IMU = 1u << 1,
    PROTO_FLAG_OVERRUN = 1u << 2,
    PROTO_FLAG_WATCHDOG_RESET = 1u << 3,
    PROTO_FLAG_FILTER_MADGWICK = 1u << 4 /* kontrol Madgwick'i kullanıyor */
};

typedef enum { PROTO_FILTER_COMPLEMENTARY = 0, PROTO_FILTER_MADGWICK = 1 } proto_filter_t;

typedef enum { PROTO_STATUS_OK = 0, PROTO_STATUS_REJECTED = 1 } proto_status_t;

/* Sınırlar güvenlik içindir: geçersiz komut donanıma ulaşmadan reddedilir. */
#define PROTO_MAX_SHAKE_AMP_DEG 15.0f
#define PROTO_MAX_SHAKE_FREQ_HZ 5.0f
#define PROTO_MAX_REF_DEG 30.0f
#define PROTO_MAX_GAIN 1000.0f
#define PROTO_MAX_LEAD_S 0.5f

typedef struct {
    uint8_t id;
    uint8_t mode;
    uint8_t filter;
    float kp;
    float ki;
    float kd;
    float lead_s;
    float ref_roll_deg;
    float ref_pitch_deg;
    float shake_amp_deg;
    float shake_freq_hz;
} proto_command_t;

typedef struct {
    uint8_t type;
    uint16_t seq;
    uint8_t length;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

typedef struct {
    uint8_t state;
    uint8_t index;
    uint16_t crc_rx;
    uint16_t crc_calc;
    uint32_t crc_errors;
    proto_frame_t frame;
} proto_parser_t;

/* Açılar 0,01 derece çözünürlükte. */
typedef struct {
    uint32_t time_ms;
    uint8_t mode;
    uint8_t flags;
    int16_t platform_roll_cdeg;
    int16_t platform_pitch_cdeg;
    int16_t base_roll_cdeg;
    int16_t base_pitch_cdeg;
    int16_t ref_roll_cdeg;
    int16_t ref_pitch_cdeg;
    int16_t cmd_roll_cdeg;
    int16_t cmd_pitch_cdeg;
    uint16_t loop_us;
    int16_t alt_platform_roll_cdeg;  /* seçili olmayan filtrenin kestirimi */
    int16_t alt_platform_pitch_cdeg;
    uint16_t comp_cycles;     /* filtre başına işlemci çevrimi; ölçülmediyse 0 */
    uint16_t madgwick_cycles;
} proto_telemetry_t;

uint16_t proto_crc16(const uint8_t *data, size_t length);

/* Çerçeveyi out'a yazar, yazılan bayt sayısını döndürür; hatalı girdide 0.
 * out en az PROTO_MAX_FRAME bayt olmalıdır. */
size_t proto_encode(uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t length,
                    uint8_t *out);

void proto_parser_init(proto_parser_t *p);

/* Bir bayt işler; geçerli çerçeve tamamlandığında 1 döndürür (p->frame). */
int proto_parser_feed(proto_parser_t *p, uint8_t byte);

void proto_telemetry_pack(const proto_telemetry_t *t, uint8_t out[PROTO_TELEMETRY_SIZE]);

/* Komutu çözer ve aralığını denetler; geçersizse false döndürür. */
bool proto_command_parse(const proto_frame_t *frame, proto_command_t *out);

void proto_ack_pack(uint8_t command_id, uint8_t status, uint16_t command_seq,
                    uint8_t out[PROTO_ACK_SIZE]);

#endif
