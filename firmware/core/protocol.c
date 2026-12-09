#include "protocol.h"

#include <math.h>
#include <string.h>

enum {
    ST_SYNC0,
    ST_SYNC1,
    ST_TYPE,
    ST_SEQ_LO,
    ST_SEQ_HI,
    ST_LENGTH,
    ST_PAYLOAD,
    ST_CRC_LO,
    ST_CRC_HI
};

static uint16_t crc16_step(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)(byte << 8);
    for (int bit = 0; bit < 8; bit++) {
        crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint16_t proto_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < length; i++) {
        crc = crc16_step(crc, data[i]);
    }
    return crc;
}

size_t proto_encode(uint8_t type, uint16_t seq, const uint8_t *payload, uint8_t length,
                    uint8_t *out)
{
    if (length > PROTO_MAX_PAYLOAD) {
        return 0;
    }
    out[0] = PROTO_SYNC0;
    out[1] = PROTO_SYNC1;
    out[2] = type;
    out[3] = (uint8_t)(seq & 0xFFu);
    out[4] = (uint8_t)(seq >> 8);
    out[5] = length;
    if (length > 0) {
        memcpy(&out[6], payload, length);
    }
    const uint16_t crc = proto_crc16(&out[2], (size_t)length + 4u);
    out[6 + length] = (uint8_t)(crc & 0xFFu);
    out[7 + length] = (uint8_t)(crc >> 8);
    return (size_t)length + PROTO_OVERHEAD;
}

void proto_parser_init(proto_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = ST_SYNC0;
}

int proto_parser_feed(proto_parser_t *p, uint8_t byte)
{
    switch (p->state) {
    case ST_SYNC0:
        if (byte == PROTO_SYNC0) {
            p->state = ST_SYNC1;
        }
        break;
    case ST_SYNC1:
        if (byte == PROTO_SYNC1) {
            p->state = ST_TYPE;
            p->crc_calc = 0xFFFFu;
        } else if (byte != PROTO_SYNC0) {
            p->state = ST_SYNC0;
        }
        break;
    case ST_TYPE:
        p->frame.type = byte;
        p->crc_calc = crc16_step(p->crc_calc, byte);
        p->state = ST_SEQ_LO;
        break;
    case ST_SEQ_LO:
        p->frame.seq = byte;
        p->crc_calc = crc16_step(p->crc_calc, byte);
        p->state = ST_SEQ_HI;
        break;
    case ST_SEQ_HI:
        p->frame.seq |= (uint16_t)(byte << 8);
        p->crc_calc = crc16_step(p->crc_calc, byte);
        p->state = ST_LENGTH;
        break;
    case ST_LENGTH:
        if (byte > PROTO_MAX_PAYLOAD) {
            p->crc_errors++;
            p->state = ST_SYNC0;
            break;
        }
        p->frame.length = byte;
        p->crc_calc = crc16_step(p->crc_calc, byte);
        p->index = 0;
        p->state = byte > 0 ? ST_PAYLOAD : ST_CRC_LO;
        break;
    case ST_PAYLOAD:
        p->frame.payload[p->index++] = byte;
        p->crc_calc = crc16_step(p->crc_calc, byte);
        if (p->index == p->frame.length) {
            p->state = ST_CRC_LO;
        }
        break;
    case ST_CRC_LO:
        p->crc_rx = byte;
        p->state = ST_CRC_HI;
        break;
    case ST_CRC_HI:
        p->crc_rx |= (uint16_t)(byte << 8);
        p->state = ST_SYNC0;
        if (p->crc_rx == p->crc_calc) {
            return 1;
        }
        p->crc_errors++;
        break;
    default:
        p->state = ST_SYNC0;
        break;
    }
    return 0;
}

static void put_u16(uint8_t *out, uint16_t v)
{
    out[0] = (uint8_t)(v & 0xFFu);
    out[1] = (uint8_t)(v >> 8);
}

void proto_telemetry_pack(const proto_telemetry_t *t, uint8_t out[PROTO_TELEMETRY_SIZE])
{
    out[0] = (uint8_t)(t->time_ms & 0xFFu);
    out[1] = (uint8_t)((t->time_ms >> 8) & 0xFFu);
    out[2] = (uint8_t)((t->time_ms >> 16) & 0xFFu);
    out[3] = (uint8_t)(t->time_ms >> 24);
    out[4] = t->mode;
    out[5] = t->flags;
    put_u16(&out[6], (uint16_t)t->platform_roll_cdeg);
    put_u16(&out[8], (uint16_t)t->platform_pitch_cdeg);
    put_u16(&out[10], (uint16_t)t->base_roll_cdeg);
    put_u16(&out[12], (uint16_t)t->base_pitch_cdeg);
    put_u16(&out[14], (uint16_t)t->ref_roll_cdeg);
    put_u16(&out[16], (uint16_t)t->ref_pitch_cdeg);
    put_u16(&out[18], (uint16_t)t->cmd_roll_cdeg);
    put_u16(&out[20], (uint16_t)t->cmd_pitch_cdeg);
    put_u16(&out[22], t->loop_us);
    put_u16(&out[24], (uint16_t)t->alt_platform_roll_cdeg);
    put_u16(&out[26], (uint16_t)t->alt_platform_pitch_cdeg);
    put_u16(&out[28], t->comp_cycles);
    put_u16(&out[30], t->madgwick_cycles);
}

static float get_f32(const uint8_t *in)
{
    float v;
    memcpy(&v, in, sizeof(v));
    return v;
}

static uint16_t get_u16(const uint8_t *in)
{
    return (uint16_t)(in[0] | ((uint16_t)in[1] << 8));
}

static bool in_range(float v, float lo, float hi)
{
    return isfinite(v) && v >= lo && v <= hi;
}

bool proto_command_parse(const proto_frame_t *frame, proto_command_t *out)
{
    const uint8_t *arg = &frame->payload[1];
    const uint8_t arg_length = frame->length > 0 ? (uint8_t)(frame->length - 1u) : 0u;

    if (frame->type != PROTO_TYPE_COMMAND || frame->length == 0) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->id = frame->payload[0];

    switch (out->id) {
    case PROTO_CMD_SET_MODE:
        out->mode = arg[0];
        return arg_length == 1u && out->mode <= PROTO_MODE_PARK;
    case PROTO_CMD_SET_FILTER:
        out->filter = arg[0];
        return arg_length == 1u && out->filter <= PROTO_FILTER_MADGWICK;
    case PROTO_CMD_SET_GAINS:
        if (arg_length != 12u) {
            return false;
        }
        out->kp = get_f32(&arg[0]);
        out->ki = get_f32(&arg[4]);
        out->kd = get_f32(&arg[8]);
        return in_range(out->kp, 0.0f, PROTO_MAX_GAIN) && in_range(out->ki, 0.0f, PROTO_MAX_GAIN) &&
               in_range(out->kd, 0.0f, PROTO_MAX_GAIN);
    case PROTO_CMD_SET_LEAD:
        if (arg_length != 4u) {
            return false;
        }
        out->lead_s = get_f32(arg);
        return in_range(out->lead_s, 0.0f, PROTO_MAX_LEAD_S);
    case PROTO_CMD_SET_REF:
        if (arg_length != 4u) {
            return false;
        }
        out->ref_roll_deg = (float)(int16_t)get_u16(&arg[0]) / 100.0f;
        out->ref_pitch_deg = (float)(int16_t)get_u16(&arg[2]) / 100.0f;
        return in_range(out->ref_roll_deg, -PROTO_MAX_REF_DEG, PROTO_MAX_REF_DEG) &&
               in_range(out->ref_pitch_deg, -PROTO_MAX_REF_DEG, PROTO_MAX_REF_DEG);
    case PROTO_CMD_SET_SHAKE:
        if (arg_length != 4u) {
            return false;
        }
        out->shake_amp_deg = (float)get_u16(&arg[0]) / 100.0f;
        out->shake_freq_hz = (float)get_u16(&arg[2]) / 100.0f;
        return out->shake_amp_deg <= PROTO_MAX_SHAKE_AMP_DEG &&
               out->shake_freq_hz <= PROTO_MAX_SHAKE_FREQ_HZ;
    default:
        return false;
    }
}

void proto_ack_pack(uint8_t command_id, uint8_t status, uint16_t command_seq,
                    uint8_t out[PROTO_ACK_SIZE])
{
    out[0] = command_id;
    out[1] = status;
    put_u16(&out[2], command_seq);
}
