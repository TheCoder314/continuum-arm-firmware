#include "arm_protocol.h"
#include <string.h>

uint16_t arm_crc16(const uint8_t *data, size_t n)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint8_t *put_u16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; return p + 2; }
static uint8_t *put_u32(uint8_t *p, uint32_t v)
{ p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; return p + 4; }
static uint8_t *put_f32(uint8_t *p, float f)
{ uint32_t v; memcpy(&v, &f, 4); return put_u32(p, v); }

static const uint8_t *get_u16(const uint8_t *p, uint16_t *v)
{ *v = (uint16_t)(p[0] | (p[1] << 8)); return p + 2; }
static const uint8_t *get_u32(const uint8_t *p, uint32_t *v)
{ *v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); return p + 4; }
static const uint8_t *get_f32(const uint8_t *p, float *f)
{ uint32_t v; p = get_u32(p, &v); memcpy(f, &v, 4); return p; }

static size_t finish(uint8_t type, uint16_t seq, const uint8_t *pl, uint8_t len,
                     uint8_t *out, size_t cap)
{
    if (cap < (size_t)len + ARM_FRAME_OVERHEAD) return 0;
    out[0] = ARM_SYNC0; out[1] = ARM_SYNC1; out[2] = type; out[3] = len;
    put_u16(out + 4, seq);
    memcpy(out + 6, pl, len);
    uint16_t crc = arm_crc16(out + 2, (size_t)len + 4);
    put_u16(out + 6 + len, crc);
    return (size_t)len + ARM_FRAME_OVERHEAD;
}

size_t arm_encode_sensors(const arm_sensors_t *m, uint16_t seq, uint8_t *out, size_t cap)
{
    uint8_t pl[ARM_SENSORS_LEN], *p = pl;
    p = put_u32(p, m->t_us); p = put_u16(p, m->status); p = put_u16(p, m->faults);
    for (int i = 0; i < ARM_N_WINCH; ++i) p = put_f32(p, m->winch_rad[i]);
    for (int i = 0; i < ARM_N_IMU; ++i) for (int k = 0; k < 3; ++k) p = put_f32(p, m->gyro[i][k]);
    for (int i = 0; i < ARM_N_IMU; ++i) for (int k = 0; k < 3; ++k) p = put_f32(p, m->accel[i][k]);
    for (int i = 0; i < ARM_N_IMU; ++i) for (int k = 0; k < 3; ++k) p = put_f32(p, m->mag[i][k]);
    for (int k = 0; k < 3; ++k) p = put_f32(p, m->base_gyro[k]);
    for (int k = 0; k < 3; ++k) p = put_f32(p, m->base_accel[k]);
    p = put_f32(p, m->tof_m); p = put_f32(p, m->tension_n);
    return finish(ARM_MSG_SENSORS, seq, pl, (uint8_t)(p - pl), out, cap);
}

size_t arm_encode_command(const arm_command_t *m, uint16_t seq, uint8_t *out, size_t cap)
{
    uint8_t pl[ARM_COMMAND_LEN], *p = pl;
    p = put_u16(p, m->flags); p = put_u16(p, m->reserved);
    for (int i = 0; i < ARM_N_WINCH; ++i) p = put_f32(p, m->target_rad[i]);
    p = put_f32(p, m->max_rate);
    return finish(ARM_MSG_COMMAND, seq, pl, (uint8_t)(p - pl), out, cap);
}

int arm_decode_sensors(const uint8_t *pl, uint8_t len, arm_sensors_t *m)
{
    if (len != ARM_SENSORS_LEN) return -1;
    const uint8_t *p = pl;
    p = get_u32(p, &m->t_us); p = get_u16(p, &m->status); p = get_u16(p, &m->faults);
    for (int i = 0; i < ARM_N_WINCH; ++i) p = get_f32(p, &m->winch_rad[i]);
    for (int i = 0; i < ARM_N_IMU; ++i) for (int k = 0; k < 3; ++k) p = get_f32(p, &m->gyro[i][k]);
    for (int i = 0; i < ARM_N_IMU; ++i) for (int k = 0; k < 3; ++k) p = get_f32(p, &m->accel[i][k]);
    for (int i = 0; i < ARM_N_IMU; ++i) for (int k = 0; k < 3; ++k) p = get_f32(p, &m->mag[i][k]);
    for (int k = 0; k < 3; ++k) p = get_f32(p, &m->base_gyro[k]);
    for (int k = 0; k < 3; ++k) p = get_f32(p, &m->base_accel[k]);
    p = get_f32(p, &m->tof_m); p = get_f32(p, &m->tension_n);
    return 0;
}

int arm_decode_command(const uint8_t *pl, uint8_t len, arm_command_t *m)
{
    if (len != ARM_COMMAND_LEN) return -1;
    const uint8_t *p = pl;
    p = get_u16(p, &m->flags); p = get_u16(p, &m->reserved);
    for (int i = 0; i < ARM_N_WINCH; ++i) p = get_f32(p, &m->target_rad[i]);
    p = get_f32(p, &m->max_rate);
    return 0;
}

void arm_parser_init(arm_parser_t *p) { memset(p, 0, sizeof *p); }

uint8_t arm_parser_feed(arm_parser_t *p, uint8_t byte)
{
    if (p->n == 0) { if (byte == ARM_SYNC0) p->buf[p->n++] = byte; return 0; }
    if (p->n == 1) {
        if (byte == ARM_SYNC1) p->buf[p->n++] = byte;
        else p->n = (byte == ARM_SYNC0) ? 1 : 0;      /* A5 A5 5A still syncs */
        return 0;
    }
    p->buf[p->n++] = byte;
    if (p->n < 6) return 0;                           /* need type, len, seq  */
    size_t total = (size_t)p->buf[3] + ARM_FRAME_OVERHEAD;
    if (p->n < total) return 0;
    uint16_t want = (uint16_t)(p->buf[total - 2] | (p->buf[total - 1] << 8));
    uint16_t got = arm_crc16(p->buf + 2, total - 4);
    uint8_t type = p->buf[2];
    if (got != want) {
        p->crc_errors++;
        /* resync: look for a sync pair inside what we already consumed */
        size_t k;
        for (k = 1; k + 1 < p->n; ++k)
            if (p->buf[k] == ARM_SYNC0 && p->buf[k + 1] == ARM_SYNC1) break;
        if (k + 1 < p->n) { memmove(p->buf, p->buf + k, p->n - k); p->n -= k; }
        else p->n = (p->buf[p->n - 1] == ARM_SYNC0) ? (p->buf[0] = ARM_SYNC0, 1) : 0;
        return 0;
    }
    p->frames_ok++;
    p->n = 0;                     /* payload stays in buf until the next sync */
    return type;
}

const uint8_t *arm_parser_payload(const arm_parser_t *p, uint8_t *len, uint16_t *seq)
{
    *len = p->buf[3];
    *seq = (uint16_t)(p->buf[4] | (p->buf[5] << 8));
    return p->buf + 6;
}
