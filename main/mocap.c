#include "mocap.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// MAVLink fields are copied as-is (little-endian); VRPN is big-endian and is swapped explicitly.
_Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "little-endian only");

// ---------------------------------------------------------------- VRPN reader
// Message: uint32 length (header + body, no padding), uint32 sec, uint32 usec, int32 sender,
// int32 type, uint32 sequence; body; zero padding to a multiple of 8. All big-endian.

#define VRPN_MAX_MSG 4096

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static double be_f64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) {
        v = v << 8 | p[i];
    }
    double d;
    memcpy(&d, &v, 8);
    return d;
}

void vrpn_cookie(uint8_t out[VRPN_COOKIE_LEN])
{
    memset(out, 0, VRPN_COOKIE_LEN);
    memcpy(out, "vrpn: ver. 07.35  0", 19);  // version, two spaces, remote log mode 0 (off)
}

bool vrpn_cookie_ok(const uint8_t in[VRPN_COOKIE_LEN])
{
    return memcmp(in, "vrpn: ver. 07.", 14) == 0;
}

size_t vrpn_msg_size(const uint8_t hdr[VRPN_HDR_LEN])
{
    uint32_t len = be32(hdr);
    if (len < VRPN_HDR_LEN || len > VRPN_MAX_MSG) {
        return 0;
    }
    return (len + 7) & ~(uint32_t)7;
}

void vrpn_init(vrpn_state_t *s, const char *body)
{
    memset(s, 0, sizeof(*s));
    s->body = body;
    s->sender = -1;
    s->type = -1;
}

mocap_result_t vrpn_feed(vrpn_state_t *s, const uint8_t *msg, size_t len, double pos[3], double q[4])
{
    if (len < VRPN_HDR_LEN) {
        return MOCAP_NONE;
    }
    uint32_t mlen = be32(msg);
    if (mlen < VRPN_HDR_LEN || mlen > len) {
        return MOCAP_NONE;
    }
    int32_t id = (int32_t)be32(msg + 12), type = (int32_t)be32(msg + 16);
    const uint8_t *body = msg + VRPN_HDR_LEN;
    size_t blen = mlen - VRPN_HDR_LEN;

    // Descriptions map the server's IDs to names: type -1 names sender `id`, type -2 names type `id`.
    // Body: int32 name length (with NUL), name.
    if (type == -1 || type == -2) {
        uint32_t n = blen >= 4 ? be32(body) : 0;
        if (n == 0 || n > blen - 4) {
            return MOCAP_NONE;
        }
        char name[64];
        snprintf(name, sizeof(name), "%.*s", (int)n, (const char *)body + 4);
        if (type == -2) {
            if (strcmp(name, "vrpn_Tracker Pos_Quat") == 0) {
                s->type = id;
            }
        } else if (strcmp(name, "VRPN Control") != 0) {
            if (strcmp(name, s->body) == 0) {
                s->sender = id;
            }
            size_t w = strlen(s->names);
            snprintf(s->names + w, sizeof(s->names) - w, "%s%s", w ? ", " : "", name);
        }
        return MOCAP_NONE;
    }

    if (s->sender < 0 || s->type < 0 || id != s->sender || type != s->type || blen < 64) {
        return MOCAP_NONE;
    }
    // Pos_Quat body: int32 sensor, int32 padding, double pos[3] (m), double quat[4] (x, y, z, w).
    const uint8_t *v = body + 8;
    bool same = memcmp(v, s->last, sizeof(s->last)) == 0;  // real tracking always jitters a little
    memcpy(s->last, v, sizeof(s->last));
    bool finite = true;
    for (int i = 0; i < 7; i++) {
        double d = be_f64(v + 8 * i);
        finite &= isfinite(d);
        if (i < 3) {
            pos[i] = d;
        } else {
            q[i - 3] = d;
        }
    }
    return same || !finite ? MOCAP_STALE : MOCAP_OK;
}

void enu_to_px4(const double pos[3], const double q[4], float px4_pos[3], float att[3])
{
    px4_pos[0] = (float)pos[1];
    px4_pos[1] = (float)pos[0];
    px4_pos[2] = (float)-pos[2];

    // Body -> world rotation R from the quaternion. Only the entries we need.
    double x = q[0], y = q[1], z = q[2], w = q[3];
    double r00 = 1 - 2 * (y * y + z * z);
    double r10 = 2 * (x * y + w * z);
    double r20 = 2 * (x * z - w * y);
    double r21 = 2 * (y * z + w * x);
    double r22 = 1 - 2 * (x * x + y * y);
    // PX4 rotation P = A R F: A swaps x/y and flips z (ENU -> NED), F flips body y and z (FLU -> FRD).
    // P00 = r10, P10 = r00, P20 = -r20, P21 = r21, P22 = r22; then ZYX Euler from P.
    att[0] = (float)atan2(r21, r22);
    att[1] = (float)asin(fmax(-1.0, fmin(1.0, r20)));
    att[2] = (float)atan2(r00, r10);
}

// ---------------------------------------------------------------- MAVLink 2 packing

static uint16_t crc_step(uint16_t crc, uint8_t b)  // CRC-16/MCRF4XX
{
    b ^= (uint8_t)crc;
    b ^= (uint8_t)(b << 4);
    return (crc >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ (b >> 4);
}

// Frame a payload already at buf + 10. Returns the frame length.
static size_t mav_finish(uint8_t *buf, size_t n, uint8_t seq, uint8_t sysid, uint8_t compid,
                         uint8_t msgid, uint8_t crc_extra)
{
    while (n > 1 && buf[10 + n - 1] == 0) {  // MAVLink 2 drops trailing zero bytes
        n--;
    }
    const uint8_t hdr[10] = {0xFD, (uint8_t)n, 0, 0, seq, sysid, compid, msgid, 0, 0};
    memcpy(buf, hdr, 10);
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < 10 + n; i++) {
        crc = crc_step(crc, buf[i]);
    }
    crc = crc_step(crc, crc_extra);
    buf[10 + n] = crc & 0xFF;
    buf[11 + n] = crc >> 8;
    return 12 + n;
}

size_t mav_vision_pack(uint8_t *buf, uint8_t seq, uint8_t sysid, uint8_t compid,
                       uint64_t usec, const float pos[3], const float att[3])
{
    // VISION_POSITION_ESTIMATE (102): usec, x, y, z, roll, pitch, yaw, covariance[21], reset_counter
    uint8_t *p = buf + 10;
    const float f[6] = {pos[0], pos[1], pos[2], att[0], att[1], att[2]};
    const float nan = NAN;
    memset(p, 0, 117);
    memcpy(p, &usec, 8);
    memcpy(p + 8, f, sizeof(f));
    for (int i = 0; i < 21; i++) {
        memcpy(p + 32 + 4 * i, &nan, 4);
    }
    return mav_finish(buf, 117, seq, sysid, compid, 102, 158);
}

size_t mav_statustext_pack(uint8_t *buf, uint8_t seq, uint8_t sysid, uint8_t compid,
                           uint8_t severity, const char *text)
{
    // STATUSTEXT (253): severity, char text[50], id, chunk_seq
    uint8_t *p = buf + 10;
    memset(p, 0, 54);
    p[0] = severity;
    memcpy(p + 1, text, strnlen(text, 50));
    return mav_finish(buf, 54, seq, sysid, compid, 253, 83);
}
