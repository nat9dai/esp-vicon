#include "vicon_udp.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

// Stream fields are little-endian doubles, copied as-is.
_Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "Vicon stream is little-endian");

// Packet: uint32 frame number, uint8 item count, then items.
// Item:   uint8 ItemID (0 = object), uint16 ItemDataSize (72), char name[24], double tx,ty,tz,rx,ry,rz.
#define PKT_HDR   5
#define ITEM_HDR  3
#define ITEM_DATA (VICON_NAME_LEN + 6 * 8)

typedef struct {
    const uint8_t *pkt;
    size_t len, off;
    int left;
} iter_t;

static iter_t iter_start(const uint8_t *pkt, size_t len)
{
    return (iter_t){pkt, len, PKT_HDR, len >= PKT_HDR ? pkt[4] : 0};
}

// Next object item's data, or NULL at the end or on a truncated packet.
static const uint8_t *next_object(iter_t *it)
{
    while (it->left-- > 0 && it->off + ITEM_HDR <= it->len) {
        const uint8_t *p = it->pkt + it->off;
        size_t size = p[1] | (size_t)p[2] << 8;
        if (it->off + ITEM_HDR + size > it->len) {
            return NULL;
        }
        it->off += ITEM_HDR + size;
        if (p[0] == 0 && size >= ITEM_DATA) {
            return p + ITEM_HDR;
        }
    }
    return NULL;
}

// Name length without the zero (or space) padding.
static size_t name_len(const uint8_t *d)
{
    size_t n = 0;
    while (n < VICON_NAME_LEN && d[n]) {
        n++;
    }
    while (n > 0 && d[n - 1] == ' ') {
        n--;
    }
    return n;
}

vicon_result_t vicon_find(const uint8_t *pkt, size_t len, const char *name, double pose[6])
{
    size_t want = strlen(name);
    iter_t it = iter_start(pkt, len);
    const uint8_t *d;
    while ((d = next_object(&it))) {
        if (name_len(d) != want || memcmp(d, name, want) != 0) {
            continue;
        }
        memcpy(pose, d + VICON_NAME_LEN, 6 * sizeof(double));
        bool all_zero = true;
        for (int i = 0; i < 6; i++) {
            if (!isfinite(pose[i])) {
                return VICON_OCCLUDED;
            }
            all_zero &= pose[i] == 0.0;
        }
        return all_zero ? VICON_OCCLUDED : VICON_OK;
    }
    return VICON_NOT_FOUND;
}

void vicon_names(const uint8_t *pkt, size_t len, char *out, size_t out_len)
{
    if (out_len == 0) {
        return;
    }
    out[0] = '\0';
    size_t w = 0;
    iter_t it = iter_start(pkt, len);
    const uint8_t *d;
    while ((d = next_object(&it))) {
        int n = snprintf(out + w, out_len - w, "%s%.*s", w ? ", " : "", (int)name_len(d), (const char *)d);
        if (n < 0 || (size_t)n >= out_len - w) {
            break;
        }
        w += n;
    }
}

void vicon_to_px4(const double v[6], float pos[3], float att[3])
{
    // Both frames turn 180 deg about X, so y and z flip sign.
    pos[0] = (float)(v[0] / 1000.0);
    pos[1] = (float)(-v[1] / 1000.0);
    pos[2] = (float)(-v[2] / 1000.0);

    // Vicon "Euler XYZ" is R = Rx(a) Ry(b) Rz(c), body -> world. Only the entries we need.
    double ca = cos(v[3]), sa = sin(v[3]);
    double cb = cos(v[4]), sb = sin(v[4]);
    double cc = cos(v[5]), sc = sin(v[5]);
    double r00 = cb * cc;
    double r10 = ca * sc + sa * sb * cc;
    double r20 = sa * sc - ca * sb * cc;
    double r21 = sa * cc + ca * sb * sc;
    double r22 = ca * cb;

    // PX4 rotation P = F R F, F = diag(1, -1, -1): P10 = -r10, P20 = -r20, the rest unchanged.
    // Then ZYX Euler (roll, pitch, yaw) from P.
    att[0] = (float)atan2(r21, r22);
    att[1] = (float)asin(fmax(-1.0, fmin(1.0, r20)));
    att[2] = (float)atan2(-r10, r00);
}

// MAVLink CRC-16/MCRF4XX, one byte.
static uint16_t crc_step(uint16_t crc, uint8_t b)
{
    b ^= (uint8_t)crc;
    b ^= (uint8_t)(b << 4);
    return (crc >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ (b >> 4);
}

#define MAV_HDR         10
#define VISION_ID       102  // VISION_POSITION_ESTIMATE
#define VISION_LEN      117  // 32 base + covariance[21] + reset_counter
#define VISION_CRCEXTRA 158

size_t mav_vision_pack(uint8_t *buf, uint8_t seq, uint8_t sysid, uint8_t compid,
                       uint64_t usec, const float pos[3], const float att[3])
{
    uint8_t *p = buf + MAV_HDR;
    const float f[6] = {pos[0], pos[1], pos[2], att[0], att[1], att[2]};
    const float nan = NAN;
    memset(p, 0, VISION_LEN);                // reset_counter = 0
    memcpy(p, &usec, 8);
    memcpy(p + 8, f, sizeof(f));
    for (int i = 0; i < 21; i++) {
        memcpy(p + 32 + 4 * i, &nan, 4);
    }

    size_t n = VISION_LEN;
    while (n > 1 && p[n - 1] == 0) {         // MAVLink 2 drops trailing zero bytes
        n--;
    }

    const uint8_t hdr[MAV_HDR] = {0xFD, (uint8_t)n, 0, 0, seq, sysid, compid, VISION_ID, 0, 0};
    memcpy(buf, hdr, MAV_HDR);
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < MAV_HDR + n; i++) {
        crc = crc_step(crc, buf[i]);
    }
    crc = crc_step(crc, VISION_CRCEXTRA);
    buf[MAV_HDR + n] = crc & 0xFF;
    buf[MAV_HDR + n + 1] = crc >> 8;
    return MAV_HDR + n + 2;
}
