// Vicon Tracker UDP Object Stream -> PX4 VISION_POSITION_ESTIMATE.
// Plain C, no ESP-IDF, so test/test_vicon_udp.py can run it on a laptop.
#pragma once

#include <stddef.h>
#include <stdint.h>

#define VICON_NAME_LEN 24      // ItemName field size in the stream
#define MAV_VISION_MAX_LEN 129 // 10 header + 117 payload + 2 checksum

typedef enum {
    VICON_NOT_FOUND = 0,  // object not in this packet
    VICON_OCCLUDED,       // in the packet but not tracked (Tracker sends all zeros)
    VICON_OK,
} vicon_result_t;

// Find one object in a UDP Object Stream packet.
// pose: (x, y, z) mm then (rx, ry, rz) rad Euler XYZ, Vicon world frame.
vicon_result_t vicon_find(const uint8_t *pkt, size_t len, const char *name, double pose[6]);

// Write the packet's object names, comma-separated, for the "not found" log.
void vicon_names(const uint8_t *pkt, size_t len, char *out, size_t out_len);

// Vicon (Z-up world, X-fwd/Y-left/Z-up body) -> PX4 (Z-down world, FRD body).
// pos: m, (x, y, z). att: rad, (roll, pitch, yaw). Same maths as laptop/vicon_bridge.py.
void vicon_to_px4(const double pose[6], float pos[3], float att[3]);

// Pack a MAVLink 2 VISION_POSITION_ESTIMATE (covariance NaN = use PX4's EKF2_EV*_NOISE).
// Returns bytes written to buf (at most MAV_VISION_MAX_LEN).
size_t mav_vision_pack(uint8_t *buf, uint8_t seq, uint8_t sysid, uint8_t compid,
                       uint64_t usec, const float pos[3], const float att[3]);
