// OptiTrack Motive over VRPN -> PX4 VISION_POSITION_ESTIMATE, plus small MAVLink packers.
// Plain C, no ESP-IDF, so test/ can run it on a laptop.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define VRPN_PORT       3883  // Motive's VRPN server (TCP)
#define VRPN_COOKIE_LEN 24    // version string both sides send first
#define VRPN_HDR_LEN    24    // message header on the wire
#define MAV_MAX_LEN     129   // 10 header + 117 payload + 2 checksum

typedef enum {
    MOCAP_NONE = 0,  // not a report of our rigid body
    MOCAP_STALE,     // exact repeat of the last report: Motive is re-sending a frozen pose
    MOCAP_OK,
} mocap_result_t;

typedef struct {
    const char *body;         // rigid body (VRPN tracker) name to follow
    int32_t sender, type;     // server IDs of body and "vrpn_Tracker Pos_Quat"; -1 until described
    char names[160];          // trackers the server offers, for logs
    uint8_t last[56];         // previous report, to spot frozen poses
} vrpn_state_t;

// Our cookie, and whether the server's is compatible (major version 07).
void vrpn_cookie(uint8_t out[VRPN_COOKIE_LEN]);
bool vrpn_cookie_ok(const uint8_t in[VRPN_COOKIE_LEN]);

// Bytes on the wire (header + body + padding) of the message starting with this header; 0 if corrupt.
size_t vrpn_msg_size(const uint8_t hdr[VRPN_HDR_LEN]);

void vrpn_init(vrpn_state_t *s, const char *body);

// Feed one whole message (vrpn_msg_size bytes). Learns names from descriptions.
// For a report of our body: pos in m, q = (x, y, z, w), Motive's Z-up world.
mocap_result_t vrpn_feed(vrpn_state_t *s, const uint8_t *msg, size_t len, double pos[3], double q[4]);

// Motive VRPN (x, y, z up; body x fwd, y left, z up) read as ROS ENU/FLU -> PX4 NED/FRD,
// the usual ROS-to-PX4 conversion (as in px4_ros_com frame_transforms):
// PX4 x = VRPN y, PX4 y = VRPN x, PX4 z = -VRPN z. px4_pos: m. att: rad, (roll, pitch, yaw).
void enu_to_px4(const double pos[3], const double q[4], float px4_pos[3], float att[3]);

// MAVLink 2 VISION_POSITION_ESTIMATE, covariance NaN (PX4 then uses EKF2_EV*_NOISE).
size_t mav_vision_pack(uint8_t *buf, uint8_t seq, uint8_t sysid, uint8_t compid,
                       uint64_t usec, const float pos[3], const float att[3]);

// MAVLink 2 STATUSTEXT (text cut to 50 chars). severity: 4 = warning, 6 = info.
size_t mav_statustext_pack(uint8_t *buf, uint8_t seq, uint8_t sysid, uint8_t compid,
                           uint8_t severity, const char *text);
