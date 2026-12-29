/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include "AP_VisualOdom_config.h"

#if HAL_VISUALODOM_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS_config.h>
#if HAL_MAVLINK_BINDINGS_ENABLED
#include <GCS_MAVLink/GCS_MAVLink.h>
#endif
#include <AP_Math/AP_Math.h>

class AP_VisualOdom_Backend;

#define AP_VISUALODOM_TIMEOUT_MS 300

class AP_VisualOdom
{
public:

    static constexpr uint8_t MAX_INSTANCES = 2;

    explicit AP_VisualOdom(uint8_t instance = 0);

    // get instance (0 = primary VISO, 1 = secondary LIO2)
    static AP_VisualOdom *get_singleton(uint8_t instance = 0) {
        return (instance < MAX_INSTANCES) ? _instances[instance] : nullptr;
    }

    uint8_t get_instance() const { return _instance; }
    int16_t get_compid() const { return _compid.get(); }

    // external position backend types (used by _TYPE parameter)
    enum class VisualOdom_Type {
        None         = 0,
#if AP_VISUALODOM_MAV_ENABLED
        MAV          = 1,
#endif
#if AP_VISUALODOM_INTELT265_ENABLED
        IntelT265    = 2,
        VOXL         = 3,
#endif
    };

    // detect and initialise any sensors
    void init();

    // return true if sensor is enabled
    bool enabled() const;

    // return true if sensor is basically healthy (we are receiving data)
    bool healthy() const;
    bool healthy_pos() const;
    bool healthy_vel() const;

    // get user defined orientation
    enum Rotation get_orientation() const { return (enum Rotation)_orientation.get(); }

    // get user defined scaling applied to position estimates
    float get_pos_scale() const { return _pos_scale; }

    // return a 3D vector defining the position offset of the camera in meters relative to the body frame origin
    const Vector3f &get_pos_offset(void) const { return _pos_offset; }

    // return the sensor delay in milliseconds (see _DELAY_MS parameter)
    uint16_t get_delay_ms() const { return MAX(0, _delay_ms); }

    // return velocity measurement noise in m/s
    float get_vel_noise() const { return _vel_noise; }
    
    // return position measurement noise in m
    float get_pos_noise() const { return _pos_noise; }

    // return yaw measurement noise in rad
    float get_yaw_noise() const { return _yaw_noise; }

    // return quality threshold
    int8_t get_quality_min() const { return _quality_min; }

    // return quality as a measure from -1 ~ 100
    // -1 means failed, 0 means unknown, 1 is worst, 100 is best
    int8_t quality() const;

#if HAL_MAVLINK_BINDINGS_ENABLED
    // consume vision_position_delta mavlink messages
    void handle_vision_position_delta_msg(const mavlink_message_t &msg);
#endif

    // general purpose methods to consume position estimate data and send to EKF
    // distances in meters, roll, pitch and yaw are in radians
    // quality of -1 means failed, 0 means unknown, 1 is worst, 100 is best
    void handle_pose_estimate(uint64_t remote_time_us, uint32_t time_ms, float x, float y, float z, float roll, float pitch, float yaw, float posErr, float angErr, uint8_t reset_counter, int8_t quality);
    void handle_pose_estimate(uint64_t remote_time_us, uint32_t time_ms, float x, float y, float z, const Quaternion &attitude, float posErr, float angErr, uint8_t reset_counter, int8_t quality);
    
    // general purpose methods to consume velocity estimate data and send to EKF
    // velocity in NED meters per second
    // quality of -1 means failed, 0 means unknown, 1 is worst, 100 is best
    // vel_err is the velocity error (m/s), 0 means unknown
    void handle_vision_speed_estimate(uint64_t remote_time_us, uint32_t time_ms, const Vector3f &vel, float vel_err, uint8_t reset_counter, int8_t quality);

    // request sensor's yaw be aligned with vehicle's AHRS/EKF attitude
    void request_align_yaw_to_ahrs();

    // update position offsets to align to AHRS position
    // should only be called when this library is not being used as the position source
    void align_position_to_ahrs(bool align_xy, bool align_z);

    // returns false if we fail arming checks, in which case the buffer will be populated with a failure message
    bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const;

    static const struct AP_Param::GroupInfo var_info[];

    VisualOdom_Type get_type(void) const {
        return _type;
    }

    // M22 Route-2 per-instance ODOMETRY(#331) epoch & continuous health state (P0-8, P1-V2-2)
    struct BodyOdomTrack {
        uint8_t  last_compid;
        uint8_t  last_reset_counter;
        bool     initialized;
        uint64_t last_rx_time_usec;
        uint32_t last_rx_wall_ms;
        uint32_t healthy_since_ms;
        uint32_t reject_count;
        uint32_t proto_mismatch_count;
        float    last_pitch312_rad;
        bool     last_pitch312_valid;
    };
    BodyOdomTrack &body_odom_track() { return _body_odom_track; }
    const BodyOdomTrack &body_odom_track() const { return _body_odom_track; }
    void mark_body_odom_unhealthy(bool proto_mismatch = false) {
        _body_odom_track.healthy_since_ms = 0;
        _body_odom_track.reject_count++;
        if (proto_mismatch) {
            _body_odom_track.proto_mismatch_count++;
        }
    }
    bool body_odom_healthy_continuous(uint32_t now_ms, uint32_t min_duration_ms = 1000U, uint32_t max_age_ms = 300U) const {
        return _body_odom_track.healthy_since_ms != 0 &&
               _body_odom_track.last_pitch312_valid &&
               (now_ms - _body_odom_track.last_rx_wall_ms) < max_age_ms &&
               (now_ms - _body_odom_track.healthy_since_ms) >= min_duration_ms;
    }

private:

    static AP_VisualOdom *_instances[MAX_INSTANCES];
    uint8_t _instance;

    // parameters
    AP_Enum<VisualOdom_Type> _type; // sensor type
    AP_Vector3f _pos_offset;    // position offset of the camera in the body frame
    AP_Int8 _orientation;       // camera orientation on vehicle frame
    AP_Float _pos_scale;        // position scale factor applied to sensor values
    AP_Int16 _delay_ms;         // average delay relative to inertial measurements
    AP_Float _vel_noise;        // velocity measurement noise in m/s
    AP_Float _pos_noise;        // position measurement noise in meters
    BodyOdomTrack _body_odom_track {};
    AP_Float _yaw_noise;        // yaw measurement noise in radians
    AP_Int8 _quality_min;       // positions and velocities will only be sent to EKF if over this value.  if 0 all values sent to EKF
    AP_Int16 _compid;           // MAVLink source component ID routed to secondary LIO2 instance (default 191)

    // reference to backends
    AP_VisualOdom_Backend *_driver;
};

namespace AP {
    AP_VisualOdom *visualodom(uint8_t instance = 0);
};

#endif // HAL_VISUALODOM_ENABLED
