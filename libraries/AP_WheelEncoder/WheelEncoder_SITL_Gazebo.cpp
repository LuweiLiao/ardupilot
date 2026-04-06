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

#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include "WheelEncoder_SITL_Gazebo.h"
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

void AP_WheelEncoder_SITL_Gazebo::update(void)
{
    const auto *_sitl = AP::sitl();
    if (_sitl == nullptr || _state.instance >= WHEELENCODER_MAX_INSTANCES) {
        return;
    }

    const uint32_t time_now = AP_HAL::millis();
    const double wheel_angle = _sitl->state.wheelEncoderAngle[_state.instance];
    const double wheel_rate = _sitl->state.wheelEncoderRate[_state.instance];

    if (!isfinite(wheel_angle) || !isfinite(wheel_rate)) {
        copy_state_to_frontend(_state.distance_count, _state.total_count, _state.error_count + 1, time_now);
        return;
    }

    const uint16_t counts_per_revolution = _frontend.get_counts_per_revolution(_state.instance);
    if (counts_per_revolution == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "WheelEncoder: counts per revolution not set!");
        return;
    }

    const int32_t distance_count = static_cast<int32_t>(lrint(wheel_angle / M_2PI * counts_per_revolution));
    if (!_initialised || _state.last_reading_ms == 0) {
        _initialised = true;
        _rate_tick_residual = 0.0f;
        copy_state_to_frontend(distance_count, _state.total_count, 0, time_now);
        _state.dist_count_change = 0;
        return;
    }

    const float dt_s = (time_now - _state.last_reading_ms) * 1.0e-3f;
    if (dt_s <= 0.0f) {
        copy_state_to_frontend(distance_count, _state.total_count, 0, time_now);
        _state.dist_count_change = 0;
        return;
    }

    // Gazebo 已直接提供关节角速度。这里优先使用 wheelRate 生成速度增量，
    // 避免把连续角度先量化成整型 encoder count 再差分，导致低速时轮速长期为零。
    const float delta_ticks_f =
        (float)(wheel_rate * dt_s / M_2PI * counts_per_revolution) + _rate_tick_residual;
    const int32_t delta_count = (int32_t)lrintf(delta_ticks_f);
    _rate_tick_residual = delta_ticks_f - delta_count;
    const uint32_t total_count = _state.total_count + abs(delta_count);

    copy_state_to_frontend(distance_count, total_count, 0, time_now);
    _state.dist_count_change = delta_count;
}

#endif
