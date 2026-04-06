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

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include "WheelEncoder_Backend.h"
#include <SITL/SITL.h>

class AP_WheelEncoder_SITL_Gazebo : public AP_WheelEncoder_Backend
{
public:
    using AP_WheelEncoder_Backend::AP_WheelEncoder_Backend;

    void update(void) override;

private:
    bool _initialised = false;
    float _rate_tick_residual = 0.0f;
};

#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL
