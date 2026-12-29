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
/*
  瓴控 CAN 关节电机驱动，说明见 AP_LKJoint.h
 */
#include "AP_LKJoint.h"

#if AP_LKJOINT_ENABLED

#include <AP_Math/AP_Math.h>
#include <SRV_Channel/SRV_Channel.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Motors/AP_MotorsTri_M22_TiltParams.h>

extern const AP_HAL::HAL& hal;

// 协议命令码
#define LKJ_CMD_PARAM_READ   0x40
#define LKJ_CMD_ENABLE       0x88
#define LKJ_CMD_MULTI_ANGLE  0x92
#define LKJ_CMD_STATE1       0x9A
#define LKJ_CMD_CLEAR_FAULT  0x9B
#define LKJ_CMD_STATE2       0x9C
#define LKJ_CMD_POS_SPEED    0xA4

#define LKJ_PARAM_RATIO_NUM  0x00BE
#define LKJ_PARAM_RATIO_DEN  0x00BF
#define LKJ_TYPE_U16         3

#define LKJ_ID_BASE          0x140
#define LKJ_ID_ACK_BASE      0x180

#define LKJ_STATE_PERIOD_MS  200    // 状态 1（故障）查询周期
#define LKJ_MULTI_PERIOD_MS  50     // 多圈角度查询周期
#define LKJ_RATIO_PERIOD_MS  200    // 读减速比重试周期
#define LKJ_ENABLE_PERIOD_MS 1000   // 上锁且电机 OFF 时发开启的周期
#define LKJ_ONLINE_MS        300    // 超过这个时间没有回复判为离线
#define LKJ_ANGLE_LIMIT_DEG  200.0f // 实测角超出 ±这个值说明整圈修正失效（电机重启过）

const AP_Param::GroupInfo AP_LKJoint::var_info[] = {

    // @Param: ID1
    // @DisplayName: Joint 1 node ID
    // @Description: 第 1 路关节电机的 CAN 节点 ID，0 不用。M22 约定：右 pitch
    // @Range: 0 63
    // @User: Advanced
    AP_GROUPINFO("ID1", 1, AP_LKJoint, _node[0], 0),

    // @Param: ID2
    // @DisplayName: Joint 2 node ID
    // @Description: 第 2 路关节电机的 CAN 节点 ID，0 不用。M22 约定：左 pitch
    // @Range: 0 63
    // @User: Advanced
    AP_GROUPINFO("ID2", 2, AP_LKJoint, _node[1], 0),

    // @Param: ID3
    // @DisplayName: Joint 3 node ID
    // @Description: 第 3 路关节电机的 CAN 节点 ID，0 不用。M22 约定：右 roll
    // @Range: 0 63
    // @User: Advanced
    AP_GROUPINFO("ID3", 3, AP_LKJoint, _node[2], 0),

    // @Param: ID4
    // @DisplayName: Joint 4 node ID
    // @Description: 第 4 路关节电机的 CAN 节点 ID，0 不用。M22 约定：左 roll
    // @Range: 0 63
    // @User: Advanced
    AP_GROUPINFO("ID4", 4, AP_LKJoint, _node[3], 0),

    // @Param: FN1
    // @DisplayName: Joint 1 servo function
    // @Description: 第 1 路关节跟随的舵机功能号，取它的输出角（厘度）作为输出端目标角。默认 190（M22 右 pitch）
    // @User: Advanced
    AP_GROUPINFO("FN1", 5, AP_LKJoint, _func[0], 190),

    // @Param: FN2
    // @DisplayName: Joint 2 servo function
    // @Description: 第 2 路关节跟随的舵机功能号。默认 192（M22 左 pitch）
    // @User: Advanced
    AP_GROUPINFO("FN2", 6, AP_LKJoint, _func[1], 192),

    // @Param: FN3
    // @DisplayName: Joint 3 servo function
    // @Description: 第 3 路关节跟随的舵机功能号。默认 191（M22 右 roll）
    // @User: Advanced
    AP_GROUPINFO("FN3", 7, AP_LKJoint, _func[2], 191),

    // @Param: FN4
    // @DisplayName: Joint 4 servo function
    // @Description: 第 4 路关节跟随的舵机功能号。默认 193（M22 左 roll）
    // @User: Advanced
    AP_GROUPINFO("FN4", 8, AP_LKJoint, _func[3], 193),

    // @Param: RATIO
    // @DisplayName: Reduction ratio
    // @Description: 减速比 R（电机侧角度 / 输出端角度）。0 表示上电时从电机参数 0x00BE/0x00BF 读取
    // @Range: 0 1000
    // @User: Advanced
    AP_GROUPINFO("RATIO", 9, AP_LKJoint, _ratio, 0),

    // @Param: RATE
    // @DisplayName: Command rate
    // @Description: 位置指令（0xA4）发送频率，每路关节
    // @Units: Hz
    // @Range: 20 500
    // @User: Advanced
    AP_GROUPINFO("RATE", 10, AP_LKJoint, _rate_hz, 200),

    // @Param: SPD
    // @DisplayName: Speed limit armed
    // @Description: 解锁后 0xA4 的速度上限，输出端
    // @Units: deg/s
    // @Range: 10 2000
    // @User: Advanced
    AP_GROUPINFO("SPD", 11, AP_LKJoint, _spd_armed, 360),

    // @Param: SPD_DIS
    // @DisplayName: Speed limit disarmed
    // @Description: 上锁时 0xA4 的速度上限，输出端。上电或上锁后关节以这个速度走到目标角，防止猛甩
    // @Units: deg/s
    // @Range: 5 360
    // @User: Advanced
    AP_GROUPINFO("SPD_DIS", 12, AP_LKJoint, _spd_disarmed, 30),

    // @Param: ERR
    // @DisplayName: Arming tracking error
    // @Description: 解锁前要求实测角和目标角之差小于这个值
    // @Units: deg
    // @Range: 0.5 30
    // @User: Advanced
    AP_GROUPINFO("ERR", 13, AP_LKJoint, _err_max, 5),

    // Indices 14-16 are reserved for retired parameters.

    // @Param: MIN1
    // @DisplayName: Joint 1 minimum angle
    // @Description: Joint 1 minimum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MIN1", 17, AP_LKJoint, _angle_min[0], -180),

    // @Param: MAX1
    // @DisplayName: Joint 1 maximum angle
    // @Description: Joint 1 maximum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MAX1", 18, AP_LKJoint, _angle_max[0], 180),

    // @Param: MIN2
    // @DisplayName: Joint 2 minimum angle
    // @Description: Joint 2 minimum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MIN2", 19, AP_LKJoint, _angle_min[1], -180),

    // @Param: MAX2
    // @DisplayName: Joint 2 maximum angle
    // @Description: Joint 2 maximum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MAX2", 20, AP_LKJoint, _angle_max[1], 180),

    // @Param: MIN3
    // @DisplayName: Joint 3 minimum angle
    // @Description: Joint 3 minimum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MIN3", 21, AP_LKJoint, _angle_min[2], -180),

    // @Param: MAX3
    // @DisplayName: Joint 3 maximum angle
    // @Description: Joint 3 maximum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MAX3", 22, AP_LKJoint, _angle_max[2], 180),

    // @Param: MIN4
    // @DisplayName: Joint 4 minimum angle
    // @Description: Joint 4 minimum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MIN4", 23, AP_LKJoint, _angle_min[3], -180),

    // @Param: MAX4
    // @DisplayName: Joint 4 maximum angle
    // @Description: Joint 4 maximum output angle in the flight controller joint coordinates
    // @Units: deg
    // @Range: -180 180
    // @User: Advanced
    AP_GROUPINFO("MAX4", 24, AP_LKJoint, _angle_max[3], 180),

    AP_GROUPEND
};

AP_LKJoint *AP_LKJoint::_singleton;

AP_LKJoint::AP_LKJoint()
{
    AP_Param::setup_object_defaults(this, var_info);
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    if (_singleton != nullptr) {
        AP_HAL::panic("AP_LKJoint must be singleton");
    }
#endif
    _singleton = this;
}

void AP_LKJoint::init()
{
    if (_driver != nullptr) {
        return;
    }
    for (uint8_t i = 0; i < HAL_NUM_CAN_IFACES; i++) {
        if (CANSensor::get_driver_type(i) == AP_CAN::Protocol::LKJoint) {
            _driver = NEW_NOTHROW AP_LKJoint_Driver(*this);
            return;
        }
    }
}

void AP_LKJoint::update()
{
    if (_driver == nullptr) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();

    struct {
        uint8_t node;
        bool online;
        bool fault;
        bool turns_reset;
        uint8_t state;
        uint16_t err;
    } rep[AP_LKJOINT_MAX_JOINTS];

    {
        WITH_SEMAPHORE(_driver->sem);
        for (uint8_t i = 0; i < AP_LKJOINT_MAX_JOINTS; i++) {
            auto &j = _driver->joints[i];
            const uint8_t node = (uint8_t)constrain_int16(_node[i].get(), 0, 63);
            if (node != j.node) {
                // 节点改了：清掉旧状态，重新读减速比和角度
                memset(&j, 0, sizeof(j));
                j.node = node;
                j.state = AP_LKJoint_Driver::STATE_UNKNOWN;
            }
            const SRV_Channel::Function fn = (SRV_Channel::Function)_func[i].get();
            const float min_deg = _angle_min[i].get();
            const float max_deg = _angle_max[i].get();
            const bool m22_roll = fn == SRV_Channel::k_m22_rightRoll || fn == SRV_Channel::k_m22_leftRoll;
            constexpr float roll_limit = AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG;
            j.cmd_valid = node != 0 && SRV_Channel::valid_function(fn) &&
                          min_deg >= -180.0f && max_deg <= 180.0f && min_deg <= max_deg &&
                          (!m22_roll || (min_deg <= roll_limit && max_deg >= -roll_limit));
            if (j.cmd_valid) {
                j.cmd_deg = constrain_float(SRV_Channels::get_output_scaled(fn) * 0.01f, min_deg, max_deg);
                if (m22_roll) {
                    // Keep the CAN command inside the M22 roll travel limit.
                    j.cmd_deg = constrain_float(j.cmd_deg, -roll_limit, roll_limit);
                }
            }
            if (is_positive(_ratio.get())) {
                j.ratio = _ratio.get();
                j.ratio_ok = true;
            }
            rep[i].node = node;
            rep[i].online = node != 0 && j.rx_count > 0 && (now_ms - j.last_rx_ms) < LKJ_ONLINE_MS;
            rep[i].fault = rep[i].online && j.state != AP_LKJoint_Driver::STATE_UNKNOWN &&
                           (j.err != 0 || j.state != AP_LKJoint_Driver::STATE_ON);
            rep[i].turns_reset = j.turns_reset;
            j.turns_reset = false;
            rep[i].state = j.state;
            rep[i].err = j.err;
        }
    }

    // 状态变化报告给地面站
    for (uint8_t i = 0; i < AP_LKJOINT_MAX_JOINTS; i++) {
        if (rep[i].node == 0) {
            continue;
        }
        if (rep[i].online != _online[i]) {
            _online[i] = rep[i].online;
            GCS_SEND_TEXT(rep[i].online ? MAV_SEVERITY_INFO : MAV_SEVERITY_CRITICAL,
                          "LKJ%u: node %u %s", unsigned(i + 1), unsigned(rep[i].node),
                          rep[i].online ? "online" : "lost");
        }
        if (rep[i].fault != _fault[i]) {
            _fault[i] = rep[i].fault;
            if (rep[i].fault) {
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "LKJ%u: state %u err 0x%03x",
                              unsigned(i + 1), unsigned(rep[i].state), unsigned(rep[i].err));
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "LKJ%u: fault cleared", unsigned(i + 1));
            }
        }
        if (rep[i].turns_reset) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "LKJ%u: turn count changed, motor rebooted?", unsigned(i + 1));
        }
    }
#if HAL_LOGGING_ENABLED
    // M22J：每路关节 50 Hz
    const uint32_t now_us = AP_HAL::micros();
    if (now_us - _log_us >= 20000U) {
        _log_us = now_us;
        for (uint8_t i = 0; i < AP_LKJOINT_MAX_JOINTS; i++) {
            float cmd, ang, spd;
            int16_t iq;
            int8_t temp;
            uint8_t node, state;
            uint16_t err, age;
            {
                WITH_SEMAPHORE(_driver->sem);
                const auto &j = _driver->joints[i];
                if (j.node == 0) {
                    continue;
                }
                node = j.node;
                cmd = j.cmd_deg;
                ang = j.turns_ok ? j.angle_deg : 0.0f;
                spd = j.speed_dps;
                iq = j.iq;
                temp = j.temp;
                state = j.state;
                err = j.err;
                age = j.rx_count > 0 ? (uint16_t)MIN(now_ms - j.last_rx_ms, 65535U) : 65535U;
            }
            // @LoggerMessage: M22J
            // @Description: 瓴控 CAN 关节电机
            // @Field: TimeUS: 时间
            // @Field: I: 关节序号
            // @Field: Id: 节点 ID
            // @Field: Cmd: 目标角（输出端，度）
            // @Field: Ang: 实测角（输出端，度）
            // @Field: Spd: 实测速度（输出端，度/秒）
            // @Field: Iq: 电流原始值
            // @Field: Tmp: 温度
            // @Field: St: 电机状态
            // @Field: Err: 故障字
            // @Field: Age: 距上次回复的时间（ms）
            AP::logger().WriteStreaming("M22J", "TimeUS,I,Id,Cmd,Ang,Spd,Iq,Tmp,St,Err,Age", "QBBfffhbBHH",
                                        AP_HAL::micros64(), i, node, cmd, ang, spd, iq, temp, state, err, age);
        }
    }
#if !defined(HAL_BOOTLOADER_BUILD)
    // 1 Hz CAN2 bus statistics using standard ArduPilot CANS schema
    if (now_ms - _cans_log_ms >= 1000U) {
        _cans_log_ms = now_ms;
        AP_HAL::CANIface::bus_stats_t snap {};
        if (_driver->get_can_statistics(snap)) {
            uint32_t etx = 0;
            uint32_t stx = 0;
            uint32_t ftx = 0;
            {
                WITH_SEMAPHORE(_driver->sem);
                etx = _driver->ext_tx_ok;
                stx = _driver->joint_tx_ok;
                ftx = _driver->ext_tx_fail;
                for (uint8_t i = 0; i < AP_LKJOINT_MAX_JOINTS; i++) {
                    ftx += _driver->joints[i].tx_fail;
                }
            }
            AP::logger().WriteStreaming("CANS",
                                        "TimeUS,I,T,Trq,Trej,Tov,Tto,Tab,R,Rov,Rer,Bo,Etx,Stx,Ftx",
                                        "s#-------------",
                                        "F--------------",
                                        "QBIIIIIIIIIIIII",
                                        AP_HAL::micros64(),
                                        _driver->get_driver_index(),
                                        snap.tx_success,
                                        snap.tx_requests,
                                        snap.tx_rejected,
                                        snap.tx_overflow,
                                        snap.tx_timedout,
                                        snap.tx_abort,
                                        snap.rx_received,
                                        snap.rx_overflow,
                                        snap.rx_errors,
                                        snap.num_busoff_err,
                                        etx,
                                        stx,
                                        ftx);
        }
    }
#endif
#endif
}

bool AP_LKJoint::pre_arm_check(char *fail_msg, uint8_t fail_msg_len) const
{
    if (_driver == nullptr) {
        return true;
    }
    const uint32_t now_ms = AP_HAL::millis();
    WITH_SEMAPHORE(_driver->sem);
    bool any = false;
    for (uint8_t i = 0; i < AP_LKJOINT_MAX_JOINTS; i++) {
        const auto &j = _driver->joints[i];
        if (j.node == 0) {
            continue;
        }
        any = true;
        if (j.rx_count == 0 || now_ms - j.last_rx_ms >= LKJ_ONLINE_MS) {
            hal.util->snprintf(fail_msg, fail_msg_len, "LKJ%u node %u no response", unsigned(i + 1), unsigned(j.node));
            return false;
        }
        if (!j.ratio_ok || !j.turns_ok) {
            hal.util->snprintf(fail_msg, fail_msg_len, "LKJ%u waiting for ratio/angle", unsigned(i + 1));
            return false;
        }
        if (j.state != AP_LKJoint_Driver::STATE_ON || j.err != 0) {
            hal.util->snprintf(fail_msg, fail_msg_len, "LKJ%u state %u err 0x%03x", unsigned(i + 1), unsigned(j.state), unsigned(j.err));
            return false;
        }
        const float min_deg = _angle_min[i].get();
        const float max_deg = _angle_max[i].get();
        if (!(min_deg >= -180.0f && max_deg <= 180.0f && min_deg <= max_deg)) {
            hal.util->snprintf(fail_msg, fail_msg_len, "LKJ%u invalid angle limits", unsigned(i + 1));
            return false;
        }
        const auto fn = (SRV_Channel::Function)_func[i].get();
        constexpr float roll_limit = AP_MotorsTri_M22_TiltParams::ROLL_JOINT_LIMIT_DEG;
        if ((fn == SRV_Channel::k_m22_rightRoll || fn == SRV_Channel::k_m22_leftRoll) &&
            (min_deg > roll_limit || max_deg < -roll_limit)) {
            hal.util->snprintf(fail_msg, fail_msg_len, "LKJ%u roll limits outside +/-12", unsigned(i + 1));
            return false;
        }
        if (!j.cmd_valid) {
            hal.util->snprintf(fail_msg, fail_msg_len, "LKJ%u servo function %d invalid", unsigned(i + 1), int(_func[i].get()));
            return false;
        }
        const float e = fabsf(j.angle_deg - j.cmd_deg);
        if (e > _err_max.get()) {
            hal.util->snprintf(fail_msg, fail_msg_len, "LKJ%u tracking error %.1f deg", unsigned(i + 1), double(e));
            return false;
        }
    }
    if (!any) {
        hal.util->snprintf(fail_msg, fail_msg_len, "LKJ no node ID set (LKJ_IDn)");
        return false;
    }
    return true;
}

bool AP_LKJoint::get_angle_deg(uint8_t i, float &deg) const
{
    if (_driver == nullptr || i >= AP_LKJOINT_MAX_JOINTS) {
        return false;
    }
    WITH_SEMAPHORE(_driver->sem);
    const auto &j = _driver->joints[i];
    if (j.node == 0 || !j.turns_ok || j.rx_count == 0 || AP_HAL::millis() - j.last_rx_ms >= LKJ_ONLINE_MS) {
        return false;
    }
    deg = j.angle_deg;
    return true;
}

bool AP_LKJoint::get_angle_deg_checked(uint8_t i, float &deg, uint32_t max_age_ms) const
{
    if (_driver == nullptr || i >= AP_LKJOINT_MAX_JOINTS) {
        return false;
    }
    WITH_SEMAPHORE(_driver->sem);
    const auto &j = _driver->joints[i];
    if (j.node == 0 || !j.turns_ok || j.rx_count == 0 ||
        j.state != AP_LKJoint_Driver::STATE_ON || j.err != 0 ||
        (AP_HAL::millis() - j.last_rx_ms) >= max_age_ms) {
        return false;
    }
    deg = j.angle_deg;
    return true;
}

bool AP_LKJoint::get_angle_deg_for_func_checked(int16_t func, float &deg, uint32_t max_age_ms) const
{
    for (uint8_t i = 0; i < AP_LKJOINT_MAX_JOINTS; i++) {
        if (_func[i].get() == func) {
            return get_angle_deg_checked(i, deg, max_age_ms);
        }
    }
    return false;
}

//////////////////////////////////////////////////////////////////////////////
// 驱动
//////////////////////////////////////////////////////////////////////////////

AP_LKJoint_Driver::AP_LKJoint_Driver(AP_LKJoint &frontend) :
    CANSensor("LKJoint"),
    _frontend(frontend)
{
    for (auto &j : joints) {
        j.state = STATE_UNKNOWN;
    }
    register_driver(AP_CAN::Protocol::LKJoint);
    hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_LKJoint_Driver::loop, void), "lkjoint", 2048, AP_HAL::Scheduler::PRIORITY_CAN, 0);
}

bool AP_LKJoint_Driver::send(uint8_t node, const uint8_t data[8])
{
    AP_HAL::CANFrame frame(LKJ_ID_BASE + node, data, 8, false);
    const bool ok = write_frame(frame, 1000);
    if (ok) {
        WITH_SEMAPHORE(sem);
        joint_tx_ok++;
    }
    return ok;
}

bool AP_LKJoint_Driver::register_ext_handler(ExtFrameHandler receive, ExtFrameProvider transmit)
{
    WITH_SEMAPHORE(sem);
    if (!initialized() || _ext_receive || _ext_transmit || !receive || !transmit) {
        return false;
    }
    _ext_receive = receive;
    _ext_transmit = transmit;
    return true;
}

// 由多圈角度定整圈修正：臂的角度认为在 ±180° 内
void AP_LKJoint_Driver::update_turns(Joint &j)
{
    if (!j.turns_ok) {
        j.turns = (int32_t)lrintf((j.multi_out_deg - wrap_180(j.multi_out_deg)) / 360.0f);
        j.turns_ok = true;
    }
    j.angle_deg = j.multi_out_deg - 360.0f * j.turns;
    if (fabsf(j.angle_deg) > LKJ_ANGLE_LIMIT_DEG) {
        // 电机多圈计数和上电时不一致（例如电机单独重启），重新按 ±180° 定整圈
        j.turns = (int32_t)lrintf((j.multi_out_deg - wrap_180(j.multi_out_deg)) / 360.0f);
        j.angle_deg = j.multi_out_deg - 360.0f * j.turns;
        j.turns_reset = true;
    }
}

void AP_LKJoint_Driver::handle_frame(AP_HAL::CANFrame &frame)
{
    if (frame.isRemoteTransmissionRequest()) {
        return;
    }
    if (frame.isExtended()) {
        ExtFrameHandler receive;
        {
            WITH_SEMAPHORE(sem);
            receive = _ext_receive;
        }
        if (receive && !(frame.id & AP_HAL::CANFrame::FlagERR)) {
            receive(frame);
        }
        return;
    }
    if (frame.dlc != 8) {
        return;
    }
    const uint32_t id = frame.id & AP_HAL::CANFrame::MaskStdID;
    uint8_t node;
    if (id > LKJ_ID_BASE && id < LKJ_ID_BASE + 64) {
        node = id - LKJ_ID_BASE;
    } else if (id > LKJ_ID_ACK_BASE && id < LKJ_ID_ACK_BASE + 64) {
        node = id - LKJ_ID_ACK_BASE;
    } else {
        return;
    }
    const uint8_t *d = frame.data;
    const uint32_t now_ms = AP_HAL::millis();

    WITH_SEMAPHORE(sem);
    for (auto &j : joints) {
        if (j.node != node) {
            continue;
        }
        j.last_rx_ms = now_ms;
        j.rx_count++;
        switch (d[0]) {
        case LKJ_CMD_STATE1:
        case LKJ_CMD_CLEAR_FAULT:
            j.temp = (int8_t)d[1];
            j.state = d[6] >> 4;
            j.err = (uint16_t(d[6] & 0x0F) << 8) | d[7];
            j.state_ms = now_ms;
            break;

        // 状态 2：0x9C 和所有运动命令的回复
        case LKJ_CMD_STATE2:
        case 0xA1:
        case 0xA2:
        case 0xA3:
        case LKJ_CMD_POS_SPEED:
        case 0xA5:
        case 0xA6:
        case 0xA7:
        case 0xA8: {
            j.temp = (int8_t)d[1];
            j.iq = (int16_t)(d[2] | (uint16_t(d[3]) << 8));
            const int16_t spd_motor = (int16_t)(d[4] | (uint16_t(d[5]) << 8));
            const uint16_t enc = d[6] | (uint16_t(d[7]) << 8);
            if (j.ratio_ok) {
                j.speed_dps = spd_motor / j.ratio;
            }
            // 编码器 0~65535 对应输出端一整圈；在最近一次多圈角度附近展开，得到高频率的实测角
            if (j.multi_ok) {
                const float enc_out = enc * (360.0f / 65536.0f);
                j.multi_out_deg += wrap_180(enc_out - wrap_360(j.multi_out_deg));
                update_turns(j);
            }
            break;
        }

        case LKJ_CMD_MULTI_ANGLE: {
            if (!j.ratio_ok) {
                break;
            }
            uint64_t raw = 0;
            for (uint8_t k = 0; k < 7; k++) {
                raw |= uint64_t(d[1 + k]) << (8 * k);
            }
            int64_t v = (int64_t)raw;
            if (raw & (1ULL << 55)) {
                v -= (int64_t)(1ULL << 56);
            }
            j.multi_out_deg = (v * 0.01f) / j.ratio;
            j.multi_ok = true;
            update_turns(j);
            break;
        }

        case LKJ_CMD_PARAM_READ: {
            if ((d[1] >> 4) != 0) {
                break;
            }
            const uint16_t pid = d[2] | (uint16_t(d[3]) << 8);
            const uint16_t val = d[4] | (uint16_t(d[5]) << 8);
            if (pid == LKJ_PARAM_RATIO_NUM) {
                j.ratio_num = val;
            } else if (pid == LKJ_PARAM_RATIO_DEN) {
                j.ratio_den = val;
            }
            if (!j.ratio_ok && j.ratio_num > 0 && j.ratio_den > 0) {
                j.ratio = float(j.ratio_num) / float(j.ratio_den);
                j.ratio_ok = true;
            }
            break;
        }

        default:
            break;
        }
    }
}

void AP_LKJoint_Driver::loop()
{
    uint32_t next_us = AP_HAL::micros();
    uint32_t ext_next_us = next_us;
    while (true) {
        // 按固定周期发送：下一次的时刻从上一次的计划时刻往后推，不受处理耗时影响
        const uint16_t rate = (uint16_t)constrain_int16(_frontend._rate_hz.get(), 20, 500);
        const uint32_t period_us = 1000000UL / rate;
        next_us += period_us;
        ExtFrameProvider transmit;
        {
            WITH_SEMAPHORE(sem);
            transmit = _ext_transmit;
        }
        int32_t wait_us;
        do {
            const uint32_t now_us = AP_HAL::micros();
            if (transmit && int32_t(now_us - ext_next_us) >= 0) {
                AP_HAL::CANFrame frame;
                uint32_t interval_us = period_us;
                if (transmit(frame, interval_us)) {
                    // Do not block joint writes or leave an old command queued on a stalled bus.
                    const bool ok = write_frame(frame, 0, 1000);
                    WITH_SEMAPHORE(sem);
                    if (ok) {
                        ext_tx_ok++;
                    } else {
                        ext_tx_fail++;
                    }
                }
                ext_next_us = now_us + interval_us;
            }

            const uint32_t after_tx_us = AP_HAL::micros();
            wait_us = int32_t(next_us - after_tx_us);
            if (wait_us > 0) {
                const int32_t ext_wait_us = int32_t(ext_next_us - after_tx_us);
                const int32_t delay_us = transmit ? MIN(wait_us, ext_wait_us) : wait_us;
                if (delay_us > 0) {
                    hal.scheduler->delay_microseconds(delay_us);
                }
            } else if (wait_us < -int32_t(period_us)) {
                // 落后超过一个周期（例如调度卡顿）：不补发，从现在重新计时
                next_us = after_tx_us;
            }
        } while (wait_us > 0 && transmit);

        const uint32_t now_ms = AP_HAL::millis();
        const bool armed = hal.util->get_soft_armed();
        const float spd_out = armed ? _frontend._spd_armed.get() : _frontend._spd_disarmed.get();

        for (uint8_t i = 0; i < AP_LKJOINT_MAX_JOINTS; i++) {
            uint8_t node;
            uint8_t out[3][8] {};
            uint8_t nout = 0;
            {
                WITH_SEMAPHORE(sem);
                Joint &j = joints[i];
                node = j.node;
                if (node == 0) {
                    continue;
                }
                if (!j.ratio_ok) {
                    // 交替读减速比分子和分母
                    if (now_ms - j.req_ratio_ms >= LKJ_RATIO_PERIOD_MS / 2) {
                        j.req_ratio_ms = now_ms;
                        const uint16_t pid = (j.ratio_num == 0) ? LKJ_PARAM_RATIO_NUM : LKJ_PARAM_RATIO_DEN;
                        const uint8_t req[8] {LKJ_CMD_PARAM_READ, LKJ_TYPE_U16, uint8_t(pid & 0xFF), uint8_t(pid >> 8), 0, 0, 0, 0};
                        memcpy(out[nout++], req, 8);
                    }
                } else {
                    if (now_ms - j.req_state_ms >= LKJ_STATE_PERIOD_MS) {
                        j.req_state_ms = now_ms;
                        const uint8_t req[8] {LKJ_CMD_STATE1, 0, 0, 0, 0, 0, 0, 0};
                        memcpy(out[nout++], req, 8);
                    } else if (now_ms - j.req_multi_ms >= LKJ_MULTI_PERIOD_MS) {
                        j.req_multi_ms = now_ms;
                        const uint8_t req[8] {LKJ_CMD_MULTI_ANGLE, 0, 0, 0, 0, 0, 0, 0};
                        memcpy(out[nout++], req, 8);
                    }
                    if (j.state == STATE_OFF && !armed && now_ms - j.req_enable_ms >= LKJ_ENABLE_PERIOD_MS) {
                        j.req_enable_ms = now_ms;
                        const uint8_t req[8] {LKJ_CMD_ENABLE, 0, 0, 0, 0, 0, 0, 0};
                        memcpy(out[nout++], req, 8);
                    }
                    // 位置指令：只有读到角度（整圈修正已定）且电机为 ON 时才发
                    if (j.cmd_valid && j.turns_ok && j.state == STATE_ON) {
                        const float tgt_motor = (j.cmd_deg + 360.0f * j.turns) * j.ratio * 100.0f;
                        const int32_t tgt = (int32_t)constrain_float(tgt_motor, -2.0e9f, 2.0e9f);
                        const uint16_t spd = (uint16_t)constrain_float(spd_out * j.ratio, 1.0f, 65535.0f);
                        uint8_t *p = out[nout++];
                        p[0] = LKJ_CMD_POS_SPEED;
                        p[1] = 0;
                        p[2] = spd & 0xFF;
                        p[3] = spd >> 8;
                        p[4] = tgt & 0xFF;
                        p[5] = (tgt >> 8) & 0xFF;
                        p[6] = (tgt >> 16) & 0xFF;
                        p[7] = (tgt >> 24) & 0xFF;
                    }
                }
            }
            for (uint8_t k = 0; k < nout; k++) {
                if (!send(node, out[k])) {
                    WITH_SEMAPHORE(sem);
                    joints[i].tx_fail++;
                }
            }
        }
    }
}

namespace AP {
AP_LKJoint *lkjoint()
{
    return AP_LKJoint::get_singleton();
}
};

#endif // AP_LKJOINT_ENABLED
