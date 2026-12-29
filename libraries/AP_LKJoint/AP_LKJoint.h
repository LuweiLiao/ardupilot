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
  瓴控（苏州控越）CAN 关节电机驱动，协议《CAN通信协议 V2.4》

  把舵机功能（SRVn 的 output_scaled，厘度，已含反向和零位偏置）当作输出端角度，
  用 0xA4（多圈位置 + 速度限制）发给电机；解析回复得到实测角度、速度、电流、温度和故障。
  - 经典 CAN、11 位标准帧、DLC 8；请求 ID 0x140+节点，回复 0x140+节点（或 0x180+节点）
  - 普通命令的角度和速度都是电机侧，乘减速比 R
  - 上电先读 0x92 多圈角度，按"臂的角度在 ±180° 内"算出整圈修正，避免电机多圈计数和
    飞控不一致时转一整圈；读到角度之前不发运动指令
  - 从不发送 0x80/0x81（关闭/停止会让臂失去保持力矩）；电机为 OFF 且上锁时发 0x88 开启
 */
#pragma once

#include "AP_LKJoint_config.h"

#if AP_LKJOINT_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_CANManager/AP_CANSensor.h>
#include <AP_Param/AP_Param.h>

#define AP_LKJOINT_MAX_JOINTS 4

class AP_LKJoint;

class AP_LKJoint_Driver : public CANSensor
{
public:
    AP_LKJoint_Driver(AP_LKJoint &frontend);

    // 每路关节的状态。主线程写指令，驱动线程收发，用 sem 保护
    struct Joint {
        uint8_t  node;          // 节点 ID，0 不用
        float    cmd_deg;       // 输出端目标角
        bool     cmd_valid;
        float    ratio;         // 减速比 R
        bool     ratio_ok;
        uint16_t ratio_num;
        uint16_t ratio_den;
        int32_t  turns;         // 电机多圈坐标 = 飞控角度 + 360*turns（输出端）
        bool     turns_ok;
        float    multi_out_deg; // 电机多圈角度换算到输出端（电机坐标）
        bool     multi_ok;
        float    angle_deg;     // 实测输出端角度（飞控坐标）
        float    speed_dps;     // 实测输出端速度
        int16_t  iq;            // 原始电流 LSB
        int8_t   temp;
        uint8_t  state;         // 0 INIT 1 ERROR 2 OFF 3 ON 4 CALIBRATION，0xFF 未知
        uint16_t err;           // 故障字
        uint32_t last_rx_ms;
        uint32_t state_ms;
        uint32_t rx_count;
        uint32_t tx_fail;
        bool     turns_reset;   // 运行中检测到整圈不一致并重算过（报告给主线程）
        // 驱动线程内部
        uint32_t req_state_ms;
        uint32_t req_multi_ms;
        uint32_t req_ratio_ms;
        uint32_t req_enable_ms;
    } joints[AP_LKJOINT_MAX_JOINTS];

    FUNCTOR_TYPEDEF(ExtFrameHandler, void, const AP_HAL::CANFrame &);
    // Set the interval until the next call and return true when a frame is ready.
    FUNCTOR_TYPEDEF(ExtFrameProvider, bool, AP_HAL::CANFrame &, uint32_t &);
    bool register_ext_handler(ExtFrameHandler receive, ExtFrameProvider transmit);

    HAL_Semaphore sem;
    uint32_t ext_tx_ok;
    uint32_t ext_tx_fail;
    uint32_t joint_tx_ok;

    static constexpr uint8_t STATE_INIT  = 0;
    static constexpr uint8_t STATE_ERROR = 1;
    static constexpr uint8_t STATE_OFF   = 2;
    static constexpr uint8_t STATE_ON    = 3;
    static constexpr uint8_t STATE_UNKNOWN = 0xFF;

private:
    void handle_frame(AP_HAL::CANFrame &frame) override;
    void loop();
    bool send(uint8_t node, const uint8_t data[8]);
    void update_turns(Joint &j);

    AP_LKJoint &_frontend;
    ExtFrameHandler _ext_receive;
    ExtFrameProvider _ext_transmit;
};

class AP_LKJoint {
public:
    AP_LKJoint();

    CLASS_NO_COPY(AP_LKJoint);

    static const struct AP_Param::GroupInfo var_info[];

    void init();

    AP_LKJoint_Driver *driver() const { return _driver; }

    // SRV_Channels::push 调用：取舵机角交给驱动线程，写日志，报告状态变化
    void update();

    // 解锁前检查；没有启用（CAN_Dn_PROTOCOL 未设）时总是通过
    bool pre_arm_check(char *fail_msg, uint8_t fail_msg_len) const;

    // 实测输出端角度（度）；没有有效数据时返回 false
    bool get_angle_deg(uint8_t i, float &deg) const;
    // P1-V3-4: 严格检查 STATE_ON、无故障字且收包年龄 < max_age_ms 的实测输出端角度
    bool get_angle_deg_checked(uint8_t i, float &deg, uint32_t max_age_ms = 50U) const;
    bool get_angle_deg_for_func_checked(int16_t func, float &deg, uint32_t max_age_ms = 50U) const;
    bool has_unique_functions() const;

    static AP_LKJoint *get_singleton() { return _singleton; }

private:
    friend class AP_LKJoint_Driver;

    static AP_LKJoint *_singleton;

    AP_Int8  _node[AP_LKJOINT_MAX_JOINTS];
    AP_Int16 _func[AP_LKJOINT_MAX_JOINTS];
    AP_Float _ratio;
    AP_Int16 _rate_hz;
    AP_Float _spd_armed;
    AP_Float _spd_disarmed;
    AP_Float _err_max;
    AP_Float _angle_min[AP_LKJOINT_MAX_JOINTS];
    AP_Float _angle_max[AP_LKJOINT_MAX_JOINTS];
    AP_LKJoint_Driver *_driver;

    uint32_t _log_us;
    uint32_t _cans_log_ms;
    bool     _online[AP_LKJOINT_MAX_JOINTS];
    bool     _fault[AP_LKJOINT_MAX_JOINTS];
};

namespace AP {
    AP_LKJoint *lkjoint();
};

#endif // AP_LKJOINT_ENABLED
