#ifndef ARM_COMM_H
#define ARM_COMM_H

#include <Arduino.h>

// ============================================================
// 协议常量 (与 arm_protocol.h 保持一致)
// ============================================================
#define ARM_FRAME_H1    0xAA
#define ARM_FRAME_H2    0x55
#define ARM_MAX_PAYLOAD 32

// 下行命令
#define ARM_CMD_HOME        0x01
#define ARM_CMD_MOVE_JOINT  0x02
#define ARM_CMD_MOVE_POSE   0x03
#define ARM_CMD_FAN_CTRL    0x04
#define ARM_CMD_AUTO_START  0x05
#define ARM_CMD_STOP        0x06

// 上行响应
#define ARM_RSP_ACK          0x80
#define ARM_RSP_STATUS       0x81
#define ARM_RSP_DONE         0x82
#define ARM_RSP_ERROR        0x83

// 错误码
#define ARM_ERR_NONE            0x00
#define ARM_ERR_ANGLE_OUT_RANGE 0x01
#define ARM_ERR_IK_NO_SOLUTION  0x02
#define ARM_ERR_TIMEOUT         0x03
#define ARM_ERR_BUSY            0x04

// ============================================================
// Arm 状态 (从 RSP_STATUS 解析)
// ============================================================
struct ArmState {
    bool moving;
    bool auto_active;
    uint16_t fan_throttle[2];  // [0]=Arm1, [1]=Arm2
    bool fsr[2];
    uint16_t laser_distance; // VL53L1X 激光测距 (mm)
    int8_t angles_arm1[4];   // 角度 (度, -127~127)
    int8_t angles_arm2[4];
    bool fresh;               // 是否有新数据
};

extern ArmState arm_state;

// ============================================================
// 函数声明
// ============================================================

// 初始化 (调用 Serial2.begin)
void arm_comm_init();

// ---- 发送命令 ----
void arm_send_home();
void arm_send_move_joint(uint8_t arm_num, float a1, float a2, float a3, float a4);
void arm_send_move_pose(uint8_t arm_num, float x, float y, float z);
void arm_send_fan_ctrl(uint8_t arm_num, uint16_t throttle);
void arm_send_auto_start();
void arm_send_stop();

// 处理接收到的响应 (50Hz调用)
void arm_process_response();

// 发送心跳 (可定期调用以检测通信健康)
void arm_send_heartbeat();

// ============================================================
// 便捷请求函数 (供 8fly18.ino 直接调用)
// ============================================================
bool arm_is_busy();         // 是否正在等待响应
void arm_request_home();    // 请求归零
void arm_request_auto();    // 请求自动工作序列
void arm_request_stop();    // 请求急停

// ============================================================
// 决策逻辑 (50Hz调用, 在状态机之后)
// ============================================================
void arm_decision_logic();

// ============================================================
// 串口命令解析 (从 FC USB 串口手动发指令给 Arm)
// ============================================================
void arm_handle_serial();

#endif
