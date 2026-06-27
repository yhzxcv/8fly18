#include "arm_comm.h"

// ============================================================
// 全局状态
// ============================================================
ArmState arm_state;

// 命令追踪
static uint8_t  last_cmd       = 0xFF;
static bool     cmd_pending    = false;
static unsigned long cmd_sent_time = 0;

#define CMD_TIMEOUT_MS  5000   // 舵机移动可能较慢，5秒超时

// ============================================================
// 响应解析状态机
// ============================================================
static uint8_t  p_state = 0;
static uint8_t  p_idx   = 0;
static uint8_t  p_cmd   = 0;
static uint8_t  p_len   = 0;
static uint8_t  p_buf[ARM_MAX_PAYLOAD];
static uint8_t  p_chk   = 0;
static bool     p_done  = false;   // 完整帧就绪

// ============================================================
// 发送帧
// ============================================================
static void arm_send_frame(uint8_t cmd, const uint8_t* payload, uint8_t len) {
    uint8_t chk = cmd ^ len;
    for (uint8_t i = 0; i < len; i++) chk ^= payload[i];

    Serial2.write(ARM_FRAME_H1);
    Serial2.write(ARM_FRAME_H2);
    Serial2.write(cmd);
    Serial2.write(len);
    if (len > 0) Serial2.write(payload, len);
    Serial2.write(chk);

    last_cmd    = cmd;
    cmd_pending = true;
    cmd_sent_time = millis();
}

// ============================================================
// 发送命令 (公开接口)
// ============================================================

void arm_send_home() {
    arm_send_frame(ARM_CMD_HOME, nullptr, 0);
}

void arm_send_move_joint(uint8_t arm_num, float a1, float a2, float a3, float a4) {
    uint8_t p[17];
    p[0] = arm_num;
    memcpy(&p[1],  &a1, 4);
    memcpy(&p[5],  &a2, 4);
    memcpy(&p[9],  &a3, 4);
    memcpy(&p[13], &a4, 4);
    arm_send_frame(ARM_CMD_MOVE_JOINT, p, 17);
}

void arm_send_move_pose(uint8_t arm_num, float x, float y, float z) {
    uint8_t p[13];
    p[0] = arm_num;
    memcpy(&p[1], &x, 4);
    memcpy(&p[5], &y, 4);
    memcpy(&p[9], &z, 4);
    arm_send_frame(ARM_CMD_MOVE_POSE, p, 13);
}

void arm_send_fan_ctrl(uint16_t throttle) {
    uint8_t p[2];
    memcpy(p, &throttle, 2);
    arm_send_frame(ARM_CMD_FAN_CTRL, p, 2);
}

void arm_send_auto_start() {
    arm_send_frame(ARM_CMD_AUTO_START, nullptr, 0);
}

void arm_send_stop() {
    arm_send_frame(ARM_CMD_STOP, nullptr, 0);
    // STOP 不阻塞后续命令
    cmd_pending = false;
}

// ============================================================
// 解析响应 (逐字节状态机)
// 返回 true 表示完整帧就绪 (frame data in p_cmd/p_buf/p_len)
// ============================================================
static bool arm_parse_byte(uint8_t b) {
    switch (p_state) {
        case 0:
            if (b == ARM_FRAME_H1) p_state = 1;
            break;
        case 1:
            if (b == ARM_FRAME_H2) { p_state = 2; p_chk = 0; }
            else if (b != ARM_FRAME_H1) p_state = 0;
            break;
        case 2:
            p_cmd = b;
            p_chk ^= b;
            p_state = 3;
            break;
        case 3:
            p_len = b;
            p_chk ^= b;
            if (p_len > ARM_MAX_PAYLOAD) { p_state = 0; }
            else if (p_len == 0) { p_state = 4; }
            else { p_state = 5; p_idx = 0; }
            break;
        case 4:   // 等待校验 (无负载)
            if (p_chk == b) {
                // 帧有效
                p_state = 0;
                return true;
            }
            p_state = 0;  // 校验失败，丢弃
            break;
        case 5:   // 读负载
            p_buf[p_idx++] = b;
            p_chk ^= b;
            if (p_idx >= p_len) p_state = 4;  // 去等校验
            break;
    }
    return false;
}

// ============================================================
// 处理接收 (每50Hz周期调用)
// ============================================================
void arm_process_response() {
    while (Serial2.available()) {
        uint8_t b = Serial2.read();
        if (arm_parse_byte(b)) {
            // 收到完整帧
            switch (p_cmd) {
                case ARM_RSP_ACK:
                    cmd_pending = false;
                    break;

                case ARM_RSP_DONE:
                    cmd_pending = false;
                    break;

                case ARM_RSP_ERROR:
                    if (p_len >= 1) {
                        // 记录错误码
                    }
                    cmd_pending = false;
                    break;

                case ARM_RSP_STATUS:
                    if (p_len >= 14) {
                        arm_state.moving      = p_buf[0];
                        arm_state.auto_active = p_buf[1];
                        memcpy(&arm_state.fan_throttle, &p_buf[2], 2);
                        arm_state.fsr[0]      = p_buf[4];
                        arm_state.fsr[1]      = p_buf[5];
                        for (int i = 0; i < 4; i++) {
                            arm_state.angles_arm1[i] = p_buf[6 + i];
                            arm_state.angles_arm2[i] = p_buf[10 + i];
                        }
                        arm_state.fresh = true;
                    }
                    break;
            }
        }
    }

    // 命令超时检测
    if (cmd_pending && (millis() - cmd_sent_time > CMD_TIMEOUT_MS)) {
        cmd_pending = false;
    }
}

// ============================================================
// 便捷请求函数 (供 8fly18.ino 调用)
// ============================================================

bool arm_is_busy() {
    return cmd_pending;
}

void arm_request_home() {
    if (!cmd_pending) arm_send_home();
}

void arm_request_auto() {
    if (!cmd_pending) arm_send_auto_start();
}

void arm_request_stop() {
    arm_send_stop();    // STOP 始终立即发送
}
