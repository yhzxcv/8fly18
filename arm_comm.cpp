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
// 初始化
// ============================================================
void arm_comm_init() {
    // Serial2.begin(115200) 已在 initHardware() 中调用
    arm_state.moving = false;
    arm_state.auto_active = false;
    arm_state.fresh = false;
    last_cmd = 0xFF;
    cmd_pending = false;
}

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

void arm_send_fan_ctrl(uint8_t arm_num, uint16_t throttle) {
    uint8_t p[3];
    p[0] = arm_num;
    memcpy(&p[1], &throttle, 2);
    arm_send_frame(ARM_CMD_FAN_CTRL, p, 3);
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
                    // payload v3 (18 bytes):
                    // [moving:1][auto:1][fan1:2][fan2:2][fsr:2][laser:2][arm1:4][arm2:4]
                    if (p_len >= 18) {
                        arm_state.moving      = p_buf[0];
                        arm_state.auto_active = p_buf[1];
                        memcpy(&arm_state.fan_throttle[0], &p_buf[2], 2);
                        memcpy(&arm_state.fan_throttle[1], &p_buf[4], 2);
                        arm_state.fsr[0]      = p_buf[6];
                        arm_state.fsr[1]      = p_buf[7];
                        memcpy(&arm_state.laser_distance, &p_buf[8], 2);
                        for (int i = 0; i < 4; i++) {
                            arm_state.angles_arm1[i] = p_buf[10 + i];
                            arm_state.angles_arm2[i] = p_buf[14 + i];
                        }
                        arm_state.fresh = true;
                    } else if (p_len >= 16) {
                        // 向后兼容 v2 (无激光数据)
                        arm_state.moving      = p_buf[0];
                        arm_state.auto_active = p_buf[1];
                        memcpy(&arm_state.fan_throttle[0], &p_buf[2], 2);
                        memcpy(&arm_state.fan_throttle[1], &p_buf[4], 2);
                        arm_state.fsr[0]      = p_buf[6];
                        arm_state.fsr[1]      = p_buf[7];
                        arm_state.laser_distance = 0;
                        for (int i = 0; i < 4; i++) {
                            arm_state.angles_arm1[i] = p_buf[8 + i];
                            arm_state.angles_arm2[i] = p_buf[12 + i];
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

// ============================================================
// 串口命令解析 (从 FC USB 串口手动发指令给 Arm)
// 在 loop() 中调用，非阻塞
// ============================================================
void arm_handle_serial() {
    static char  cmd_buf[64];
    static uint8_t cmd_idx = 0;

    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (cmd_idx == 0) continue;  // 空行跳过

            cmd_buf[cmd_idx] = '\0';
            cmd_idx = 0;

            // ---- 解析命令 ----
            char* token = strtok(cmd_buf, " ");
            if (!token) continue;

            // --- home ---
            if (strcmp(token, "home") == 0) {
                arm_request_home();
                Serial.println("[ARM] Sent HOME");
            }
            // --- auto ---
            else if (strcmp(token, "auto") == 0) {
                arm_request_auto();
                Serial.println("[ARM] Sent AUTO_START");
            }
            // --- stop ---
            else if (strcmp(token, "stop") == 0) {
                arm_request_stop();
                Serial.println("[ARM] Sent STOP");
            }
            // --- fan <arm> <throttle> ---
            else if (strcmp(token, "fan") == 0) {
                char* arg1 = strtok(NULL, " ");
                char* arg2 = strtok(NULL, " ");
                if (arg1 && arg2) {
                    uint8_t arm = atoi(arg1);
                    uint16_t t  = atoi(arg2);
                    if ((arm == 1 || arm == 2) && t <= 2000) {
                        arm_send_fan_ctrl(arm, t);
                        Serial.print("[ARM] Sent FAN_CTRL arm");
                        Serial.print(arm); Serial.print(" thr=");
                        Serial.println(t);
                    } else {
                        Serial.println("Usage: fan <1|2> <throttle 0-2000>");
                    }
                } else {
                    Serial.println("Usage: fan <1|2> <throttle 0-2000>");
                }
            }
            // --- j1 <a1> <a2> <a3> --- (theta4 自动计算)
            else if (strcmp(token, "j1") == 0) {
                float a[4];
                bool ok = true;
                for (int i = 0; i < 3; i++) {
                    char* arg = strtok(NULL, " ");
                    if (!arg) { ok = false; break; }
                    a[i] = atof(arg);
                }
                if (ok) {
                    a[3] = -(a[1] + a[2]);  // 运动学约束: theta4 = -(theta2+theta3)
                    arm_send_move_joint(1, a[0], a[1], a[2], a[3]);
                    Serial.print("[ARM] Sent MOVE_JOINT arm1: ");
                    Serial.print(a[0]); Serial.print(" ");
                    Serial.print(a[1]); Serial.print(" ");
                    Serial.print(a[2]); Serial.print(" [auto a4=");
                    Serial.print(a[3]); Serial.println("]");
                } else {
                    Serial.println("Usage: j1 <a1> <a2> <a3>  (a4 auto = -(a2+a3))");
                }
            }
            // --- j2 <a1> <a2> <a3> --- (theta4 自动计算)
            else if (strcmp(token, "j2") == 0) {
                float a[4];
                bool ok = true;
                for (int i = 0; i < 3; i++) {
                    char* arg = strtok(NULL, " ");
                    if (!arg) { ok = false; break; }
                    a[i] = atof(arg);
                }
                if (ok) {
                    a[3] = -(a[1] + a[2]);  // 运动学约束: theta4 = -(theta2+theta3)
                    arm_send_move_joint(2, a[0], a[1], a[2], a[3]);
                    Serial.print("[ARM] Sent MOVE_JOINT arm2: ");
                    Serial.print(a[0]); Serial.print(" ");
                    Serial.print(a[1]); Serial.print(" ");
                    Serial.print(a[2]); Serial.print(" [auto a4=");
                    Serial.print(a[3]); Serial.println("]");
                } else {
                    Serial.println("Usage: j2 <a1> <a2> <a3>  (a4 auto = -(a2+a3))");
                }
            }
            // --- p1 <x> <y> <z> ---
            else if (strcmp(token, "p1") == 0) {
                float v[3];
                bool ok = true;
                for (int i = 0; i < 3; i++) {
                    char* arg = strtok(NULL, " ");
                    if (!arg) { ok = false; break; }
                    v[i] = atof(arg);
                }
                if (ok) {
                    arm_send_move_pose(1, v[0], v[1], v[2]);
                    Serial.print("[ARM] Sent MOVE_POSE arm1: ");
                    Serial.print(v[0]); Serial.print(" ");
                    Serial.print(v[1]); Serial.print(" ");
                    Serial.println(v[2]);
                } else {
                    Serial.println("Usage: p1 <x> <y> <z>");
                }
            }
            // --- p2 <x> <y> <z> ---
            else if (strcmp(token, "p2") == 0) {
                float v[3];
                bool ok = true;
                for (int i = 0; i < 3; i++) {
                    char* arg = strtok(NULL, " ");
                    if (!arg) { ok = false; break; }
                    v[i] = atof(arg);
                }
                if (ok) {
                    arm_send_move_pose(2, v[0], v[1], v[2]);
                    Serial.print("[ARM] Sent MOVE_POSE arm2: ");
                    Serial.print(v[0]); Serial.print(" ");
                    Serial.print(v[1]); Serial.print(" ");
                    Serial.println(v[2]);
                } else {
                    Serial.println("Usage: p2 <x> <y> <z>");
                }
            }
            // --- status / s ---
            else if (strcmp(token, "s") == 0 || strcmp(token, "status") == 0) {
                Serial.println("--- Arm Status ---");
                Serial.print("moving: ");      Serial.println(arm_state.moving ? "YES" : "NO");
                Serial.print("auto_active: "); Serial.println(arm_state.auto_active ? "YES" : "NO");
                Serial.print("cmd_pending: "); Serial.println(cmd_pending ? "YES" : "NO");
                Serial.print("fan1_throttle: ");Serial.println(arm_state.fan_throttle[0]);
                Serial.print("fan2_throttle: ");Serial.println(arm_state.fan_throttle[1]);
                Serial.print("FSR0: ");        Serial.println(arm_state.fsr[0] ? "PRESS" : "RELEASE");
                Serial.print("FSR1: ");        Serial.println(arm_state.fsr[1] ? "PRESS" : "RELEASE");
                Serial.print("Laser: ");       Serial.print(arm_state.laser_distance);
                                                Serial.println(" mm");
                Serial.print("Arm1 angles: ");
                for (int i = 0; i < 4; i++) { Serial.print(arm_state.angles_arm1[i]); Serial.print(" "); }
                Serial.println();
                Serial.print("Arm2 angles: ");
                for (int i = 0; i < 4; i++) { Serial.print(arm_state.angles_arm2[i]); Serial.print(" "); }
                Serial.println();
                Serial.println("-------------------");
            }
            // --- help ---
            else if (strcmp(token, "help") == 0 || strcmp(token, "h") == 0) {
                Serial.println(F("=== Arm Commands ==="));
                Serial.println(F("home           - 归零"));
                Serial.println(F("auto           - 自动工作序列"));
                Serial.println(F("stop           - 急停"));
                Serial.println(F("fan <1|2> <0-2000> - 涵道风扇油门"));
                Serial.println(F("j1 <a1..a3>    - Arm1 关节角度 (a4自动)"));
                Serial.println(F("j2 <a1..a3>    - Arm2 关节角度 (a4自动)"));
                Serial.println(F("p1 <x> <y> <z> - Arm1 末端坐标(m)"));
                Serial.println(F("p2 <x> <y> <z> - Arm2 末端坐标(m)"));
                Serial.println(F("s / status     - 查看 Arm 状态"));
                Serial.println(F("h / help       - 显示此帮助"));
            }
            else {
                Serial.print("Unknown: "); Serial.println(token);
                Serial.println("Type 'h' for help.");
            }
        } else {
            if (cmd_idx < sizeof(cmd_buf) - 1) {
                cmd_buf[cmd_idx++] = c;
            }
        }
    }
}
