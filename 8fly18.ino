// ============================================================
// 8fly飞控 - 定位悬停功能 (保护/校准/飞行/定高定点状态)
// 功能：四轴无人机姿态稳定控制、遥控响应、T265定位
// 硬件：Arduino Mega2560 + MPU6050 + 4电机 + 遥控接收器 + T265(RPi)
// 预留 Serial2 用于机械臂子模块通信
// ============================================================

// 上电默认：进入 PROTECT 保护状态，电机锁死。
// 解锁进入待飞：将油门（Ch2）拉最低，偏航（Ch3）推最右，横滚（Ch0）和俯仰（Ch1）拉最左，保持 0.5 秒。
// 进行校准：在 INIT 待飞状态下，将偏航（Ch3）拉最左，保持 0.5 秒。系统会自动读取当前角度并保存为零偏，随后自动回到 INIT 状态。
// 起飞：推油门即可起飞。
// 飞行校准：在 FLY 飞行状态下，将偏航（Ch3）拉最左，保持 0.04 秒后进入飞行校准状态并保持；将偏航（Ch3）推至大于 1150，保持 0.04 秒后返回飞行状态。
// 定高定点：在 FLY 飞行状态下，将偏航（Ch3）推最右，保持 0.04 秒后进入定高定点状态，前 2 秒除拉低油门回保护状态外不响应其他切换；再次将偏航（Ch3）推最右，保持 0.04 秒后返回飞行状态。

#include <Wire.h>
#include <EnableInterrupt.h>
#include "pid.h"
#include "AttitudeEstimator.h"
#include "T265Receiver.h"
#include "arm_comm.h"

// ============================================================
// 1. 硬件引脚与宏定义
// ============================================================
#define PIN_ROLL     10
#define PIN_PITCH    11
#define PIN_THROTTLE 12
#define PIN_YAW      13

#define PIN_MOTOR_LU 32
#define PIN_MOTOR_RU 30
#define PIN_MOTOR_RD 31 
#define PIN_MOTOR_LD 33

#define ESC_MIN_PWM 1000
#define ESC_MAX_PWM 2000
#define ESC_ARM_PWM 1000

// ========== 新增：飞行校准相关宏定义 ==========
#define RC_DEADBAND 50        // 遥控器摇杆死区 (±50us，避免回中误触发)
#define TRIM_STEP 0.02f       // 微调步长 (50Hz任务下，每周期调整0.05°，速度适中)
#define MAX_TRIM_ANGLE 3.0f   // 最大微调范围 ±3°

// ========== 【前馈控制】重心偏移补偿 (直接注入混控) ==========
// 物理含义：正值 = 该轴正方向一侧电机获得更多基础油门
//   ff_roll  > 0 → 机体右侧(RU,RD)多出力 → 补偿重心偏右
//   ff_pitch > 0 → 机体前侧(LU,RU)多出力 → 补偿重心偏前
// 单位：PWM脉宽 (us)，与 rollOut/pitchOut 同量纲
// 标定方法：悬停时观察角度环 I 项稳态值，取反后填入此处
#define FF_ROLL   0.0f        // 横滚前馈 (暂设0，待标定)
#define FF_PITCH  0.0f        // 俯仰前馈 (暂设0，待标定)


// ============================================================
// 定义状态枚举类 (Enum Class)
// ============================================================
enum class FlightState {
    PROTECT,  // 保护状态 (默认，最高优先级)
    INIT,     // 待起飞状态
    CALIBRATE,// 校准状态
    FLY,       // 飞行状态
    FLY_CALIBRATE, // 飞行校准状态
    HOLD_POSITION  // 定高定点状态
};

// ============================================================
// 定位数据源：T265 (通过RPi Serial1)
// ============================================================

// ============================================================
// 2. 全局变量
// ============================================================

// ====================== 核心状态机逻辑 (50Hz驱动) ======================
int state_counter = 0; // 状态机计数器，50Hz下每加1代表20ms
FlightState state = FlightState::PROTECT; // 默认保护状态
unsigned long state_timer = 0;             // 用于状态切换计时
bool calibration_done = false;              // 确保校准只执行一次的标志位
bool HOLD_POSITION_return_lock = false; // 定高定点返回飞行的锁定标志，防止重复切换(2秒内)
bool FLY_CALIBRATE_return_lock = false; // 飞行校准返回飞行的锁定标志，防止重复切换(2秒内)

// 校准后的零偏变量 (初始化为默认值)
float calib_roll_offset = -1.08f;
float calib_pitch_offset = -1.89f;
// ========== 新增：飞行校准微调零偏变量 ==========
float fly_calib_roll_offset = 0.0f;    // 飞行中横滚微调零偏 (±3°限制)
float fly_calib_pitch_offset = 0.0f;   // 飞行中俯仰微调零偏 (±3°限制)


// ============================================================
// 200Hz定时器中断 全局变量(核心变量池)
// ============================================================
volatile uint16_t freqTick = 1;  // 核心频率控制变量，volatile必须加（中断修改+主循环读取）
volatile bool flag_200Hz = false;        // 200Hz 任务标志位
volatile bool flag_100Hz = false;        // 100Hz 任务标志位
volatile bool flag_50Hz = false;         // 50Hz 任务标志位
volatile bool flag_25Hz = false;         // 25Hz 任务标志位

// 遥控器数据
volatile int receiver_input[4] = {1500, 1500, 1000, 1500};
unsigned long timer_roll, timer_pitch, timer_throttle, timer_yaw;

//期望位置数据
float target_X_Position = 0.0f; // 期望X轴位置 (单位: 米)
float target_Y_Position = 0.0f; // 期望Y轴位置 (单位: 米)
float target_Height = 0.0f; // 期望高度 (单位: 米)
//期望速度数据
float target_X_Speed = 0.0f; // 期望X轴速度 (单位: m/s)
float target_Y_Speed = 0.0f; // 期望Y轴速度 (单位: m/s)
float target_Height_Speed = 0.0f; // 期望高度速度 (单位: m/s)
//期望加速度数据
float target_X_Accel = 0.0f; // 期望X轴加速度 (单位: m/s²)
float target_Y_Accel = 0.0f; // 期望Y轴加速度 (单位: m/s²)

// 姿态数据
float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
float gx = 0.0f, gy = 0.0f, gz = 0.0f;  //这里是100Hz读取的陀螺仪角速度数据，单位是°/s
float Raw_rollRate = 0.0f, Raw_pitchRate = 0.0f;  // 这里是100Hz读取的陀螺仪原始角速度数据，单位是°/s
// 这里是200hz读取的陀螺仪角速度数据，单位是°/s
float rollRate_200hz = 0.0f, pitchRate_200hz = 0.0f, yawRate_200hz = 0.0f;

// PID控制器
PIDController pidController;
float rollOut,pitchOut,yawOut;

//定高定点状态相关变量
int hold_base_throttle = 1000; // 定高基础油门，进入状态时锁存
int hold_throttle = 1000; // 定高当前油门，根据PID输出调整
bool is_hold_throttle_initialized = false; // 定高油门是否已初始化的标志

// 期望姿态
float targetRoll = 0.0f, targetPitch = 0.0f, targetYaw = 0.0f;
float targetRollRate = 0.0f, targetPitchRate = 0.0f, targetYawRate = 0.0f;

// 电机输出
int ESC_PWM[4] = {ESC_MIN_PWM, ESC_MIN_PWM, ESC_MIN_PWM, ESC_MIN_PWM};

// ============================================================
// t265 定位数据
T265Receiver t265;
float t265_X,t265_Y,t265_Z;
float t265_qw,t265_qx,t265_qy,t265_qz;
float t265_roll,t265_pitch,t265_yaw;

// ============================================================
// 3. 函数前置声明
// ============================================================
void initTimer5_200Hz(); // Timer5 200Hz中断初始化
void initHardware();
void initESC();
void pwmReceiveRoll();
void pwmReceivePitch();
void pwmReceiveThrottle();
void pwmReceiveYaw();
void read_IMU_Rate(); // 读取角速度数据
void read_IMU_Angle(); // 读取角度数据
void readT265();
void cal_Height_PID();
void read_remote_control();
void calculateAnglePID();
void calculateRatePID();
void escCtrl(int throttle, float rollCORR, float pitchCORR, float yawCORR);
void setAllMotorsHigh();
void setAllMotorsLow();
void debugPrint();

// ============================================================
// 4. Setup() 初始化
// ============================================================
void setup() {
    Serial.begin(921600);
    Serial1.begin(115200);
    Serial.println("Initializing...");

    initHardware();
    initESC();
    SetupMPU6050();

    arm_comm_init();   // 机械臂通信状态初始化

    pidController.cleanRollPIDData();
    pidController.cleanPitchPIDData();
    pidController.cleanYawPIDData();

    initTimer5_200Hz();

    Serial.println("Ready! System in PROTECT mode.");
  	delay(100);
}

// ============================================================
// 5. Loop() 主循环
// ============================================================
void loop() {

    // ---- 串口命令 (非阻塞, 每次循环都检查) ----
    arm_handle_serial();

    // ====================== 200Hz 任务 (每5ms执行1次) ======================
    if(flag_200Hz) 
    {
        // long loop_timer = micros();
        flag_200Hz = false; // 【关键】执行完立即清零

        // 读取陀螺仪角速度数据 (200Hz)，并进行低通滤波
        read_IMU_Rate();

        // 内环：角速度环PID计算
        calculateRatePID();

        //获取PID输出
        rollOut = pidController.getRollCorrect(PIDController::RATE);
        pitchOut = pidController.getPitchCorrect(PIDController::RATE);
        yawOut = pidController.getYawCorrect(PIDController::RATE);
        // Serial.print(rollOut);Serial.print(",");Serial.print(pitchOut);Serial.print(",");Serial.println(yawOut);

        rollOut = constrain(rollOut, -300.0f, 300.0f);
        pitchOut = constrain(pitchOut, -300.0f, 300.0f);
        yawOut = constrain(yawOut, -370.0f, 370.0f);

        switch (state) {
            case FlightState::FLY:
            {
                //电机操控
                escCtrl(receiver_input[2], rollOut, pitchOut, yawOut);
                break;
            }
            case FlightState::FLY_CALIBRATE:
            {
                escCtrl(receiver_input[2], rollOut, pitchOut, yawOut);
                break;
            }
            case FlightState::HOLD_POSITION:
            {
                if(is_hold_throttle_initialized)
                {
                    escCtrl(hold_throttle, rollOut, pitchOut, yawOut);
                }
                else
                {
                    escCtrl(receiver_input[2], rollOut, pitchOut, yawOut);
                }
                break;
            }
            default:
            {
                // 待机/保护/校准状态：电机最低转速
                escCtrl(1000, 0, 0, 0);
                break;
            }
        }
        // while (micros() - loop_timer < 5000)
        // {
        //     Serial.println(6);
        // }
    }
        
    // ====================== 100Hz 任务 (每10ms执行1次) ======================
    if(flag_100Hz) 
    {
        flag_100Hz = false; // 【关键】执行完立即清零

        // 姿态解算 (使用校准后的零偏)
        read_IMU_Angle();

        //外环：角度环PID计算
        calculateAnglePID();
    }

    // ====================== 50Hz 任务 (每20ms执行1次) ======================
    if(flag_50Hz) 
    {
        flag_50Hz = false; // 【关键】执行完立即清零，防止重复执行

        // ========== 调整顺序：先读取遥控指令，再处理状态机 ==========
        // 确保状态机内设置的targetRoll/targetPitch不会被遥控数据覆盖
        read_remote_control();

        //读取T265定位数据
        readT265();

        // ====================== 核心状态机逻辑 (50Hz驱动) ======================
        // 条件满足计数器+1，不满足归零，>=25则代表0.5秒到了       
        switch (state) {
            // ---------------------------------------------------------
            // 状态 1: 保护状态 (最高优先级)
            // 解锁条件: Ch2<1100, Ch3>1900, Ch0<1100, Ch1<1100 保持 0.5秒 (25次)
            // ---------------------------------------------------------
            case FlightState::PROTECT: {
                bool isUnlockCond = (receiver_input[2] < 1100) && 
                                    (receiver_input[3] > 1900) && 
                                    (receiver_input[0] < 1100) && 
                                    (receiver_input[1] < 1100);
                if (isUnlockCond) {
                    state_counter++;
                    if (state_counter >= 25) {
                        state = FlightState::INIT;
                        state_counter = 0;
                        Serial.println("UNLOCKED: Entering INIT (Standby) state.");
                    }
                } else {
                    state_counter = 0; // 条件不满足，重置计数器
                }
                break;
            }

            // ---------------------------------------------------------
            // 状态 2: 待起飞状态
            // 逻辑1: 油门 > 1150 -> 起飞
            // 逻辑2: Ch3 (Yaw) < 1100 保持 0.5秒 (25次) -> 进入校准
            // ---------------------------------------------------------
            case FlightState::INIT: {
                // 检查进入校准的指令 (Yaw向左打满)
                if (receiver_input[3] < 1100) {
                    state_counter++;
                    if (state_counter >= 2) { //0.04秒后进入校准状态，快速响应
                        state = FlightState::CALIBRATE;
                        state_counter = 0;
                        calibration_done = false; // 重置校准标志
                        Serial.println("COMMAND: Entering CALIBRATION state.");
                    }
                } else {
                    state_counter = 0; // 摇杆回中，重置校准计时
                    
                    // 正常起飞逻辑
                    if (receiver_input[2] > 1150) {
                        state = FlightState::FLY;
                        Serial.println("Taking off!");
                    }
                }
                break;
            }

            // ---------------------------------------------------------
            // 状态 3: 校准状态 (保持不变)
            // ---------------------------------------------------------
            case FlightState::CALIBRATE: {
                state_counter++;
                if (!calibration_done) {
                    calib_roll_offset += roll;
                    calib_pitch_offset += pitch;
                    calibration_done = true;
                    
                    Serial.print("Calibration Finished! Offsets -> R: ");
                    Serial.print(calib_roll_offset);
                    Serial.print(" , P: ");
                    Serial.println(calib_pitch_offset);
                }
                if(state_counter >= 100) { // 2秒后自动返回待飞状态
                    state_counter = 0;
                    state = FlightState::INIT;
                    Serial.println("Returning to INIT state.");
                }
                break;
            }

            // ---------------------------------------------------------
            // 状态 4: 飞行状态
            // 逻辑1: receiver_input[3]<1100 保持0.04s -> 飞行校准
            // 逻辑2: receiver_input[3]>1900 保持0.04s -> 定高定点
            // 逻辑3: 油门拉低 -> 回保护
            // ---------------------------------------------------------
            case FlightState::FLY: {
                // 最高优先级：检查是否直接回保护
                if (receiver_input[2] < 1100) {
                    state = FlightState::PROTECT;
                    state_counter = 0;
                    Serial.println("Landing... Entering PROTECT.");
                    break;
                }

                if(HOLD_POSITION_return_lock == true || FLY_CALIBRATE_return_lock == true) {
                    // 如果定高定点返回飞行的锁定标志位为真，说明刚从定高定点状态返回飞行状态.
                    // 同时如果飞行校准返回飞行的锁定标志位为真，说明刚从飞行校准状态返回飞行状态.
                    state_counter++;
                    if (state_counter >= 100) { // 2秒后解除锁定
                        HOLD_POSITION_return_lock = false;
                        FLY_CALIBRATE_return_lock = false;
                        state_counter = 0;
                        Serial.println("return lock released.");
                    }
                    break; // 在锁定期间不响应其他切换指令
                }
                // 检查进入飞行校准 (Ch3 < 1100)
                else if (receiver_input[3] < 1100 && !FLY_CALIBRATE_return_lock) {
                    state_counter++;
                    if (state_counter >= 2) { // 0.04秒
                        state = FlightState::FLY_CALIBRATE;
                        state_counter = 0;
                        Serial.println("Entering FLY_CALIBRATE state.");
                    }
                }
                // 检查进入定高定点 (Ch3 > 1900)
                else if (receiver_input[3] > 1900 && !HOLD_POSITION_return_lock) {
                    state_counter++;
                    if (state_counter >= 2) { // 0.04秒
                        state = FlightState::HOLD_POSITION;
                        state_counter = 0;
                        Serial.println("Entering HOLD_POSITION state.");
                    }
                }
                else {
                    state_counter = 0; // 摇杆居中，重置计数
                }
                break;
            }

            // ---------------------------------------------------------
            // 状态 5: 飞行校准状态
            // 逻辑: receiver_input[3]<1100 保持0.04s -> 返回飞行
            // ---------------------------------------------------------
            case FlightState::FLY_CALIBRATE: {
                // 最高优先级：检查是否直接回保护
                if (receiver_input[2] < 1100) {
                    state = FlightState::PROTECT;
                    state_counter = 0;
                    Serial.println("Emergency Landing! Fly trim reset to 0.");
                    break;
                }

                // 检查返回飞行状态 (Ch3 < 1100)
                if(state_counter < 100) { // 前2秒内，允许调整飞行零偏，但不响应切换回飞行状态的指令
                    state_counter++;
                }
                else if (receiver_input[3] < 1100) { // 锁定解除，检查返回飞行状态指令
                    state_counter++;
                    if(state_counter >= 102) {  //保持0.04s
                        state = FlightState::FLY;
                        state_counter = 0;
                        FLY_CALIBRATE_return_lock = true; // 设置返回飞行的锁定标志，防止重复切换
                        Serial.println("Returning to FLY state.");
                        Serial.println("=====================================");
                        Serial.println("Exited FLY_CALIBRATE mode!");
                        Serial.print("Final Trim -> R: ");
                        Serial.print(fly_calib_roll_offset, 2);
                        Serial.print("° , P: ");
                        Serial.print(fly_calib_pitch_offset, 2);
                        Serial.println("°");
                        Serial.println("=====================================");
                    }
                }
                else {
                    state_counter = 100; // 锁定解除，等待返回飞行指令，重置计数器为100，避免误触发
                }

                // ====================== 核心：摇杆调整零偏 ======================
                // ========== 新增：只有摇杆明显偏离中点才响应 (避免遥控器中点误差) ==========
                // 激活条件：Roll > 1550 或 < 1450；Pitch > 1550 或 < 1450
                bool roll_active = (receiver_input[0] > 1550) || (receiver_input[0] < 1450);
                bool pitch_active = (receiver_input[1] > 1550) || (receiver_input[1] < 1450);

                // 计算摇杆偏离中立点的数值 (1500为中立点)
                int roll_offset = receiver_input[0] - 1500;
                int pitch_offset = -(receiver_input[1] - 1500);

                // 1. Roll轴零偏调整
                if(roll_active) { // 只有激活时才调整
                    // 摇杆量归一化到 -1 ~ 1，控制调整速度
                    float trim_factor = (float)roll_offset / 500.0f;
                    // 累加微调值
                    fly_calib_roll_offset += trim_factor * TRIM_STEP;
                    // 严格限制在 ±3° 范围内
                    fly_calib_roll_offset = constrain(fly_calib_roll_offset, -MAX_TRIM_ANGLE, MAX_TRIM_ANGLE);
                }

                // 2. Pitch轴零偏调整
                if(pitch_active) { // 只有激活时才调整
                    float trim_factor = (float)pitch_offset / 500.0f;
                    fly_calib_pitch_offset += trim_factor * TRIM_STEP;
                    fly_calib_pitch_offset = constrain(fly_calib_pitch_offset, -MAX_TRIM_ANGLE, MAX_TRIM_ANGLE);
                }

                // ====================== 固定目标角度为0 ======================
                // 进入校准模式后，摇杆不再控制飞机姿态，仅调整零偏，飞机保持水平悬停
                targetRoll = 0.0f;
                targetPitch = 0.0f;
                targetYaw = 0.0f;

                // ====================== 串口调试打印 (500ms一次，避免刷屏) ======================
                static int trim_print_counter = 0;
                trim_print_counter++;
                if(trim_print_counter >= 25) {
                    Serial.print("Fly Trim | R: ");
                    Serial.print(fly_calib_roll_offset, 2);
                    Serial.print("° | P: ");
                    Serial.print(fly_calib_pitch_offset, 2);
                    Serial.print("° | Max: ±");
                    Serial.print(MAX_TRIM_ANGLE);
                    Serial.print("° | Active: R=");
                    Serial.print(roll_active ? "YES" : "NO"); // 打印是否激活
                    Serial.print("/P=");
                    Serial.print(pitch_active ? "YES" : "NO");
                    Serial.println("°");
                    trim_print_counter = 0;
                }
                break;
            }

            // ---------------------------------------------------------
            // 状态 6: 定高定点状态
            // 逻辑: 前2秒锁定，不响应切换。2秒后，再次Ch3>1900保持0.04s -> 返回飞行
            // ---------------------------------------------------------
            case FlightState::HOLD_POSITION: {
                // 最高优先级：检查是否直接回保护 (任何时候都有效)

                if (receiver_input[2] < 1100) {
                    state = FlightState::PROTECT;
                    state_counter = 0;
                    Serial.println("Emergency Landing... Entering PROTECT.");
                    break;
                }

                if(state_counter == 0) {
                    // 1. 锁存T265当前瞬时位置为目标位置
                    target_X_Position = t265_X;
                    target_Y_Position = t265_Y;

                    // 2. 锁存当前瞬时高度为目标高度
                    target_Height = t265_Z;
                    // 3. 锁存当前油门为定高基础油门
                    hold_base_throttle = receiver_input[2];
                    // 4. 清零PID积分项，避免手动飞行的历史积分干扰
                    // pidController.cleanPositionPIDData();
                    // pidController.cleanSpeedPIDData();
                    // pidController.cleanHeightPIDData();
                    pidController.cleanRollPIDData();
                    pidController.cleanPitchPIDData();
                    // 5. 串口打印锁存的目标值，方便调试
                    Serial.println("=====================================");
                    Serial.println("HOLD_POSITION: Target Locked!");
                    Serial.print("Target Pos X: "); Serial.print(target_X_Position, 3);
                    Serial.print("m | Y: "); Serial.print(target_Y_Position, 3); Serial.println("m");
                    Serial.print("Target Height: "); Serial.print(target_Height, 3); Serial.println("m");
                    Serial.println("=====================================");                    
                }

                // ========== 定高定点核心控制链路 ==========
                // 高度环计算：高度偏差 → 目标油门补偿
                cal_Height_PID();

                // ========== 覆盖目标角度，替换遥控输入 ==========
                // 速度环输出的输出除以10直接作为目标加速度，实现定点控制
                // 原因：小角度时加速度和速度的关系近似线性
                // target_X_Accel = -pidController.getSpeedXCorrect();
                // target_Y_Accel = -pidController.getSpeedYCorrect();

                // targetRoll = -target_Y_Accel / 10.0f;
                // targetPitch = target_X_Accel / 10.0f;

                // // 限制目标角度范围，避免失控
                // targetRoll = constrain(targetRoll, -3.0f, 3.0f);
                // targetPitch = constrain(targetPitch, -3.0f, 3.0f);
                
                // ========== 定高油门处理 ========== 
                // 基础油门 + 高度环输出，限幅在安全范围内
                hold_throttle = hold_base_throttle + (int)pidController.getHeightRateCorrect();
                hold_throttle = constrain(hold_throttle, 1100, 1800);
                is_hold_throttle_initialized = true; // 定高油门已初始化，可以开始使用

                // 判断2秒锁定是否解除
                if (state_counter < 100) { // 前2秒锁定
                    state_counter++;
                } 
                else { // 锁定解除，检查返回飞行状态指令
                    if (receiver_input[3] > 1900) {
                        state_counter++;
                        if (state_counter >= 102) { // 2秒后再保持0.04s
                            state = FlightState::FLY;
                            state_counter = 0;
                            HOLD_POSITION_return_lock = true; // 设置返回飞行的锁定标志，防止重复切换
                            is_hold_throttle_initialized = false; // 退出定高定点状态，重置定高油门初始化标志
                            targetRoll = 0.0f; // 返回飞行状态后，目标角度回归正常遥控输入控制
                            targetPitch = 0.0f;
                            Serial.println("Exiting HOLD_POSITION, returning to FLY.");
                        }
                    } else {
                        state_counter = 100; // 保持在锁定解除状态，等待下一次指令
                    }
                }
                break;
            }
        }
        // ---- 机械臂通信 ----
        arm_process_response();   // 处理 Arm 响应

        // ---- 机械臂决策逻辑 ----
        static bool arm_home_done = false;
        static bool arm_auto_done = false;

        switch (state) {
            case FlightState::PROTECT:
                if (!arm_home_done && !arm_is_busy()) {
                    arm_request_home();
                    arm_home_done = true;
                }
                arm_auto_done = false;
                break;

            case FlightState::INIT:
                if (!arm_home_done && !arm_is_busy()) {
                    arm_request_home();
                    arm_home_done = true;
                }
                arm_auto_done = false;
                break;

            case FlightState::FLY:
            case FlightState::FLY_CALIBRATE:
                arm_home_done = false;
                arm_auto_done = false;
                // 飞行中不操作机械臂 (安全)
                break;

            case FlightState::HOLD_POSITION:
                arm_home_done = false;
                // 定高定点稳定 3 秒后自动触发一次
                if (!arm_auto_done && state_counter > 150 && !arm_is_busy()) {
                    arm_request_auto();
                    arm_auto_done = true;
                }
                break;
        }

        //外环：角度环PID计算
        calculateAnglePID();

        //打印调试信息
        debugPrint();
    }
}

// ============================================================
// 6. 功能函数实现
// ============================================================

// (Timer中断部分代码保持不变，为节省篇幅此处省略，原样保留即可)
// ... (Timer5 初始化和 ISR 保持原样) ...

// ============================================================
// Timer5 200Hz中断（5ms触发一次）
// 主频16MHz，分频64，CTC模式
// 16MHz / 64 = 250kHz
// 250kHz / 1250 = 200Hz
// ============================================================
void initTimer5_200Hz() {
  cli(); 
  TCCR5A = 0;
  TCCR5B = 0;
  TCNT5  = 0;
  OCR5A = 1249;  // 计数从0开始，所以填1249

  TCCR5B |= (1 << WGM52);
  TCCR5B |= (1 << CS51) | (1 << CS50);
  TIMSK5 |= (1 << OCIE5A);
  sei(); 
}

// ============================================================
// 200Hz中断服务函数
// 功能：freqTick 1-200循环，用%2和%4置位标志位
// ============================================================
ISR(TIMER5_COMPA_vect) {
  freqTick++;
  if (freqTick > 200) {
    freqTick = 1;
  }

  // 200Hz：每1次中断置位一次（%1==0）
  if(freqTick % 1 == 0) {
    flag_200Hz = true;
  }


  // 100Hz：每2次中断置位一次（%2==0）
  if(freqTick % 2 == 0) {
    flag_100Hz = true;
  }

  // 50Hz：每4次中断置位一次（%4==0）
  if(freqTick % 4 == 0) {
    flag_50Hz = true;
  }

  // 25Hz：每8次中断置位一次（%8==0）
  if (freqTick % 8 == 0) {
    flag_25Hz = true;
  }
}

void initHardware() {

    Serial2.begin(115200); // 机械臂子模块通信

    // Serial3 空闲备用
    
    pinMode(PIN_ROLL, INPUT_PULLUP);
    pinMode(PIN_PITCH, INPUT_PULLUP);
    pinMode(PIN_THROTTLE, INPUT_PULLUP);
    pinMode(PIN_YAW, INPUT_PULLUP);

    // 【修复2】为每个引脚单独绑定中断函数，避免使用 arduinoInterruptedPin
    enableInterrupt(PIN_ROLL, pwmReceiveRoll, CHANGE);
    enableInterrupt(PIN_PITCH, pwmReceivePitch, CHANGE);
    enableInterrupt(PIN_THROTTLE, pwmReceiveThrottle, CHANGE);
    enableInterrupt(PIN_YAW, pwmReceiveYaw, CHANGE);

    pinMode(PIN_MOTOR_LU, OUTPUT);
    pinMode(PIN_MOTOR_RU, OUTPUT);
    pinMode(PIN_MOTOR_RD, OUTPUT);
    pinMode(PIN_MOTOR_LD, OUTPUT);

    Wire.begin();
    TWBR = 12;
}

void initESC() {
    Serial.println("Arming ESCs...");
    Serial.println("ESCs Armed.");
	Serial.println("电调校准完成(接下来111232为正确初始化代码,111为错误初始化代码)");
}

void read_IMU_Rate() {
    float Rate_roll, Rate_pitch, Rate_yaw;
    GetDataMPU6050Rate(Rate_roll, Rate_pitch, Rate_yaw);
    rollRate_200hz = 0.8f * rollRate_200hz + 0.2f * Rate_roll; // 200Hz角速度数据低通滤波
    pitchRate_200hz = 0.8f * pitchRate_200hz + 0.2f * Rate_pitch;
    yawRate_200hz = 0.8f * yawRate_200hz + 0.2f * Rate_yaw;

}

void read_IMU_Angle() {
    // 注意：这里使用了全局变量 calib_roll_offset 和 calib_pitch_offset
    GetDataMPU6050(roll, pitch, yaw, gx, gy, gz, Raw_rollRate, Raw_pitchRate, calib_roll_offset+fly_calib_roll_offset, calib_pitch_offset+fly_calib_pitch_offset);
}

void readT265(){   
    while (Serial1.available()) {
        t265.processByte(Serial1.read());
    }
    if (t265.valid) {
        t265_X = t265.pose.pos_x;
        t265_Y = t265.pose.pos_y;
        t265_Z = t265.pose.pos_z;
        
        t265_qw = t265.pose.quat_w;
        t265_qx = t265.pose.quat_x;
        t265_qy = t265.pose.quat_y;
        t265_qz = t265.pose.quat_z;
        
        t265_roll = t265.pose.roll;
        t265_pitch = t265.pose.pitch;
        t265_yaw = t265.pose.yaw;
    }
    // t265.checkTimeout();
    // t265.printPose();
    // t265.printStats();
}

void cal_Height_PID()
{
    // 用 T265 Z轴 替代 MTF02 高度数据
    static float last_t265_Z = 0.0f;
    static float t265_height_speed = 0.0f;
    static unsigned long last_cal_time = 0;
    static bool is_first_call = true;

    if (is_first_call) {
        last_t265_Z = t265_Z;
        last_cal_time = micros();
        is_first_call = false;
        return;
    }

    float dt = (micros() - last_cal_time) / 1000000.0f;
    last_cal_time = micros();

    float height_speed = (t265_Z - last_t265_Z) / dt;
    t265_height_speed = 0.3f * height_speed + 0.7f * t265_height_speed;
    last_t265_Z = t265_Z;

    pidController.calCurrentHeightPID(t265_Z, target_Height);
    target_Height_Speed = pidController.getHeightCorrect();
    pidController.calCurrentHeightRatePID(t265_height_speed, target_Height_Speed);
}

void read_remote_control() {
    int input_0 = receiver_input[0];
    if (input_0 > 1450 && input_0 < 1550) input_0 = 1500;
    targetRoll = (input_0 - 1500)/500.0f * 10.0f;

    int input_1 = receiver_input[1];
    if (input_1 > 1450 && input_1 < 1550) input_1 = 1500;
    targetPitch = -(input_1 - 1500)/500.0f * 10.0f;
    
    // targetRoll = (receiver_input[0] - 1500)/500.0f * 10.0f; // 【注意】加上 .0f 避免整数除法
    // targetPitch = -(receiver_input[1] - 1500)/500.0f * 10.0f;
    targetYaw = 0.0f;

    // // 使用 Arduino 内置的 constrain()
    // targetRoll = constrain(targetRoll, -10.0f, 10.0f);
    // targetPitch = constrain(targetPitch, -10.0f, 10.0f);
}

void calculateAnglePID() {
    pidController.calCurrentRollAnglePID(roll, targetRoll);
    pidController.calCurrentPitchAnglePID(pitch, targetPitch);
    pidController.calCurrentYawAnglePID(yaw, targetYaw);

    targetRollRate = pidController.getRollCorrect(PIDController::ANGLE);
    targetPitchRate = pidController.getPitchCorrect(PIDController::ANGLE);
    targetYawRate = pidController.getYawCorrect(PIDController::ANGLE);

    // int input_3 = receiver_input[3];
    // if (input_3 > 1450 && input_3 < 1550) input_3 = 1500;
    // targetYawRate = (input_3 - 1500)/500.0f * 20.0f;
}

void calculateRatePID(){
    pidController.calCurrentRollRatePID(rollRate_200hz, targetRollRate);
    pidController.calCurrentPitchRatePID(pitchRate_200hz, targetPitchRate);
    pidController.calCurrentYawRatePID(yawRate_200hz, targetYawRate);
}

void escCtrl(int throttle, float rollCORR, float pitchCORR, float yawCORR) {
    int temp;

    // constrain(yawCORR, -400, 400);

    // ========== 【前馈控制】混控矩阵 (X型四轴) ==========
    // 每个 temp 中额外包含 FF_ROLL / FF_PITCH 前馈项
    // 展开形式 (ESC_PWM = throttle - temp):
    //   LD(左后): throttle + roll - pitch + yaw - FF_ROLL - FF_PITCH
    //   RD(右后): throttle - roll - pitch - yaw + FF_ROLL - FF_PITCH
    //   RU(右前): throttle - roll + pitch + yaw + FF_ROLL + FF_PITCH
    //   LU(左前): throttle + roll + pitch - yaw - FF_ROLL + FF_PITCH
    if (state == FlightState::FLY){
        pitchCORR += 50;
    }

    temp = (int)(-rollCORR + pitchCORR - yawCORR + FF_ROLL + FF_PITCH);
    //temp = constrain(temp, -200, 200);
    ESC_PWM[0] = throttle - temp;
	ESC_PWM[0] = constrain(ESC_PWM[0], ESC_MIN_PWM, ESC_MAX_PWM);

    temp = (int)(rollCORR + pitchCORR + yawCORR - FF_ROLL + FF_PITCH);
    //temp = constrain(temp, -200, 200);
    ESC_PWM[1] = throttle - temp;
	ESC_PWM[1] = constrain(ESC_PWM[1], ESC_MIN_PWM, ESC_MAX_PWM);

    temp = (int)(rollCORR - pitchCORR - yawCORR - FF_ROLL - FF_PITCH);
    //temp = constrain(temp, -200, 200);
    ESC_PWM[2] = throttle - temp ;
	ESC_PWM[2] = constrain(ESC_PWM[2], ESC_MIN_PWM, ESC_MAX_PWM);

    temp = (int)(-rollCORR - pitchCORR + yawCORR + FF_ROLL - FF_PITCH);
    //temp = constrain(temp, -200, 200);
    ESC_PWM[3] = throttle - temp ;
    ESC_PWM[3] = constrain(ESC_PWM[3], ESC_MIN_PWM, ESC_MAX_PWM);



    unsigned long start_time = micros();
    unsigned long t0 = ESC_PWM[0] + start_time;
    unsigned long t1 = ESC_PWM[1] + start_time;
    unsigned long t2 = ESC_PWM[2] + start_time;
    unsigned long t3 = ESC_PWM[3] + start_time;

    setAllMotorsHigh();

    bool done0 = false, done1 = false, done2 = false, done3 = false;
    while (!done0 || !done1 || !done2 || !done3) {
        unsigned long now = micros();
        if (!done0 && now >= t0) {
            digitalWrite(PIN_MOTOR_LD, LOW);
            done0 = true;
        }
        if (!done1 && now >= t1) {
            digitalWrite(PIN_MOTOR_RD, LOW);
            done1 = true;
        }
        if (!done2 && now >= t2) {
            digitalWrite(PIN_MOTOR_RU, LOW);
            done2 = true;
        }
        if (!done3 && now >= t3) {
            digitalWrite(PIN_MOTOR_LU, LOW);
            done3 = true;
        }
    }
}

void setAllMotorsHigh() {
    digitalWrite(PIN_MOTOR_LU, HIGH);
    digitalWrite(PIN_MOTOR_RU, HIGH);
    digitalWrite(PIN_MOTOR_RD, HIGH);
    digitalWrite(PIN_MOTOR_LD, HIGH);
}

void setAllMotorsLow() {
    digitalWrite(PIN_MOTOR_LU, LOW);
    digitalWrite(PIN_MOTOR_RU, LOW);
    digitalWrite(PIN_MOTOR_RD, LOW);
    digitalWrite(PIN_MOTOR_LD, LOW);
}

// ============================================================
// 为每个通道单独写中断函数，彻底避开 arduinoInterruptedPin 问题
// ============================================================
void pwmReceiveRoll() {
    int pinState = digitalRead(PIN_ROLL);
    unsigned long now = micros();
    if (pinState == HIGH) {
        timer_roll = now;
    } else {
        receiver_input[0] = now - timer_roll;
    }
}

void pwmReceivePitch() {
    int pinState = digitalRead(PIN_PITCH);
    unsigned long now = micros();
    if (pinState == HIGH) {
        timer_pitch = now;
    } else {
        receiver_input[1] = now - timer_pitch;
    }
}

void pwmReceiveThrottle() {
    int pinState = digitalRead(PIN_THROTTLE);
    unsigned long now = micros();
    if (pinState == HIGH) {
        timer_throttle = now;
    } else {
        receiver_input[2] = now - timer_throttle;
    }
}

void pwmReceiveYaw() {
    int pinState = digitalRead(PIN_YAW);
    unsigned long now = micros();
    if (pinState == HIGH) {
        timer_yaw = now;
    } else {
        receiver_input[3] = now - timer_yaw;
    }
}

void debugPrint() {
    // 当前debug输出：roll, pitch, yaw + 4路电机PWM
    // 可通过注释/反注释下方串口打印来切换调试信息

	// Serial.print(roll);Serial.print(",");
	// Serial.print(pitch);Serial.print(",");
    // Serial.print(yaw);Serial.print(",");

    // Serial.print(ESC_PWM[0]);Serial.print(",");
    // Serial.print(ESC_PWM[1]);Serial.print(",");
    // Serial.print(ESC_PWM[2]);Serial.print(",");
    // Serial.print(ESC_PWM[3]);Serial.print(",");

	// Serial.println();
}