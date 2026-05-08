#include "app_gimbal.h"
#include "app_chassis.h"  
#include <math.h>

// 全局云台实例
gimbal_t gimbal;

// ================== PID 参数配置 ==================
PidParams_t pid_params_yaw = { // Yaw速度环
    .kp = 5000.0f,    
    .ki = 0.0f,   
    .kd = 0.0f,
    .kff = 0.0f,
    .out_min = -12000.0f,
    .out_max = 12000.0f,
};
 
PidParams_t pid_params_yaw_angle = { // Yaw角度环
    .kp = 0.1f,    
    .ki = 0.0f,   
    .kd = 0.0f,
    .kff = 0.0f,
    .out_min = -300.0f,
    .out_max = 300.0f,
};

PidParams_t pid_params_pitch = { // Pitch速度环
    .kp = 600.0f,    
    .ki = 0.0f,   
    .kd = 0.0f,
    .kff = 0.0f,
    .out_min = -9999.0f,
    .out_max = 9999.0f,
};

PidParams_t pid_params_pitch_angle = { // Pitch角度环
    .kp = 3.0f,     
    .ki = 0.0f,   
    .kd = 4.0f,
    .kff = 0.0f,
    .out_min = -300.0f,
    .out_max = 300.0f,
};

// ================== 初始化函数 ==================
void gimbal_init(void)
{
    // 初始化 Yaw 双环 PID
    pid_init(&gimbal.pid_yaw_speed,
           pid_params_yaw.kp, pid_params_yaw.ki, pid_params_yaw.kd, pid_params_yaw.kff,
           0.0f, pid_params_yaw.out_max);
    
    pid_init(&gimbal.pid_yaw_angle,
           pid_params_yaw_angle.kp, pid_params_yaw_angle.ki, pid_params_yaw_angle.kd, pid_params_yaw_angle.kff,
           0.0f, pid_params_yaw_angle.out_max);
    
    // 初始化 Pitch 双环 PID
    pid_init(&gimbal.pid_pitch_speed,
           pid_params_pitch.kp, pid_params_pitch.ki, pid_params_pitch.kd, pid_params_pitch.kff,
           0.0f, pid_params_pitch.out_max);
    
    pid_init(&gimbal.pid_pitch_angle,
           pid_params_pitch_angle.kp, pid_params_pitch_angle.ki, pid_params_pitch_angle.kd, pid_params_pitch_angle.kff,
           0.0f, pid_params_pitch_angle.out_max);

    // 状态清零
    gimbal.init_alignment_done = 0;        
    gimbal.alignment_wait_count = 0;       
    gimbal.yaw_cnt = 0;
    gimbal.pitch_cnt = 0;
    
    // 遥控器初始值清零
    gimbal.rc_raw[0] = 0.0f; gimbal.rc_raw[1] = 0.0f;
    gimbal.rc_out[0] = 0.0f; gimbal.rc_out[1] = 0.0f;
    gimbal.rc_past[0] = 0.0f; gimbal.rc_past[1] = 0.0f;
}

// ================== 遥控器与传感器数据处理 ==================
void gimbal_rc(void)
{
    // === 首次上电对齐校准逻辑 ===
    if (gimbal.init_alignment_done == 0) {
        gimbal.alignment_wait_count++;
        // 等待 150 个周期，让 IMU 数据稳定
        if (gimbal.alignment_wait_count > 150) {
            // 将云台当前的 IMU 绝对角度设为初始目标角度，防止上电乱甩
            gimbal.rc_out[0] = INS.Yaw;
            gimbal.rc_out[1] = INS.Pitch;
            gimbal.init_alignment_done = 1;
        }
        return; // 在对齐完成前，不响应遥控器指令
    }

    // --- Yaw 轴控制数据处理 ---
    // 1. 获取遥控器增量
    gimbal.rc_raw[0] = -(float)rc_ctrl.rc.ch[0] / 1000.0f;		
    gimbal.rc_out[0] += gimbal.rc_raw[0] * 0.98f + gimbal.rc_past[0] * 0.02f; // 累加成为目标角度
		
    // 2. 读取 IMU Yaw 角度并进行连续化（过零处理）
    gimbal.yaw_angle_buf[0] = INS.Yaw; 
    if(gimbal.yaw_angle_buf[0] - gimbal.yaw_angle_buf[1] > 180.0f) gimbal.yaw_cnt--;
    else if(gimbal.yaw_angle_buf[0] - gimbal.yaw_angle_buf[1] < -180.0f) gimbal.yaw_cnt++;
    gimbal.yaw_angle_buf[2] = gimbal.yaw_angle_buf[0] + gimbal.yaw_cnt * 360.0f;
    
    // --- Pitch 轴控制数据处理 ---
    // 1. 获取遥控器增量
    gimbal.rc_raw[1] += -(float)rc_ctrl.rc.ch[1] / 2500.0f;
    
    // 2. 物理限幅保护 (防止枪管抬太高或压太低打到车体)
    if(gimbal.rc_raw[1] >= 33.0f) gimbal.rc_raw[1] = 33.0f;
    else if(gimbal.rc_raw[1] <= -30.0f) gimbal.rc_raw[1] = -30.0f;
    
    gimbal.rc_out[1] = gimbal.rc_raw[1] * 0.98f + gimbal.rc_past[1] * 0.02f;

    // 3. 读取 IMU Pitch 角度并进行连续化
//    gimbal.pitch_angle_buf[0] = INS.Pitch;
//    if(gimbal.pitch_angle_buf[0] - gimbal.pitch_angle_buf[1] > 180.0f) gimbal.pitch_cnt--;
//    else if(gimbal.pitch_angle_buf[0] - gimbal.pitch_angle_buf[1] < -180.0f) gimbal.pitch_cnt++;
//    gimbal.pitch_angle_buf[2] = gimbal.pitch_angle_buf[0] + gimbal.pitch_cnt * 360.0f;

    // --- 善后处理：保存本次数据供下次使用 ---
    gimbal.yaw_angle_buf[1]   = gimbal.yaw_angle_buf[0];
    gimbal.pitch_angle_buf[1] = gimbal.pitch_angle_buf[0];
    gimbal.rc_past[0]         = gimbal.rc_raw[0];
    gimbal.rc_past[1]         = gimbal.rc_raw[1];
}

// ================== 云台核心控制任务 ==================
#define SPEED_FILTER_ALPHA  0.05f // 一阶低通滤波参数

float raw_speed=0.0f;
float raw_angle=0.0f;
void Gimbal_Task(void)
{
    // === 1. 遥控器 & 角度反馈处理 ===
    gimbal_rc();

    // 如果还没有对齐完成，强制输出0电流，防止乱动
    if(gimbal.init_alignment_done == 0)
    {
        gimbal.output_yaw = 0.0f;
        gimbal.output_pitch = 0.0f;
        CAN_cmd_gimbal(gimbal.output_yaw, gimbal.output_pitch,0, 0);
        return; 
    }

    // === 2. 陀螺仪角速度低通滤波 ===
    gimbal.filtered_yaw_speed = SPEED_FILTER_ALPHA * INS.Gyro[2] + (1.0f - SPEED_FILTER_ALPHA) * gimbal.filtered_yaw_speed;
//    gimbal.filtered_pitch_speed = SPEED_FILTER_ALPHA * INS.Gyro[X] + (1.0f - SPEED_FILTER_ALPHA) * gimbal.filtered_pitch_speed;

    // === 3. 串级 PID 计算 ===
//   raw_speed = ((float)rc_ctrl.rc.ch[0] / 660.0f) * 5.0f;
//		 raw_angle = ((float)rc_ctrl.rc.ch[0] / 660.0f) * 8191.0f;
//		float gimbal_ecd = motor_Status[4].angle;
//		 float ecd_diff = gimbal_ecd -0.0f;
//    // 3. 过零处理 (处理 0 和 8191 的交界处)
//    if (ecd_diff > 4096.0f) {
//        ecd_diff -= 8192.0f;
//    } else if (ecd_diff < -4096.0f) {
//        ecd_diff += 8192.0f;
//    }
    // ---- Yaw 轴双环 ----
    // 角度环：目标值(rc_out) - 当前绝对角度(yaw_angle_buf[2]) = 目标速度
    float yaw_speed_target = pid_compute(&gimbal.pid_yaw_angle,  gimbal.rc_out[0],gimbal.yaw_angle_buf[2], 0.0f);
    // 速度环：目标速度 - 实际角速度(filtered_yaw_speed) = 输出电流
    gimbal.output_yaw = pid_compute(&gimbal.pid_yaw_speed, yaw_speed_target,gimbal.filtered_yaw_speed, 0.0f);
    // 速度环：目标速度 - 实际角速度(filtered_yaw_speed) = 输出电流
//    gimbal.output_yaw = pid_compute(&gimbal.pid_yaw_speed, raw_speed, gimbal.filtered_yaw_speed, 0.0f);
    // ---- Pitch 轴双环 ----
//    float pitch_speed_target = pid_compute(&gimbal.pid_pitch_angle, gimbal.rc_out[1], gimbal.pitch_angle_buf[2], 0.0f);
//    gimbal.output_pitch = pid_compute(&gimbal.pid_pitch_speed, pitch_speed_target, gimbal.filtered_pitch_speed, 0.0f);
	
    // === 4. 发送 CAN 指令 ===
    // 注意：这里的排列顺序必须和 CAN_cmd_gimbal 中的报文组装逻辑严格对应！
    // 假设你的 Yaw 电机 ID 是 0x205 (对应第一位)，Pitch 是 0x207 (对应第三位)
    CAN_cmd_gimbal(-gimbal.output_yaw,0,0, 0);
    Serial_Printf("%.3f,%.3f,%.3f\n",raw_speed,(float)gimbal.filtered_yaw_speed, gimbal.output_yaw );		
}