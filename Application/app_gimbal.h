#ifndef __APP_GIMBAL_H_
#define __APP_GIMBAL_H_

#include "mydefine.h"
#include "pid.h" 

// 所有的云台相关变量封装
typedef struct {
    // --- 遥控器输入相关 ---
    float rc_raw[2];      // [0]=Yaw, [1]=Pitch
    float rc_past[2];     // 遥控器历史值
    float rc_out[2];      // 最终作为云台目标角度的值: [0]=Yaw, [1]=Pitch

    // --- Yaw 轴状态 (依赖 IMU) ---
    float yaw_angle_buf[3];   // [0]=当前角度, [1]=上次角度, [2]=连续化后的绝对角度
    float yaw_cnt;            // 过零计数
    float filtered_yaw_speed; // 滤波后的角速度

    // --- Pitch 轴状态 (依赖 IMU) ---
    float pitch_angle_buf[3]; // [0]=当前角度, [1]=上次角度, [2]=连续化后的绝对角度
    float pitch_cnt;          // 过零计数
    float filtered_pitch_speed; // 滤波后的角速度

    // --- 电机输出 ---
    float output_yaw;      // 发送给 Yaw 电机的电流值
    float output_pitch;    // 发送给 Pitch 电机的电流值

    // --- PID 实例 ---
    PID_T pid_yaw_speed;
    PID_T pid_yaw_angle;
    PID_T pid_pitch_speed;
    PID_T pid_pitch_angle;

    // === 初始化对齐变量 ===
    uint8_t init_alignment_done;    // 对齐完成标志：0=未完成，1=已完成
    uint32_t alignment_wait_count;  // 对齐等待计数器

} gimbal_t;

extern gimbal_t gimbal;
// 保持参数结构体定义以便.c中使用
typedef struct
{
    float kp;         
    float ki;         
    float kd;          
    float kff;         
    float out_min;     
    float out_max;     
} PidParams_t;

extern PidParams_t pid_params_yaw;


void gimbal_init(void);
void gimbal_rc(void);
void Gimbal_Task(void);

#endif