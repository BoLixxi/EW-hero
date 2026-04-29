#ifndef __APP_CHASSIS_H_
#define __APP_CHASSIS_H_

#include "mydefine.h"
#include "pid.h"

/**
 * @brief 通用模式处理函数指针类型
 * @param context: 指向使用者上下文的指针（如 chassis_t*, gimbal_t* 等）
 */
typedef void (*ModeHandlerFunc_t)(void* context);

/**
 * @brief 通用模式管理器结构体
 * @note  设计为上下文无关，可移植到任何需要模式切换的模块
 */
typedef struct {
    uint8_t current_mode;           // 当前模式索引
    uint8_t last_mode;              // 上一次模式
    uint8_t last_switch_state;      // 上次开关状态
    uint8_t debounce_counter;       // 消抖计数器
    uint8_t debounce_threshold;     // 消抖阈值
    uint32_t switch_count;          // 切换次数统计
    uint32_t last_switch_tick;      // 最后切换时刻（ms）
    uint8_t mode_count;             // 模式总数
    ModeHandlerFunc_t mode_handlers[4]; // 函数指针数组（最多4个模式）
    void* context;                  // 指向使用者的上下文
} ModeManager_t;

// 通用 API 函数声明
void ModeManager_Init(ModeManager_t* manager,
                      ModeHandlerFunc_t* handlers,
                      uint8_t mode_count,
                      uint8_t debounce_threshold,
                      void* context);
void ModeManager_Update(ModeManager_t* manager, uint8_t switch_state);
void ModeManager_Execute(ModeManager_t* manager);
uint8_t ModeManager_GetCurrentMode(ModeManager_t* manager);
uint32_t ModeManager_GetSwitchCount(ModeManager_t* manager);



/**
 * @brief 底盘工作模式枚举
 */
typedef enum {
    CHASSIS_MODE_ROUTINE = 0,   // 常规模式：平移不旋转
    CHASSIS_MODE_SPIN,          // 小陀螺模式：固定旋转+平移
    CHASSIS_MODE_FOLLOW,        // 跟随模式：PID跟随云台
    CHASSIS_MODE_COUNT          // 模式总数
} ChassisMode_e;

#define Chassis_Rx    0.3f
#define Chassis_Ry    0.3f

/* 遥控器数据结构 */
typedef struct
{
    float rc[5];
    float rc_out_past[3];
    float rc_out[5];
} chassis_rc_t;

/* 底盘主结构体：包含所有底盘相关变量 */
typedef struct {
    // 遥控器输入
    chassis_rc_t RC;
    
    // 状态量
    float yaw_error;          // 云台与底盘的偏航角误差 (原全局 chassis_yaw_error)
    float Chassis_Vxyw[3];    // 底盘目标速度向量 [0]=Vx, [1]=Vy, [2]=Vw
    float speed_target[4];    // 电机目标转速
    
    // 速度反馈滤波 
    float speed_filtered[4];  
    
    // PID 控制器实例
    PID_T pid_speed[4];       // 4个麦轮的速度环PID (原全局 pid_speed)
    PID_T pid_follow;         // 底盘跟随云台PID (原全局 follow_yaw_pid)

    // 原结构体保留字段 (如未来有用到)
    float C_Power_cmd;
    float Spin_speed_t;

    // 模式管理器实例
    ModeManager_t mode_manager;
		


} chassis_t;

extern chassis_t chassis;

/**
 * @brief 获取底盘当前工作模式
 * @return 模式索引 (CHASSIS_MODE_ROUTINE/SPIN/FOLLOW)
 */
static inline uint8_t Chassis_GetCurrentMode(void)
{
    return chassis.mode_manager.current_mode;
}

/**
 * @brief 检查底盘是否处于小陀螺模式
 * @return 1=小陀螺模式, 0=其他模式
 */
static inline uint8_t Chassis_IsSpinMode(void)
{
    return (chassis.mode_manager.current_mode == CHASSIS_MODE_SPIN);
}

void Chassis_Init(void);
void Chassis_RC(void);
void ChassisRoutine(void* context);
void ChassisSpin(void* context);
void ChassisFollow(void* context);
void Chassis_Calculation(void);
void Chassis_Task(void);

#endif
