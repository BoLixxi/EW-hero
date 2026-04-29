#include "app_chassis.h"
#include <math.h>
#include <string.h> 
#include "mydefine.h"

// 底盘全局实例
chassis_t chassis;
float C_Power_cmd;
double K_POWER1[4] = {414.966,414.966,414.966,414.966};
double K_POWER2[4] = {0.0013,0.0013,0.0013,0.0013};    
double POWER_N[4]  = {0.1923,0.1923,0.1923,0.1923};
void Power_Prediction(void);
void Power_limit(void);

// 定义通用的PID参数宏 (保持原参数不变)
#define PID_PARAMS { \
    .kp = 12.0f,            \
    .ki = 0.0f,            \
    .kd = 12.0f,            \
    .kff = 0.0f,           \
    .out_min = -5000.0f,   \
    .out_max = 5000.0f     \
}

// PID参数配置表
PidParams_t pid_params_config[4] = {
    PID_PARAMS,
    PID_PARAMS,
    PID_PARAMS,
    PID_PARAMS,
};

/* PID初始化参数 */
void Chassis_Init(void)
{
    uint8_t i;
    
    // 1. 初始化底盘4个轮子的速度PID
    for(i = 0; i < 4; i++)
    {
        pid_init(&chassis.pid_speed[i],
                 pid_params_config[i].kp, 
                 pid_params_config[i].ki, 
                 pid_params_config[i].kd, 
                 pid_params_config[i].kff,
                 0.0f, // target
                 pid_params_config[i].out_max);
        
        // 清零滤波缓冲
        chassis.speed_filtered[i] = 0.0f;
				chassis.pid_speed[i].Power_Max = 110;
    }           
    

    pid_init(&chassis.pid_follow, 5.0f, 0.0f, 1.0f, 0.0f, 0.0f, 5000.0f);

    // 3. 初始状态清零
    chassis.yaw_error = 0.0f;
		
		

    // 4. 初始化模式管理器
    ModeHandlerFunc_t mode_handlers[CHASSIS_MODE_COUNT] = {
        ChassisRoutine,   // 索引0
        ChassisSpin,      // 索引1
        ChassisFollow     // 索引2
    };

    ModeManager_Init(&chassis.mode_manager,
                     mode_handlers,
                     CHASSIS_MODE_COUNT,
                     1,            // 消抖阈值=1
                     &chassis);    // 上下文指针
}

void Chassis_RC(void)
{
    // 引用外部 rc_ctrl
    chassis.RC.rc[2] = (float)rc_ctrl.rc.ch[2];
    chassis.RC.rc[3] = (float)rc_ctrl.rc.ch[3];
    chassis.RC.rc[4] = (float)rc_ctrl.rc.ch[0];
    
    chassis.RC.rc_out[3] = chassis.RC.rc[3] * 0.05f + chassis.RC.rc_out_past[1] * 0.95f;
    chassis.RC.rc_out[2] = chassis.RC.rc[2] * 0.05f + chassis.RC.rc_out_past[0] * 0.95f;
    chassis.RC.rc_out[4] = chassis.RC.rc[4] * 0.05f + chassis.RC.rc_out_past[2] * 0.95f;
    
    chassis.RC.rc_out_past[1] = chassis.RC.rc_out[3];
    chassis.RC.rc_out_past[0] = chassis.RC.rc_out[2];
    chassis.RC.rc_out_past[2] = chassis.RC.rc_out[4];
}

void ChassisRoutine(void* context)
{
    chassis_t* chassis = (chassis_t*)context;

    chassis->Chassis_Vxyw[0] = (float)(chassis->RC.rc_out[2] * 10000.0f / 1320.0f);
    chassis->Chassis_Vxyw[1] = (float)(chassis->RC.rc_out[3] * 10000.0f / 1320.0f);
    chassis->Chassis_Vxyw[2] = (float)(chassis->RC.rc_out[4]*10000/1320);

    Chassis_Calculation();
}

void ChassisSpin(void* context)
{
    chassis_t* chassis = (chassis_t*)context;

    // 平移运动：基于通道2、3的输入，经过坐标变换
    // 使用结构体内的 yaw_error
		float angle_rad = (chassis->yaw_error / 8192.0f) * 2.0f * 3.1415926f;
    float sin_val  = sin(angle_rad);
    float cos_val = cos(angle_rad);

    float v_in_x = (float)(chassis->RC.rc_out[2] * 10000.0f / 1320.0f);
    float v_in_y = (float)(chassis->RC.rc_out[3] * 10000.0f / 1320.0f);

    chassis->Chassis_Vxyw[0] = v_in_x * cos_val - v_in_y * sin_val;
    chassis->Chassis_Vxyw[1] = v_in_x * sin_val + v_in_y * cos_val;

    // 旋转运动：固定旋转速度6000
    chassis->Chassis_Vxyw[2] = 3000.0f;  // 固定小陀螺旋转速度

    Chassis_Calculation();
}

// Follow 模式实现函数
void ChassisFollow(void* context)
{
    chassis_t* chassis = (chassis_t*)context;
//******************找角度*********************//
    float angle_rad = (chassis->yaw_error / 8192.0f) * 2.0f * 3.1415926f;
    float sin_val = sin(angle_rad);
    float cos_val = cos(angle_rad);
//******************读遥控器值*******************//
    float v_in_x = (float)(chassis->RC.rc_out[2] * 10000.0f / 1320.0f);
    float v_in_y = (float)(chassis->RC.rc_out[3] * 10000.0f / 1320.0f);
//******************做投影*********************//
    // 平移速度解算
    chassis->Chassis_Vxyw[0] = v_in_x * cos_val - v_in_y * sin_val;
    chassis->Chassis_Vxyw[1] = v_in_x * sin_val + v_in_y * cos_val;

    // 旋转速度 = PID 输出
    // 逻辑保持原代码：只有误差绝对值 >= 200 时才计算有效PID，否则计算0输入
    if(fabs(chassis->yaw_error) >= 400.0f)
        chassis->Chassis_Vxyw[2] = -pid_compute(&chassis->pid_follow, 0.0f, chassis->yaw_error, 0.0f);
    else
        chassis->Chassis_Vxyw[2] = pid_compute(&chassis->pid_follow, 0.0f, 0.0f, 0.0f);

    Chassis_Calculation(); // 计算电机目标速度
}

#define SPEED_FILTER_ALPHA  0.10f // 一阶低通滤波参数
float output[4];
void chassis_set(void)
{
    uint8_t i = 0;
		uint8_t j = 0;
			
			for (i = 0; i < 4; i++) 
			{
					chassis.speed_filtered[i] = SPEED_FILTER_ALPHA * motor_Status[i].speed 
																		+ (1.0f - SPEED_FILTER_ALPHA) * chassis.speed_filtered[i];
							
					output[i] = pid_compute(&chassis.pid_speed[i], 
																	chassis.speed_target[i], 
																	chassis.speed_filtered[i], 
																	0.0f); 
			}
			Power_Prediction();
			if(C_Power_cmd >= chassis.pid_speed[0].Power_Max)
			{
				Power_limit();
				for(j = 0;j < 4;j++ )
				{
				if(chassis.pid_speed[j].out > chassis.pid_speed[j].i_MAX && chassis.pid_speed[j].POWER_flag == 1)
					{
					 chassis.pid_speed[j].out = chassis.pid_speed[j].i_MAX;
					}
				else if(chassis.pid_speed[j].out < -chassis.pid_speed[j].i_MAX && chassis.pid_speed[j].POWER_flag == 1)
					{
					 chassis.pid_speed[j].out = -chassis.pid_speed[j].i_MAX;
					}					
				}
			}
//		CAN_cmd_chassis((int16_t)chassis.pid_speed[0].out, (int16_t)chassis.pid_speed[1].out, (int16_t)chassis.pid_speed[2].out, (int16_t)chassis.pid_speed[3].out);
}

void Chassis_Calculation(void)
{
    float vx = chassis.Chassis_Vxyw[0];
    float vy = chassis.Chassis_Vxyw[1];
    float vw = chassis.Chassis_Vxyw[2];
    
    // 麦轮逆运动学解算 
    chassis.speed_target[0] = ((vx - vw * (-Chassis_Ry)) * (1.414f/2.0f) +
                               (vy + vw * (Chassis_Rx))  * (1.414f/2.0f)) / 1.0f;

    chassis.speed_target[1] = ((vx - vw * (Chassis_Ry)) * (-1.414f/2.0f) +
                               (vy + vw * (Chassis_Rx)) * (1.414f/2.0f)) / 1.0f;
    
    chassis.speed_target[2] = ((vx - vw * (Chassis_Ry)) * (-1.414f/2.0f) +
                               (vy + vw * (-Chassis_Rx)) * (-1.414f/2.0f)) / 1.0f;
    
    chassis.speed_target[3] = ((vx - vw * (-Chassis_Ry)) * (1.414f/2.0f) +
                               (vy + vw * (-Chassis_Rx)) * (-1.414f/2.0f)) / 1.0f;
    
    chassis_set();
}

void Chassis_Task(void)
{
// 1. 获取云台大Yaw电机的绝对编码器数值 (0 ~ 8191)
    float gimbal_ecd = motor_Status[4].angle;

    // 2. 计算相对角度 (相对于底盘正中心/车头)
    // 假设 4100 是云台正对底盘车头时的编码器值 (如果不是，请修改此值)
    // 结果范围应该控制在 -4096 到 +4096 之间
    float ecd_diff = gimbal_ecd - 4285.0f;

    // 3. 过零处理 (处理 0 和 8191 的交界处)
    if (ecd_diff > 4096.0f) {
        ecd_diff -= 8192.0f;
    } else if (ecd_diff < -4096.0f) {
        ecd_diff += 8192.0f;
    }

    // 4. 将处理好的编码器差值存入 yaw_error
    // 注意：这里存的是“编码器单位的差值”，不是度数，后续使用时要注意
    chassis.yaw_error = ecd_diff;

    // 4. 更新遥控器数据
    Chassis_RC();

    // 5. 更新模式管理器（边缘检测 + 消抖）
    uint8_t switch_state = rc_ctrl.rc.s[1];
    ModeManager_Update(&chassis.mode_manager, switch_state);

    // 6. 执行当前模式函数
    ModeManager_Execute(&chassis.mode_manager);
}

/**
 * @brief 开关状态到模式索引的映射函数
 * @note  这是底盘专用的映射规则，其他模块需自行定义
 */
static uint8_t MapSwitchToMode(uint8_t switch_state)
{
    switch (switch_state)
    {
        case RC_SW_UP:   return CHASSIS_MODE_SPIN;      // 1 -> 小陀螺
        case RC_SW_MID:  return CHASSIS_MODE_ROUTINE;   // 3 -> 常规
        case RC_SW_DOWN: return CHASSIS_MODE_FOLLOW;    // 2 -> 跟随
        default:         return CHASSIS_MODE_ROUTINE;
    }
}

/**
 * @brief 初始化模式管理器
 * @param manager: 管理器实例指针
 * @param handlers: 模式处理函数指针数组
 * @param mode_count: 模式总数
 * @param debounce_threshold: 消抖阈值（建议1-3）
 * @param context: 上下文指针（指向 chassis_t 等）
 */
void ModeManager_Init(ModeManager_t* manager,
                      ModeHandlerFunc_t* handlers,
                      uint8_t mode_count,
                      uint8_t debounce_threshold,
                      void* context)
{
    // 清零
    memset(manager, 0, sizeof(ModeManager_t));

    // 注册函数指针
    for (uint8_t i = 0; i < mode_count && i < 4; i++)
    {
        manager->mode_handlers[i] = handlers[i]; 
    }

    // 配置参数
    manager->mode_count = mode_count;
    manager->debounce_threshold = (debounce_threshold > 0) ? debounce_threshold : 1;
    manager->context = context;

    // 初始状态（读取当前开关位置）
    manager->last_switch_state = rc_ctrl.rc.s[1];
    manager->current_mode = MapSwitchToMode(manager->last_switch_state);
}

/**
 * @brief 更新模式管理器（检测开关变化 + 消抖）
 * @param manager: 管理器实例指针
 * @param switch_state: 当前开关状态（RC_SW_UP/MID/DOWN）
 * @note  应在主任务中以1kHz频率调用
 */
void ModeManager_Update(ModeManager_t* manager, uint8_t switch_state)
{
    // 边缘检测
    if (switch_state != manager->last_switch_state)
    {
        manager->debounce_counter++;

        // 消抖确认
        if (manager->debounce_counter >= manager->debounce_threshold)
        {
            // 确认切换
            manager->last_switch_state = switch_state;
            manager->debounce_counter = 0;

            uint8_t new_mode = MapSwitchToMode(switch_state);

            // 模式改变时更新统计
            if (new_mode != manager->current_mode)
            {
                manager->last_mode = manager->current_mode;
                manager->current_mode = new_mode;

                manager->switch_count++;
                manager->last_switch_tick = HAL_GetTick();
            }
        }
    }
    else
    {
        // 状态稳定，重置计数器
        manager->debounce_counter = 0;
    }
}

/**
 * @brief 执行当前模式对应的处理函数
 * @param manager: 管理器实例指针
 */
void ModeManager_Execute(ModeManager_t* manager)
{
    if (manager->mode_handlers[manager->current_mode] != NULL)
    {
        manager->mode_handlers[manager->current_mode](manager->context);
    }
}

/**
 * @brief 获取当前模式索引
 */
uint8_t ModeManager_GetCurrentMode(ModeManager_t* manager)
{
    return manager->current_mode;
}

/**
 * @brief 获取模式切换次数
 */
uint32_t ModeManager_GetSwitchCount(ModeManager_t* manager)
{
    return manager->switch_count;
}

void Power_Prediction(void)
{
	for(int i = 0; i<4; i++)
	{
	  chassis.pid_speed[i].Motor_Power_cmd = (((float)(output[i])*20/16384)*0.015622 * motor_Status[i].speed)/9.55 +
		                                    0.0013* (fabs(motor_Status[i].speed)) +
													              414.966 * pow(((double)(output[i])*20/16384)*0.015622,2) +
                                        0.1923;
		if(chassis.pid_speed[i].Motor_Power_cmd <= 0)
		{
			chassis.pid_speed[i].Motor_Power_cmd = 0;
			chassis.pid_speed[i].POWER_flag = 0;
		}
		else  chassis.pid_speed[i].POWER_flag = 1;
	}
	C_Power_cmd = chassis.pid_speed[0].Motor_Power_cmd +chassis.pid_speed[1].Motor_Power_cmd +
	              chassis.pid_speed[2].Motor_Power_cmd + chassis.pid_speed[3].Motor_Power_cmd;   
}

void Power_limit(void)
{
	float err_total = fabs(chassis.pid_speed[0].error)*chassis.pid_speed[0].POWER_flag + fabs(chassis.pid_speed[1].error)*chassis.pid_speed[1].POWER_flag +
		                fabs(chassis.pid_speed[2].error)*chassis.pid_speed[2].POWER_flag + fabs(chassis.pid_speed[3].error)*chassis.pid_speed[3].POWER_flag;
	
	
	for(int i = 0; i<4; i++)
	{
		chassis.pid_speed[i].Motor_Power_MAX = chassis.pid_speed[i].Power_Max* (fabs(chassis.pid_speed[i].error) / err_total);
		if(chassis.pid_speed[i].out < 0 && chassis.pid_speed[i].POWER_flag == 1)
		{
			chassis.pid_speed[i].F_MAX = (-motor_Status[i].speed/9.55 - sqrt(pow(motor_Status[i].speed/9.55,2) - 4*K_POWER1[i]*(K_POWER2[i]*fabs(motor_Status[i].speed) + POWER_N[i] - chassis.pid_speed[i].Motor_Power_MAX))) / (2*K_POWER1[i]);
			chassis.pid_speed[i].i_MAX = fabs((chassis.pid_speed[i].F_MAX/0.015622)/20*16384);
		}
		else if(chassis.pid_speed[i].out > 0 && chassis.pid_speed[i].POWER_flag == 1)
		{
			chassis.pid_speed[i].F_MAX = (-motor_Status[i].speed/9.55 + sqrt(pow(motor_Status[i].speed/9.55,2) - 4*K_POWER1[i]*(K_POWER2[i]*fabs(motor_Status[i].speed) + POWER_N[i] - chassis.pid_speed[i].Motor_Power_MAX))) / (2*K_POWER1[i]);
			chassis.pid_speed[i].i_MAX = fabs((chassis.pid_speed[i].F_MAX/0.015622)/20*16384);
		}
	}
}