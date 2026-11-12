/**
 * @file    control.c
 * @brief   轮式格斗机器人核心控制模块
 * @details 包含传感器采集、边缘检测、敌人检测、运动控制、上台逻辑和主控策略
 *
 * 传感器布局:
 *   AD1~AD6  : 左前/左中/左后/右前/右中/右后 红外测距 (检测敌人)
 *   AD7~AD8  : 前左/前右 红外测距 (检测正前方敌人)
 *   AD9~AD10 : 后左/后右 红外测距 (检测后方敌人, 新增)
 *   AD11~AD14: 左前/右前/右后/左后 数字式红外光电开关 (斜向下, 高电平=悬空)
 *   AD15~AD16: 右/左 启动光电开关 (与AD11~AD14同型号, 手挡检测到物体时为低电平)
 *
 * 电机布局:
 *   4个12V 370减速电机，同侧两电机并联到同一H桥通道
 *   左右各选一路AB相编码器作为该侧速度反馈，采用差速转向
 */

#include "control.h"
#include "UP_System.h"
#include "app_motor.h"

/*============ 16路传感器数据 (具体通道名称见control.h) ============*/
volatile int ad_value[AD_CHANNEL_COUNT] = {0};

/*============ 状态标志 (由中断写入, 主循环读取, 必须 volatile 防止编译器缓存) ============*/
volatile int edge_flag = 0;			// 四路边缘位掩码 (bit0~bit3对应AD11~AD14)
volatile int fight_flag = 0;			// 敌人方位标志 (0=无敌人, 1~8=不同敌人方位)

volatile int stage_scan_flag = 0;		// 中断中ADC扫描开关 (1=允许扫描传感器, 0=禁止)

volatile int enemy_scan_flag = 0;		// 中断中敌人检测开关 (1=允许检测敌人, 0=禁止)

/*============ 电机速度 ============*/
int motor_left_speed = 0;		// 左侧目标速度指令，范围-1023~1023
int motor_right_speed = 0;		// 右侧目标速度指令，范围-1023~1023

/**
 * @brief  读取16路ADC传感器值 (红外测距EMA滤波, 光电直读)
 * @note   由TIM3中断(20ms周期)调用，将DMA缓冲区的值搬运到AD1~AD16全局变量
 *         必须在 stage_scan_flag=1 时才会被调用
 *
 *         AD1~AD10  (Sharp红外测距): EMA滤波 α=0.25
 *           Sharp传感器噪声大(±100~200, 偶发毛刺), 需要平滑
 *           等效窗口4周期(80ms), 阈值1100/1200离噪声近, 必须滤
 *
 *         AD11~AD14 (数字式红外光电开关): 直接取原始值, 不滤波
 *           斜向下安装，检测到台面时低电平，失去台面时高电平
 *         AD15~AD16 (同型号启动光电开关): 直接取原始值, 不滤波
 *           左右布置，手挡检测到物体时低电平，用于启动判定
 *           EMA会引入20~40ms延迟, 对边缘检测这种安全关键信号有害
 *           (机器人全速时20ms多冲1cm, 攻击时0.7cm)
 */
void scan(void)
{
	static int ad_prev[10] = {0};		/* AD1~AD10 上一轮EMA滤波结果 */
	static int ad_init = 0;			/* 首次调用标志 */
	int i, raw;

	for (i = 0; i < AD_CHANNEL_COUNT; i++)
	{
		raw = UP_ADC_GetValue(i);

		if (i < 10)
		{
			/* AD1~AD10: Sharp红外测距 → EMA滤波 (α=0.25) */
			if (!ad_init)
			{
				ad_value[i] = raw;
			}
			else
			{
				/* 使用除法避免对负数右移的实现相关行为 */
				ad_value[i] = ad_prev[i] + ((raw - ad_prev[i]) / 4);
			}
			ad_prev[i] = ad_value[i];
		}
		else
		{
			/* AD11~AD16: 同类数字光电开关直接读取，不引入滤波延迟 */
			ad_value[i] = raw;
		}
	}
	ad_init = 1;
}

/**
 * @brief  差速运动控制
 * @param  left_speed   左侧电机速度 (-1023~1023, 正=正转/前进, 负=反转/后退)
 * @param  right_speed  右侧电机速度 (-1023~1023, 正=正转/前进, 负=反转/后退)
 * @note   保留原状态机的-1023~1023接口，将其线性映射为
 *         370减速电机的目标输出轴角速度-30~30rad/s。
 *         实际PWM由20ms速度PI闭环根据编码器反馈计算。
 */
void move(int left_speed, int right_speed)
{
	static int command_initialized = 0;

	/* 速度限幅 */
	if (left_speed > 1023)
		left_speed = 1023;
	if (left_speed < -1023)
		left_speed = -1023;
	if (right_speed > 1023)
		right_speed = 1023;
	if (right_speed < -1023)
		right_speed = -1023;

	/* 状态循环运行很快，相同目标不需要重复写入PI设定值。 */
	if (command_initialized && motor_left_speed == left_speed &&
		motor_right_speed == right_speed)
	{
		return;
	}
	motor_left_speed = left_speed;
	motor_right_speed = right_speed;
	command_initialized = 1;

	/* 状态机只设置目标；TIM3中断中的PI闭环负责产生实际PWM。 */
	App_Motor_SetOmega_L(motor_left_speed *
		(MOTOR_MAX_TARGET_OMEGA / 1023.0f));
	App_Motor_SetOmega_R(motor_right_speed *
		(MOTOR_MAX_TARGET_OMEGA / 1023.0f));
}

/*============ 原地转弯函数 ============*/
/* 使用差速驱动实现原地转弯：左轮反转+右轮正转=左转，反之右转 */

/**
 * @brief  原地左转约45度
 * @note   左轮-500, 右轮+500, 持续480ms
 */
void turn_45_left(void)
{
	move(-500, 500);
	UP_delay_ms(480);
	move(0, 0);
}

/**
 * @brief  原地右转约45度
 * @note   左轮+500, 右轮-500, 持续480ms
 */
void turn_45_right(void)
{
	move(500, -500);
	UP_delay_ms(480);
	move(0, 0);
}

/**
 * @brief  原地左转约90度
 * @note   左轮-700, 右轮+700, 持续300ms
 */
void turn_90_left(void)
{
	move(-700, 700);
	UP_delay_ms(300);
	move(0, 0);
}

/**
 * @brief  原地右转约90度
 * @note   左轮+800, 右轮-800, 持续400ms
 */
void turn_90_right(void)
{
	move(800, -800);
	UP_delay_ms(400);
	move(0, 0);
}

/**
 * @brief  原地左转约135度
 * @note   左轮-800, 右轮+800, 持续480ms
 */
void turn_135_left(void)
{
	move(-800, 800);
	UP_delay_ms(480);
	move(0, 0);
}

/**
 * @brief  原地右转约135度
 * @note   左轮+800, 右轮-800, 持续480ms
 */
void turn_135_right(void)
{
	move(800, -800);
	UP_delay_ms(480);
	move(0, 0);
}

/**
 * @brief  原地掉头约180度
 * @note   左轮-800, 右轮+800, 持续750ms
 */
void turn_180(void)
{
	move(-800, 800);
	UP_delay_ms(750);
	move(0, 0);
}

/**
 * @brief  执行上台动作序列
 * @note   步骤: 1.关闭传感器扫描(防干扰)
 *               2.后退对准擂台(1s)
 *               3.左转45°调整朝向
 *               4.重新开启传感器扫描
 */
void climb_stage(void)
{
	stage_scan_flag = 0;		// 关闭传感器扫描，专心做动作
	move(0, 0);
	UP_delay_ms(100);

	move(-1023, -1023);		// 后退对准擂台
	UP_delay_ms(1000);

	move(0, 0);
	UP_delay_ms(100);

	turn_45_left();		// 左转调整朝向

	stage_scan_flag = 1;		// 重新开启传感器扫描
}

/**
 * @brief  敌人方位检测
 * @note   根据各方向红外测距值判断敌人方位，设置fight_flag
 *         正前方优先级最高；连续3个20ms周期未检测到才确认丢失
 *         fight_flag 含义:
 *           0 = 无敌人
 *           1 = 左前有敌人 (AD1>1100)
 *           2 = 右前有敌人 (AD4>1100)
 *           3 = 正前方有敌人 (AD7+AD8>2300)
 *           4 = 左中有敌人 (AD2>1200)
 *           5 = 右中有敌人 (AD5>1200)
 *           6 = 左后有敌人 (AD3>1200)
 *           7 = 右后有敌人 (AD6>1200)
 *           8 = 后方有敌人 (AD9+AD10>2300)
 */
void enemy_detect(void)
{
	static int lost_count = 0;
	int detected = 0;

	/* 正前方优先，目标进入车头方向后立即直线攻击 */
	if (AD7 + AD8 > 2300)
		detected = 3;
	else if (AD1 > 1100)
		detected = 1;
	else if (AD4 > 1100)
		detected = 2;
	else if (AD2 > 1200)
		detected = 4;
	else if (AD5 > 1200)
		detected = 5;
	else if (AD3 > 1200)
		detected = 6;
	else if (AD6 > 1200)
		detected = 7;
	else if (AD9 + AD10 > 2300)
		detected = 8;

	if (detected)
	{
		/* 检测到敌人时立即更新方向 */
		fight_flag = detected;
		lost_count = 0;
	}
	else
	{
		/* 防止传感器交接或短时遮挡造成一帧丢失 */
		if (lost_count < ENEMY_LOST_CONFIRM_COUNT)
			lost_count++;

		if (lost_count >= ENEMY_LOST_CONFIRM_COUNT)
			fight_flag = 0;
	}
}

/**
 * @brief  四路斜向下光电开关边缘检测
 * @note   检测到台面时输出低电平，失去台面时输出高电平。
 *         高于PHOTO_EDGE_ON_THRESHOLD立即置位；低于PHOTO_EDGE_OFF_THRESHOLD
 *         连续EDGE_RELEASE_CONFIRM_COUNT次才清除，避免边沿附近反复跳变。
 *         edge_flag直接保存四路位掩码，可同时表达多个开关触发。
 */
void edge_detect(void)
{
	static int safe_count[4] = {0};
	int edge_state = edge_flag;
	int i;
	int bit;
	int raw;

	for (i = 0; i < 4; i++)
	{
		bit = 1 << i;
		raw = ad_value[10 + i];

		/* 悬空高电平：一次采样即触发，优先保证安全 */
		if (raw >= PHOTO_EDGE_ON_THRESHOLD)
		{
			edge_state |= bit;
			safe_count[i] = 0;
		}
		/* 重新检测到台面：连续确认两次后解除 */
		else if (raw <= PHOTO_EDGE_OFF_THRESHOLD)
		{
			if (edge_state & bit)
			{
				safe_count[i]++;
				if (safe_count[i] >= EDGE_RELEASE_CONFIRM_COUNT)
				{
					edge_state &= ~bit;
					safe_count[i] = 0;
				}
			}
			else
			{
				safe_count[i] = 0;
			}
		}
		else
		{
			/* 迟滞区内保持原状态，不累计安全次数 */
			safe_count[i] = 0;
		}
	}

	edge_flag = edge_state;
}

/*============ 显式状态机 ============*/
volatile RobotState g_state = STATE_CLIMB;		// 当前状态(全局可观测)

/**
 * @brief  STATE_CLIMB: 执行上台动作, 完成后转到 SEARCH
 */
void state_climb(void)
{
	climb_stage();
	g_state = STATE_SEARCH;
}

/**
 * @brief  STATE_SEARCH: 漫游找敌, 检测到边缘或敌人时转移
 * @note   转移规则:
 *         edge_flag && fight_flag → STATE_DANGER (边缘+敌人)
 *         edge_flag              → STATE_ESCAPE  (仅边缘)
 *         fight_flag             → STATE_ATTACK  (仅敌人)
 */
void state_search(void)
{
	int current_edge = edge_flag;
	int current_fight = fight_flag;

	enemy_scan_flag = 1;

	/* 边缘+敌人同时 → 最高优先级, 制动并避险 */
	if (current_edge && current_fight)
	{
		move(0, 0);
		g_state = STATE_DANGER;
		return;
	}
	/* 仅边缘 → 避险 */
	if (current_edge)
	{
		move(0, 0);
		g_state = STATE_ESCAPE;
		return;
	}
	/* 仅敌人 → 攻击 */
	if (current_fight)
	{
		/* 不插入停车命令，下一轮立即切换为动态差速追踪 */
		g_state = STATE_ATTACK;
		return;
	}

	/* 确认当前没有危险或目标后再前进搜索 */
	move(500, 500);
}

/**
 * @brief  STATE_ATTACK: 根据最新敌人方位进行动态差速追踪
 * @note   不再使用固定角度和固定转向时间。每10ms重新执行一次控制决策：
 *           左前/右前 → 弧线逼近
 *           正前方    → 高速直线攻击
 *           侧方/后方 → 原地转向，直到敌人进入前方
 *           边缘出现  → 立即停止并避险
 */
void state_attack(void)
{
	int current_edge = edge_flag;
	int target = fight_flag;

	/* 边缘安全始终高于攻击 */
	if (current_edge)
	{
		move(0, 0);
		g_state = STATE_ESCAPE;
		return;
	}

	/* enemy_detect已连续确认60ms，target=0表示敌人确实丢失 */
	if (!target)
	{
		move(0, 0);
		g_state = STATE_SEARCH;
		return;
	}

	/* 根据当前敌人方向直接调整左右轮速度，不插入中间停车 */
	switch (target)
	{
		case 1: move( 350,  700); break;	/* 左前：向左弧线逼近 */
		case 2: move( 700,  350); break;	/* 右前：向右弧线逼近 */
		case 3: move( 800,  800); break;	/* 正前：高速直线攻击 */
		case 4: move(-600,  600); break;	/* 左侧：原地左转 */
		case 5: move( 600, -600); break;	/* 右侧：原地右转 */
		case 6: move(-750,  750); break;	/* 左后：快速向左转 */
		case 7: move( 750, -750); break;	/* 右后：快速向右转 */
		case 8: move(-800,  800); break;	/* 正后：固定向左掉头 */

		default:
			move(0, 0);
			g_state = STATE_SEARCH;
			return;
	}

	/* 主循环下一轮会根据最新标志再次调整；传感器实际每20ms更新 */
	UP_delay_ms(ATTACK_CONTROL_PERIOD_MS);
}

/**
 * @brief  STATE_ESCAPE: 根据边缘方位执行避险动作, 完成后回到 SEARCH
 */
void state_escape(void)
{
	int current_edge = edge_flag;

	if (current_edge == EDGE_FRONT_LEFT)
	{
		move(-500, -500); UP_delay_ms(300); turn_45_right();
	}
	else if (current_edge == EDGE_FRONT_RIGHT)
	{
		move(-500, -500); UP_delay_ms(250); turn_45_left();
	}
	else if (current_edge == EDGE_REAR_RIGHT)
	{
		move(500, 500); UP_delay_ms(300); turn_45_left();
	}
	else if (current_edge == EDGE_REAR_LEFT)
	{
		move(500, 500); UP_delay_ms(300); turn_45_right();
	}
	else if (current_edge == EDGE_FRONT_MASK)
	{
		move(-700, -700); UP_delay_ms(400); turn_90_right();
	}
	else if (current_edge == EDGE_REAR_MASK)
	{
		move(700, 700); UP_delay_ms(400); turn_90_right();
	}
	else if (current_edge == EDGE_LEFT_MASK)
	{
		turn_90_right(); move(600, 600); UP_delay_ms(300);
	}
	else if (current_edge == EDGE_RIGHT_MASK)
	{
		turn_90_left(); move(600, 600); UP_delay_ms(250);
	}
	else
	{
		/* 对角、三路或四路同时触发时方向不明确，停车等待状态恢复 */
		move(0, 0); UP_delay_ms(20);
	}

	g_state = STATE_SEARCH;
}

/**
 * @brief  STATE_DANGER: 边缘+敌人同时触发，立即制动并转入避险
 * @note   边缘安全始终高于攻击，避免旧实现因fight_flag持续有效而一直前冲。
 */
void state_danger(void)
{
	move(0, 0);
	g_state = STATE_ESCAPE;
}

/**
 * @brief  主控循环 — 显式状态机调度器
 * @note   状态转移图:
 *
 *         ┌──────────┐  上台完成   ┌──────────┐
 *         │  CLIMB   │──────────→│  SEARCH  │
 *         └──────────┘           └────┬─────┘
 *                                    │
 *                     ┌──────────────┼──────────────┐
 *                     │              │              │
 *                仅敌人          仅边缘        边缘+敌人
 *                     ▼              ▼              ▼
 *              ┌──────────┐   ┌──────────┐   ┌──────────┐
 *              │  ATTACK  │   │  ESCAPE  │   │  DANGER  │
 *              └────┬─────┘   └────┬─────┘   └────┬─────┘
 *                   │              │              │
 *             敌人丢失/边缘     避险完成       制动后避险
 *                   │              │              │
 *                   └──────────────┴──────────────┘
 *                              回到 SEARCH
 */
void main_control(void)
{
	g_state = STATE_CLIMB;

	while (1)
	{
		switch (g_state)
		{
			case STATE_CLIMB:   state_climb();  break;
			case STATE_SEARCH:  state_search(); break;
			case STATE_ATTACK:  state_attack(); break;
			case STATE_ESCAPE:  state_escape(); break;
			case STATE_DANGER:  state_danger(); break;
			default:
				move(0, 0);
				g_state = STATE_SEARCH;
				break;
		}
	}
}
