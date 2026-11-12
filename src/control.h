#ifndef _CONTROL_H
#define _CONTROL_H

/*
 * control.h — 轮式格斗机器人核心控制模块头文件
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
 *   左右各一路编码器反馈，构成两侧独立速度PI闭环
 *   差速转向: 左右速度不同时原地转弯
 */

/*============ 传感器判定阈值 ============*/
#define PHOTO_EDGE_ON_THRESHOLD      2500	// 高于此值立即判定失去台面
#define PHOTO_EDGE_OFF_THRESHOLD     1500	// 低于此值判定重新检测到台面
#define EDGE_RELEASE_CONFIRM_COUNT   2	// 连续安全2次(40ms)才解除边缘状态
#define START_TRIGGER_THRESHOLD      1000	// AD15/AD16同型号光电开关，手挡低于此值触发启动

/*============ 动态攻击参数 ============*/
#define ENEMY_LOST_CONFIRM_COUNT     3	// 连续丢失3次(60ms)才确认敌人消失
#define ATTACK_CONTROL_PERIOD_MS    10	// 动态差速控制更新周期

/*============ 四路防掉台开关位标志 ============*/
#define EDGE_FRONT_LEFT   0x01	// AD11 左前
#define EDGE_FRONT_RIGHT  0x02	// AD12 右前
#define EDGE_REAR_RIGHT   0x04	// AD13 右后
#define EDGE_REAR_LEFT    0x08	// AD14 左后
#define EDGE_FRONT_MASK   (EDGE_FRONT_LEFT | EDGE_FRONT_RIGHT)
#define EDGE_REAR_MASK    (EDGE_REAR_LEFT | EDGE_REAR_RIGHT)
#define EDGE_LEFT_MASK    (EDGE_FRONT_LEFT | EDGE_REAR_LEFT)
#define EDGE_RIGHT_MASK   (EDGE_FRONT_RIGHT | EDGE_REAR_RIGHT)

/*============ 传感器数据 ============*/
#define AD_CHANNEL_COUNT 16

/* 连续数组便于按通道遍历；volatile用于中断与主循环之间共享 */
extern volatile int ad_value[AD_CHANNEL_COUNT];

/* 保留AD1~AD16名称，兼容现有检测与控制代码 */
#define AD1  (ad_value[0])	// 左前红外测距
#define AD2  (ad_value[1])	// 左中红外测距
#define AD3  (ad_value[2])	// 左后红外测距
#define AD4  (ad_value[3])	// 右前红外测距
#define AD5  (ad_value[4])	// 右中红外测距
#define AD6  (ad_value[5])	// 右后红外测距
#define AD7  (ad_value[6])	// 前左红外测距
#define AD8  (ad_value[7])	// 前右红外测距
#define AD9  (ad_value[8])	// 后左红外测距
#define AD10 (ad_value[9])	// 后右红外测距
#define AD11 (ad_value[10])	// 左前防掉台光电开关
#define AD12 (ad_value[11])	// 右前防掉台光电开关
#define AD13 (ad_value[12])	// 右后防掉台光电开关
#define AD14 (ad_value[13])	// 左后防掉台光电开关
#define AD15 (ad_value[14])	// 右启动光电开关（与AD11~AD14同型号）
#define AD16 (ad_value[15])	// 左启动光电开关（与AD11~AD14同型号）

/*============ 状态标志 (由中断写入, 主循环读取, 必须 volatile 防止编译器缓存) ============*/
extern volatile int edge_flag;			// 四路边缘位掩码 (0=安全, bit0~bit3对应AD11~AD14)
extern volatile int fight_flag;			// 敌人方位标志 (0=无敌人, 1~8=不同敌人方位)
extern volatile int stage_scan_flag;		// 中断中ADC扫描开关 (1=允许扫描传感器, 0=禁止)
extern volatile int enemy_scan_flag;		// 中断中敌人检测开关 (1=允许检测敌人, 0=禁止)

/*============ 电机速度 ============*/
#define MOTOR_MAX_TARGET_OMEGA  30.0f	// 1023指令对应30rad/s目标输出轴角速度

extern int motor_left_speed;		// 左侧目标速度指令(-1023~1023)
extern int motor_right_speed;	// 右侧目标速度指令(-1023~1023)

/*============ 传感器采集 ============*/
extern void scan(void);

/*============ 状态检测 ============*/
extern void enemy_detect(void);	// 敌人方位检测, 设置 fight_flag
extern void edge_detect(void);		// 边缘方位检测, 设置 edge_flag

/*============ 差速运动控制 ============*/
void move(int left_speed, int right_speed);
void turn_45_left(void);		// 原地左转约45度
void turn_45_right(void);		// 原地右转约45度
void turn_90_left(void);		// 原地左转约90度
void turn_90_right(void);		// 原地右转约90度
void turn_135_left(void);		// 原地左转约135度
void turn_135_right(void);		// 原地右转约135度
void turn_180(void);			// 原地掉头约180度

/*============ 台上台下 ============*/
void climb_stage(void);			// 执行上台动作序列

/*============ 显式状态机 ============*/
typedef enum {
	STATE_CLIMB = 0,		// 上台(开环动作序列)
	STATE_SEARCH,			// 搜索(漫游找敌)
	STATE_ATTACK,			// 攻击(朝敌推进)
	STATE_ESCAPE,			// 边缘避险(后退转向)
	STATE_DANGER			// 边缘+敌人同时(立即制动并转入避险)
} RobotState;

extern volatile RobotState g_state;		// 当前状态(显式, 可观测)

void state_climb(void);		// STATE_CLIMB  的执行+转移逻辑
void state_search(void);	// STATE_SEARCH 的执行+转移逻辑
void state_attack(void);	// STATE_ATTACK 的执行+转移逻辑
void state_escape(void);	// STATE_ESCAPE 的执行+转移逻辑
void state_danger(void);	// STATE_DANGER 的执行+转移逻辑
void main_control(void);	// 主控循环入口(状态机调度器)

#endif
