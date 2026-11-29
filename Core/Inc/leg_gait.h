#ifndef __LEG_GAIT_H
#define __LEG_GAIT_H

#include "leg_angle.h"
#include "PID.h"
#include <stdio.h>              /* sprintf */
#include <math.h>               /* sinf, cosf */
#include "balance.h"
#include "odom.h"

/* ★ 裸机 / FreeRTOS 双兼容：
   原工程跑 FreeRTOS 用 osDelay；本工程是裸机，映射到 HAL_Delay。
   如果以后上 FreeRTOS，定义 USE_FREERTOS 即可。 */
#ifdef USE_FREERTOS
#include "cmsis_os.h"
#else
#define osDelay(x)  HAL_Delay(x)
#endif

#define STAND       (0)
#define MOVE        (1)
#define GAIT_FRAME_GAP   15u	//串口发送间隔(防止驱动板串口缓冲区爆满)
#define GAIT_N           8u	//运动的帧数//8，1000//12，1400
#define GAIT_CYCLE_MS    1000u  //运动周期，ms
#define GAIT_T_FRAME     (GAIT_CYCLE_MS / GAIT_N)   //一帧动作需要的时间   
#define GAIT_OVERHEAD    (24u + GAIT_FRAME_GAP)     //串口发送消息总耗时，24ms是串口两次发送的所需时间
#define GAIT_DWELL       (GAIT_T_FRAME - GAIT_OVERHEAD) //缓冲时间，也就是到下一次动作帧发送的间隔
/* ★ 2026-11-28 从 0.35 改成 0.5。
 *   0.35 时摆动相只占 35%，两组腿相位差 0.5 → 有 30% 的周期
 *   （8 帧里 4 帧：k=0/3/4/7）**六条腿全部贴地**，这时候所有脚都在
 *   相对机身后滑，等于六条腿一起在地上蹭 —— 走起来就是「各自动各自的」。
 *   改 0.5 后两组严丝合缝：任何时候恰好 3 条腾空、3 条支撑，
 *   只剩两个交接帧（脚刚落地/刚起步，Z 本来就是 0）。
 *   ★ 上限就是 0.5，再大两组会同时腾空，六条腿一起离地 = 摔。 */
#define GAIT_SWING_FRAC   0.50f   //摆动相占整个周期的占比（三角步态用 0.5）

/* 每周期步幅 = fx（d 从 -0.5 走到 +0.5 位移正好 1.0 个 fx）。
 *   腿长 L2+L3 = 18.6cm 是硬上限，超过 Leg_IK 就返回中位把腿甩飞。
 *   PC 扫描结论：步幅 20cm → 腿1 rr=19.04 爆；16cm → 17.67 安全。
 *   0.6 缩放把满杆 20cm 压到 12cm，再硬钳一道防止转弯叠加超出去。 */
#define GAIT_STRIDE_SCALE 0.60f
#define GAIT_STRIDE_MAX   12.0f
#define GAIT_Z_STAND     (-8.0f)  //站立时脚端 Z，机身离地 80mm（对齐原厂 HOME_Z=-80）
/* ★ 横移 / 升降的行程上限（2026-11-28）
 *   横移：和 GAIT_V_MAX(20) 同尺度，两者合成后统一钳到 20 —— 超了腿会打架。
 *   升降：±2.5cm。再大 IK 会把小腿顶到行程尽头，GaitSend 会整条腿跳过不写，
 *         表现出来就是「抬到底突然有几条腿不动」。 */
#define GAIT_LAT_MAX     20.0f
/* ★ 2026-11-29：2.5 -> 5.0，让「蹲下」能一次到底。
 *   可达性扫过（PC 侧复刻 Leg_IK）：
 *     -5cm 时六腿 rr = 17.5（上限 L2+L3 = 18.6），膝角比站姿多 52°，留得住余量；
 *     -6cm 时 rr = 18.4 已经贴着上限；-7cm 六条腿全部越界，IK 返回 135/135/180，
 *     GaitSend 跳过越界关节 → 那条腿定住不动 → 会摔。所以 5.0 是能用的最大档。
 *   pad_bh 来自手柄包的 rx_buf[11..12]，网页直接发 h 字段即可，不用加新命令。 */
#define GAIT_Z_RANGE     5.0f
#define GAIT_Z_LIFT      (-1.5f)  //摆动相抬腿高度：相对站高抬 65mm（-8.0 → -1.5）
#define YAW_TURN_SIGN    (1.0f)  //在pid里面要用到的方向常量
#define HOLD_ENTER_DEG   1.5f      /* 进这个范围就停步 */
#define HOLD_EXIT_DEG    3.5f      /* 偏离超过这个才重新转 */

extern volatile float   gait_v;
extern volatile float   gait_turn;
extern volatile float   gait_lat;      /* ★ 横移步幅 cm，正 = 向右（2026-11-28 接上 vy） */
extern volatile float   gait_zoff;     /* ★ 机身升降偏移 cm，正 = 抬高 */
extern volatile uint8_t gait_pid_en;
extern volatile float   gait_yaw_target;
extern volatile uint8_t gait_stop_req; 

// 一个舵机目标：舵机号 + 目标角度（0 ~ SERVO_MAX_DEG）。
typedef struct
{
    uint8_t id;
    float   deg;
} GaitServo;

typedef struct
{
    LegMount *mnt;   // 挂载点（对应你之前的 &LEG1 ~ &LEG6）
    uint8_t   id[3]; /* J1(偏航coxa)、J2(髋femur)、J3(膝tibia) 三个舵机ID */
    float     X0;    /* 站立基准 X 坐标/补偿偏移（中立位X） */
    float     Y0;    /* 站立基准 Y 坐标/补偿偏移（中立位Y） */
    int       lr;    /* 左右标识：LEFT_LEG / RIGHT_LEG */
    uint8_t   grp;   /* 腿分组：0 = A组，1 = B组（三角步态A/B交替组） */
} GaitLeg;

void gait_init(GaitServo *list,volatile uint8_t *mode);

/* ★ 一键站起（2026-11-28）：把 18 颗算成真 STAND 姿态填进 list（不发送）。
 *   以前「全站起」是 18 路一律 90°，而 90° 只是舵机机械中位，
 *   不是站姿 —— 一点下去机器人就塌。真站姿要用 X0/Y0/ZSTAND 过 IK 算。 */
void Gait_StandPose(GaitServo *list);
void leg_gait(GaitServo *list,volatile uint8_t *mode,volatile uint8_t *want_mode);

#endif
