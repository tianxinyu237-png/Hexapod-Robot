/* ============================================================================
   leg_gait.c  --  六足三角步态（tripod gait）
   ============================================================================*/
#include "leg_gait.h"
#include "leg_pca.h"      /* ★ PCA9685 驱动（替代原 leg.h 总线舵机） */

extern LegMount LEG1, LEG2, LEG3, LEG4, LEG5, LEG6;
extern PID Zhuanwan_PID;
extern volatile float Yaw;
extern volatile float vYaw;

volatile float gait_v    = 0.0f;   /* 前进步幅 cm，负 = 后退   *///移动12
volatile float gait_turn =  0.0f;   /* 转弯步幅 cm，正 = 右转   *///原地转弯8
volatile float gait_lat  =  0.0f;   /* 横移步幅 cm，正 = 向右（2026-11-28 接上 vy） */
volatile float gait_zoff =  0.0f;   /* 机身升降偏移 cm，正 = 抬高 */
volatile uint8_t gait_pid_en     = 1;      //0：开环模式//1：闭环模式
volatile float   gait_yaw_target = 0.0f;   //目标角度	
volatile uint8_t gait_mode;
volatile uint8_t gait_want_mode=STAND;//移动模式
/* ---- 停车 ---- */
volatile uint8_t gait_stop_req = 0;     /* 外部置 1 请求停车 */
static   uint8_t gait_stopping = 0;     /* 内部状态：停车流程进行中 */

static uint8_t gait_hold = 0u;		   //转弯反馈标志位
/* ---------------------------------------------------------------------------
 * 每条腿的配置
 * -------------------------------------------------------------------------*/
 
static const GaitLeg leg_cfg[6] =
{
    { &LEG1, { 0,  1,  2},   18.0f,  18.0f,  LEFT_LEG , 0 },   /* 前左 A */
    /* ★ 2026-11-28 中腿 Y0 从 25.5 收到 22：25.5 时站姿 rr 已经 16.16（上限 18.6），
     *   横移稍微一摆 Y 到 31.5，rr 冲到 21.2，IK 直接返回中位甩腿。
     *   收到 22 后站姿 rr=13.6，横移 ±6cm 全程 10.5~18.2，留得住。 */
    { &LEG2, { 3,  4,  5},    0.0f,  22.0f,  LEFT_LEG , 1 },   /* 中左 B */
    { &LEG3, { 6,  7,  8},  -18.0f,  18.0f,  LEFT_LEG , 0 },   /* 后左 A */
    { &LEG4, { 9, 10, 11},   18.0f, -18.0f,  RIGHT_LEG, 1 },   /* 前右 B */
    { &LEG5, {12, 13, 14},    0.0f, -22.0f,  RIGHT_LEG, 0 },   /* 中右 A */
    { &LEG6, {15, 16, 17},  -18.0f, -18.0f,  RIGHT_LEG, 1 }    /* 后右 B */
};//这里记录的是每条腿站立状态的数据，也是腿部摆动的中立位置
/* ★ 舵机号必须是 0~17（2026-11-24 统一）：
 *   驱动 Servo_Map() 按 0~17 分片（0~8 走 0x40、9~17 走 0x41），
 *   调试台的 id 范围也是 0~17。这里原来照抄原 Arduino 的 1~18，
 *   结果 id=18 会被 leg_pca.c 的越界过滤直接丢掉 —— 后右腿小腿永远不动。
 *   改前务必确认 PCA9685 是从 CH0 开始插的。 */

/* ---------------------------------------------------------------------------
 * 单腿足端轨迹，参数 s 是这条腿自己的归一化相位
 *
 * 支撑相必须保持匀速：脚踩在地上不动时，机身是按固定速度前进的，
 * 这里加缓动会让整个机器人一顿一顿。所有"仿生感"的修饰都应该放在摆动相。
 *
 * 椭圆弧的足部轨迹是"抬起"和"前摆"同时进行，走出来的是一条圆弧，
 * -------------------------------------------------------------------------*/
static void GaitTraj(float s, float *d, float *Z)
{
	//GAIT_SWING_FRAC:摆动相在整个周期的占比,s代表的是当前运动进度
    if (s < GAIT_SWING_FRAC)						  //s<GAIT_SWING_FRAC,处于摆动比例-------------------抬脚
    {
        float u  = s / GAIT_SWING_FRAC;               //摆动相进度 0 -> 1 
        float lz = sinf(PI * u);                      // 抬升剖面 

        *d = -0.5f * cosf(PI * u);	//*d=[-0.5,+0.5],这是一个当前足部摆动位置的量，*d=0的时候在中立位
													  //此处不直接使用*d=-0.5+u,是为了摆动的仿生感，两边慢中间快
		                                              //*d具体用法见GaitPose函数
			//**翻译成人话：脚的位置 = 站立位置 + 进度 × 步幅。**
        /* 整条 Z 曲线跟着 gait_zoff 平移：机身抬高 = 脚端相对机身更深 */
        *Z = (GAIT_Z_STAND - gait_zoff) + (GAIT_Z_LIFT - GAIT_Z_STAND) * lz * lz;
    }
    else                  //-------------------蹬地
    {
        float v = (s - GAIT_SWING_FRAC) / (1.0f - GAIT_SWING_FRAC);     /* 支撑相进度 0 -> 1 */

        *d = 0.5f - v;								  //支撑相保持匀速
        *Z = GAIT_Z_STAND - gait_zoff;
    }
}

/* ---------------------------------------------------------------------------
 * 拼一帧带 {} 的组指令并发出去，最多 9 个舵机。
 *   '{' + 9 * 15 + '}' + 结束符 = 138 字节
 * 用静态缓冲，不占任务栈。
 * -------------------------------------------------------------------------*/
/* ★ PCA9685 版：不再拼字符串，改用结构体数组直接喂 Servo_SyncDeg。
 *
 * ★ 注意：调用方传进来的 list 必须有 **SERVO_NUM(18) 个元素**。
 *   gait_init() 只用 list[0..8]（分批归位），
 *   leg_gait()  要用满 list[0..17]（两组腿一次写）。
 *   所以在 main.c 里必须声明：GaitServo list[18];
 *   写成 list[9] 会在 leg_gait() 里越界。 */

/* ============================================================================
 * ★ PCA9685 版 GaitSend
 *
 * 原版：把 n 个舵机拼成 "{#000P1500T0080!...}" 从 UART5 发给总线舵机板，
 *       舵机板内部做梯形速度规划，所以 ms 是"舵机自己的运动时间"。
 *
 * 本版：PCA9685 没有"过渡时间"寄存器，必须软件插值。
 *       直接调 Servo_SyncDeg()，它在 ms 内分步写 PWM —— 阻塞但让出 CPU。
 *
 * 参数含义不变，上层调用点只需把 ms 从 110 改成整帧时间。
 * ==========================================================================*/
static void GaitSend(const GaitServo *list, uint8_t n, uint16_t ms)
{
    uint8_t ids[SERVO_NUM];
    float   degs[SERVO_NUM];
    uint8_t k = 0;
    uint8_t i;

    if (list == NULL)
    {
        return;
    }

    if (n > SERVO_NUM)
    {
        n = SERVO_NUM;
    }

    for (i = 0; i < n; i++)
    {
        float d = list[i].deg;

        /* 角度越界就跳过这个关节，而不是悄悄夹到行程尽头。
           少动一个关节远比把舵机顶死在极限位置容易发现和排查。 */
        if (d < 0.0f || d > (float)SERVO_MAX_DEG)
        {
            continue;
        }

        ids[k]  = list[i].id;
        degs[k] = d;
        k++;
    }

    if (k == 0u)
    {
        return;
    }

    Servo_SyncDeg(ids, degs, k, ms);
}

static float YawPid(void)
{
    Zhuanwan_PID.Target_Val = (int16_t)gait_yaw_target;
	
	if (gait_v < 0.0f)//后退pid参数
    {
       Zhuanwan_PID.Kp = 0.22f;
       Zhuanwan_PID.Ki = 0.028f;
       Zhuanwan_PID.Kd = 0.140f;
    }
	else if(gait_v == 15.0f)//高速前进，不稳定，慎用
	{
		Zhuanwan_PID.Kp=0.1f;            
		Zhuanwan_PID.Ki=0.02f;               
		Zhuanwan_PID.Kd=0.066f;
	}
	else if(gait_v == 10.0f)//正常前进，比较稳定
	{
		Zhuanwan_PID.Kp=0.22f; 
		Zhuanwan_PID.Ki=0.028f;
		Zhuanwan_PID.Kd=0.130f;
	}
	else//闭环停止状态，温和一点的参数
	{
		Zhuanwan_PID.Kp = 0.20f;//0.12
		Zhuanwan_PID.Ki = 0.015f;
		Zhuanwan_PID.Kd = 0.08f;
	}
    /* ★ 注意：Yaw / vYaw 来自 jy61p_stub.c，本机没有 IMU，两者恒为 0。
     *   所以这个 PID 的误差恒等于目标值、D 项恒为 0 —— 闭环是空转，不是 bug。
     *   装了真 JY61P 之后这段才真正生效，无需改代码。 */
    return YAW_TURN_SIGN * AnglePID_Realise(&Zhuanwan_PID, Yaw,vYaw);
}

/* ---------------------------------------------------------------------------
 * 把 gl[base]、gl[base+1]、gl[base+2] 这三条腿在全局相位 s 时的姿态
 * 填进 list[0..8]。每条腿自己加上所属组的相位偏移。
 * -------------------------------------------------------------------------*/
/* 角度限幅，范围和 GaitSend 的判据保持一致：
 *   GaitSend: if (d < 0 || d > SERVO_MAX_DEG) → continue（这条关节整条不写）
 *   ★ SERVO_MAX_DEG 是 270 不是 180（leg_pca.h:25，180° 以上同斜率外推）。
 *     站姿表里就有 200 这种值 —— 之前按 180 夹，把腿1 的髋从 200 砍到 180，
 *     一烧进去机器人当场站歪。别再用 180 当上限。 */
static float gait_clamp_deg(float v)
{
    if (v < 0.0f)
    {
        return 0.0f;
    }

    if (v > (float)SERVO_MAX_DEG)
    {
        return (float)SERVO_MAX_DEG;
    }

    return v;
}

static void GaitPose(GaitServo *list, uint8_t base, float s, uint8_t mode)
{
    uint8_t i;
	const GaitLeg *L  = NULL;
    for (i = 0; i < 3; i++)
    {
		L = &leg_cfg[base + i];  
        float ls = L->grp ? (s + 0.5f) : s;   /* 这条腿自己的相位--------灵魂 */
        float X,Y,Z,d,fx,fy;
        LegAngle a;

        if (ls >= 1.0f)
        {
            ls -= 1.0f;
        }
				
		if (mode == STAND)
        {
            /* ★ 有实测站姿表就直接照表下发，绕开 IK（2026-11-28）
             *   leg_cfg 的 X0/Y0 是抄来的几何，跟实机装配对不上：
             *   腿2/腿5 用 Y0=25.5，IK 给的小腿角比腿1 大 30°，站上去就是歪的。
             *   表里存的是人手工摆正那一次的实测角，装歪哪条腿就调哪条。 */
            if (Stand_Ready() != 0u)
            {
                float d1 = 0.0f, d2 = 0.0f, d3 = 0.0f;

                /* ★ 2026-11-28：站姿也要能升降。
                 *
                 *   站姿表存的是人手工摆正那一次的实测角，走这里就 continue，
                 *   压根不经过 IK —— 所以光改下面那句 Z 是没用的（试过，纹丝不动）。
                 *
                 *   要知道「Z 变这么多，三个关节各让多少度」，最稳的办法是
                 *   用 IK 在基准 Z 和当前 Z 各算一遍，取**差值**叠到实测角上。
                 *   差分把 leg_cfg 几何跟实机对不上造成的绝对误差消掉一大半，
                 *   而「装歪哪条腿就调哪条」的实测补偿原样留着。 */
                if (gait_zoff != 0.0f)
                {
                    LegAngle a0 = Leg_Solve(L->mnt, L->X0, L->Y0, GAIT_Z_STAND,           -1, L->lr);
                    LegAngle a1 = Leg_Solve(L->mnt, L->X0, L->Y0, GAIT_Z_STAND - gait_zoff, -1, L->lr);

                    d1 = a1.theta1_real - a0.theta1_real;
                    d2 = a1.theta2_real - a0.theta2_real;
                    d3 = a1.theta3_real - a0.theta3_real;
                }

                /* 叠完必须自己限幅：GaitSend 对 <0 或 >180 的关节是整条**跳过不写**，
                 * 越界了就会看到某条腿突然定住不动。 */
                list[i * 3 + 0].id  = L->id[0];
                list[i * 3 + 0].deg = gait_clamp_deg(Stand_Deg(L->id[0]) + d1);
                list[i * 3 + 1].id  = L->id[1];
                list[i * 3 + 1].deg = gait_clamp_deg(Stand_Deg(L->id[1]) + d2);
                list[i * 3 + 2].id  = L->id[2];
                list[i * 3 + 2].deg = gait_clamp_deg(Stand_Deg(L->id[2]) + d3);
                continue;
            }

            // 站立：不迈步、不抬腿 
            X = L->X0;
            Y = L->Y0;
            Z = GAIT_Z_STAND - gait_zoff;
        }
        else
        {
            // ---- 核心 6 行：方向 + 步幅现算 ---- 
            float rr = sqrtf(L->X0 * L->X0 + L->Y0 * L->Y0);

            /* ★ 2026-11-28 加横移。原理：
             *   平移速度 (gait_v, gait_lat) 对六条腿是同一个方向的矢量，
             *   转向那项是绕机身中心的切向速度，与这条腿的方位角垂直。
             *   两个矢量直接相加就是这条腿该走的方向 —— 不用逐腿解算。 */
            fx = gait_v   + gait_turn * ( L->Y0 / rr);   // 前进 + 横移 + 转弯X
            fy = gait_lat - gait_turn * ( L->X0 / rr);   // 横移 + 转弯Y

            /* ★ 2026-11-28 步幅缩放 + 硬钳位 —— 这是「六条腿各自动各自的」的根因。
             *
             *   上面算出来的 fx/fy 数值上就是「一个步态周期的步幅 cm」，
             *   d ∈ [-0.5, +0.5]，所以脚会在中立位前后各摆 fx/2。
             *
             *   x0 摆到 18 + 20/2 = 28cm 的位置时，腿 1 的
             *   rr = sqrt((r-y2)^2 + dz^2) 会冲到 19.0，而 r_max = L2+L3 = 18.6。
             *   Leg_IK 一旦 rr > r_max 就直接返回 135/135/180（leg_angle.c:131-139），
             *   整条腿当场甩到中位 —— 六条腿轮流甩，看着就是各跳各的。
             *
             *   PC 上按同一套公式扫过：步幅 16cm 时最紧的腿 rr=17.67 还行，
             *   20cm 时 19.04 就爆了。所以先乘 0.6 再硬钳到 ±12cm。 */
            fx *= GAIT_STRIDE_SCALE;
            fy *= GAIT_STRIDE_SCALE;

            if (fx >  GAIT_STRIDE_MAX) { fx =  GAIT_STRIDE_MAX; }
            if (fx < -GAIT_STRIDE_MAX) { fx = -GAIT_STRIDE_MAX; }
            if (fy >  GAIT_STRIDE_MAX) { fy =  GAIT_STRIDE_MAX; }
            if (fy < -GAIT_STRIDE_MAX) { fy = -GAIT_STRIDE_MAX; }
			
			 if (gait_hold)                 
            {
                X = L->X0;  Y = L->Y0;  Z = GAIT_Z_STAND - gait_zoff;
            }
			else
			{
				GaitTraj(ls, &d, &Z);        // d ∈ [-0.5, +0.5] 

				X = L->X0 + d * fx;			//假如fx是12cm,fx*d之后就代表腿部会在相对于中立位[-6,+6]的位置移动
				Y = L->Y0 + d * fy; 			//此处同理，L->X0，L->Y0就是中立位，此处可得到绝对位置X,Y
			}        
        }
		Level_Rotate(&X, &Y, &Z);  
		//Z += Level_Z(L->X0, L->Y0); 
		
				a = Leg_Solve(L->mnt, X, Y, Z, -1, L->lr);//坐标→三个角度 不能乱改，把-1改成+1，膝盖翻折

        if (Stand_Ready() != 0u)
        {
            /* ★ 2026-11-28 行走也改成「实测站姿 + IK 增量」。
             *
             *   原来这里直接下发 IK 绝对值，而 IK 的 X0/Y0 跟实机装配对不上，
             *   于是从站姿切进行走的那一帧，腿会从实测角直接跳到 IK 角：
             *   实测 L1 髋 200，IK 给 146，一跳 54 度 —— 一推杆六条腿各跳各的，
             *   这是除了「步幅够不到」之外的另一半原因。
             *
             *   拿实测站姿做基准，只叠 IK 的**差值**：d=0 时增量恒为 0，
             *   站着不动和刚开始迈步的角度完全连续。 */
            LegAngle b = Leg_Solve(L->mnt, L->X0, L->Y0, GAIT_Z_STAND, -1, L->lr);

            /* 目标够不到时 Leg_IK 返回哨兵 135/135/180（leg_angle.c:131-139）。
             * 拿这个当增量会把腿甩出十万八千里，所以检测到就用基准角 ——
             * 这一帧这条腿不动，比乱甩安全。看到腿偶尔定一下，就是撞到可达边界了。 */
            if ((a.theta1_real == 135.0f) && (a.theta2_real == 135.0f) && (a.theta3_real == 180.0f))
            {
                a = b;
            }

            list[i * 3 + 0].deg = gait_clamp_deg(Stand_Deg(L->id[0]) + (a.theta1_real - b.theta1_real));
            list[i * 3 + 1].deg = gait_clamp_deg(Stand_Deg(L->id[1]) + (a.theta2_real - b.theta2_real));
            list[i * 3 + 2].deg = gait_clamp_deg(Stand_Deg(L->id[2]) + (a.theta3_real - b.theta3_real));
        }
        else
        {
            list[i * 3 + 0].deg = a.theta1_real;
            list[i * 3 + 1].deg = a.theta2_real;
            list[i * 3 + 2].deg = a.theta3_real;
        }

        list[i * 3 + 0].id  = L->id[0];
        list[i * 3 + 1].id  = L->id[1];
        list[i * 3 + 2].id  = L->id[2];
        list[i * 3 + 1].id = L->id[1];
        list[i * 3 + 2].id = L->id[2];
    }
}

void gait_init(GaitServo *list,volatile uint8_t *want_mode)
{	
    uint8_t base;

    /* ★ 2026-11-25 修两处：
     *
     * 【bug 1】原来写 GaitPose(list, base, ...) + GaitSend(list, 9, ...)，
     *   但 GaitPose 内部固定写 list[i*3+...]（i 只取 0~2），不认 base。
     *   所以 base=3 那一轮把**前 9 路**覆盖成了腿 4/5/6 的站姿，腿 1~3 的
     *   舵机先到自己位置、再猛甩到隔壁腿的位置。对六足来说左右腿角度是
     *   镜像的，这一甩幅度极大，浪涌电流也最大。
     *
     * 【bug 2】GaitSend(list, 9, ...) 永远只发前 9 路，list[9..17] 从头到尾
     *   没被初始化，腿 4~6 在 gait_init 阶段是零值/残留值。
     *
     * 修法：指针跟着 base 偏移（跟 leg_gait() 里的写法保持一致），
     *   并且分批归位 —— 一次 9 路、批间停 250ms，浪涌电流减半。 */
    for (base = 0; base <= 3; base += 3)
    {
        GaitPose(&list[base * 3], base, 0.0f, *want_mode);
        GaitSend(&list[base * 3], 9, 400);
        osDelay(250);
    }
    osDelay(300);
}

/* ══════════════════════════════════════════════════════════════════
 *  一键站起（2026-11-28）
 *
 *  「全站起」原来写 18 路一律 90°，结果机器人一按就塌 —— 90° 是舵机
 *  机械中位，不是站姿。真站姿是 X = X0、Y = Y0、Z = ZSTAND 经 IK 算出
 *  的那一组角（实测腿1 = 髋146 / 大腿150 / 小腿87）。
 *
 *  这里直接复用 STAND 分支的算法，逐腿算好填进 list，发送由调用方负责。
 *  注意 GaitPose 只写 list[i*3+0..2]（i 取 0~2），所以指针必须跟着 base
 *  偏移，否则第二轮会把前 9 路覆盖成后三条腿的角度。
 * ══════════════════════════════════════════════════════════════════ */
void Gait_StandPose(GaitServo *list)
{
    uint8_t base;

    for (base = 0; base <= 3; base += 3)
    {
        GaitPose(&list[base * 3], base, 0.0f, STAND);
    }
}

void leg_gait(GaitServo *list,volatile uint8_t *mode,volatile uint8_t *want_mode)
{
	uint8_t k;
	float s;
	
	for (k = 0; k < GAIT_N; k++)
    {
		Level_Update();						// 252 调平
		
		float w_now = 0.0f;				// 255 相位
        s = (float)k / (float)GAIT_N;
		
		        /* ===== 停步判断 =====
         * 注意：原地转弯（gait_v == 0 但 gait_turn != 0）也是"走路"。
         *       这里曾经只判 gait_v == 0，导致开环左右转一步都不迈。 */
        if ((*mode != STAND) && (gait_pid_en != 0u) &&
            (gait_v == 0.0f) && (gait_lat == 0.0f) && (gait_turn == 0.0f))
        {
            /* 闭环停止：误差小就停步，偏多了就自动纠正 */
            float err = Yaw - gait_yaw_target;

            while (err >  180.0f) err -= 360.0f;
            while (err < -180.0f) err += 360.0f;

            if (gait_hold == 0u)
            {
                if ((err > -HOLD_ENTER_DEG) && (err < HOLD_ENTER_DEG))
                {
                    gait_hold = 1u;
                }
            }
            else if ((err < -HOLD_EXIT_DEG) || (err > HOLD_EXIT_DEG))
            {
                gait_hold = 0u;
            }
        }
        else if ((*mode != STAND) && (gait_pid_en == 0u) &&
                 (gait_v == 0.0f) && (gait_turn == 0.0f) && (gait_lat == 0.0f))
        {
            /* 开环，且前进/横移/转弯全为 0 → 停步
             * ★ 2026-11-28 补 gait_lat：原来漏判，纯横移时这里判 hold=1，
             *   行走改成「实测站姿 + 增量」之后就变成增量恒为 0 → 一步都不迈。 */
            gait_hold = 1u;
        }
        else
        {
            gait_hold = 0u;        /* 有任何运动意图，正常迈步 */
        }

        /* ===== 停车流程 ===== */

        /* ① 在 d≈0 的安全点踩刹车：步幅锁 0，脚就地垂直落下 */
        if (gait_stop_req && (gait_stopping == 0u) && ((k == 2u) || (k == (GAIT_N / 2u + 2u))))
        {
            gait_v        = 0.0f;
            gait_turn     = 0.0f;
            gait_stopping = 1u;
            gait_stop_req = 0u;
			
			Zhuanwan_PID.Integral   = 0.0f;
            Zhuanwan_PID.LastError  = 0.0f;
            Zhuanwan_PID.Output_Val = 0.0f;
        }

        /* ② 再走 3 拍，等还在空中那组腿落地， */
        if ((gait_stopping != 0u) && ((k == 5u) || (k == (GAIT_N / 2u + 3u))))
        {
            //*mode         = STAND;
            //*want_mode    = STAND;
            gait_stopping = 0u;
        }
		
        /* ===== 正常模式切换（停车中不响应）===== */
        if ((gait_stopping == 0u) && ((k == 2u) || (k == (GAIT_N / 2u + 3u))) && (*want_mode != *mode))
        {
            *mode = *want_mode;
        }

        /* ===== 航向环（停车中不介入，免得把 gait_turn 拉回去）===== */
        if ((*mode != STAND) && (gait_pid_en != 0u) && (gait_stopping == 0u))
        {
            /* 航向环每拍都算（微分连续），但只在 d≈0 处生效，避免脚突变 */
            w_now = YawPid();

            if ((k == 2u) || (k == (GAIT_N / 2u + 2u)))
            {
                gait_turn = w_now;
            }
        }

        /* ★ PCA9685 版：两组一次算完、一次写 18 路
         *
         * 原来分两批发是给总线舵机板的串口缓冲区分压（每批之间 osDelay(20)）。
         * PCA9685 是一次 I2C 写一路，9 路≈1ms（400k）/4ms（100k），
         * 不需要这个间隔；而且分成两批意味着两组腿**不同步**起跳，
         * 三角步态的相位会差 20ms。合并成一批后 18 个关节严格同步。
         *
         * 注意 GaitPose 内部总是写 list[0..8]，
         * 所以第二组传 list + 9 让它落到 list[9..17]。 */
        GaitPose(list,     0, s, *mode);       /* 腿 0/2/4 → list[0..8]  */
        GaitPose(list + 9, 3, s, *mode);       /* 腿 1/3/5 → list[9..17] */

        GaitSend(list, 18, GAIT_T_FRAME - GAIT_FRAME_GAP);



		if ((*mode == MOVE) && (gait_hold == 0u))//里程计计算，累加，发送至上位机之后清零
        {
            Odom_Add(gait_v * ODOM_K_STRIDE / (float)GAIT_N);
        }
		
        /* 喘息时间 —— 不要删！！！
         *
         * ★ 原值是 GAIT_DWELL = 125 - 39 = 86ms，
         *   因为原来要扣掉两次串口发送的 24ms 和 20ms 批间隔。
         *   现在插值本身占满 (GAIT_T_FRAME - GAIT_FRAME_GAP) = 110ms，
         *   剩下的就是 GAIT_FRAME_GAP = 15ms，留给 osDelay 让出 CPU、
         *   跑里程计和蓝牙任务。 */
        osDelay(GAIT_FRAME_GAP);
    }	
}
