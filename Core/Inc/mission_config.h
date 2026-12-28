#ifndef __MISSION_CONFIG_H
#define __MISSION_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 无机械臂组赛题任务集中配置头文件。
 * 所有实车标定参数（速度、IMU 航向控制、视觉超时、场地几何尺寸、提示开关）统一在此调整。
 */

/* ======================== 1. 速度与电机参数 ======================== */
/* 目标巡航速度（cm/s，双轮编码器速度闭环控制） */
#define MISSION_SPEED_STRAIGHT_CMS         18.0f   /* 直道平稳巡航速度（cm/s） */
#define MISSION_SPEED_ARC_CMS              13.0f   /* R30/R50 圆弧慢速巡航速度（cm/s） */
#define MISSION_SPEED_ARC_SLOW_CMS         11.0f   /* 圆弧末端与切直道软接管速度（cm/s） */
#define MISSION_SPEED_ALIGN_CMS            14.0f   /* 断线/路口前移对齐与空白直行速度（cm/s） */

/* 双轮速度环前馈 + PI 参数（10 ms 固定周期执行） */
#define MISSION_SPD_FF_BASE                335.0f  /* 起转死区前馈偏置（略低于 400 让 PI 顺滑接管） */
#define MISSION_SPD_FF_K                   4.2f    /* 速度前馈系数（PWM / (cm/s)） */
#define MISSION_SPD_KP                     7.5f    /* 速度比例增益 */
#define MISSION_SPD_KI                     0.85f   /* 每 10 ms 步长积分增益 */
#define MISSION_SPD_INT_LIMIT              190.0f  /* 抗积分饱和限幅 */
#define MISSION_SPD_PWM_MAX                720     /* 速度环单轮最大输出 PWM */

/* 厘米级精确圆心对齐宏（取代电池相关的毫秒盲猜） */
#define MISSION_GAP_PIVOT_ALIGN_CM         9.5f    /* 断线端对齐靠后圆心前移距离（cm） */
#define MISSION_GAP_REJOIN_ADVANCE_CM      3.5f    /* 空白区见 2/3 号线后微前移对齐距离（cm） */
#define MISSION_PIVOT_ALIGN_CM             9.5f    /* 十字路口对齐靠后圆心前移距离（cm） */

#define MISSION_BASE_SPEED                 405     /* 兼容保留：巡航/对正基准 PWM */
#define MISSION_SLOW_SPEED                 405     /* 兼容保留：空白区/精细段直行 PWM */
#define MISSION_TRACK_STRAIGHT_BASE_PWM    385     /* 兼容保留：循迹直行慢速滚动基准 PWM */
#define MISSION_TRACK_KICK_MS              80U     /* 兼容保留：起步轻推时长（ms） */
#define MISSION_ARC_BASE_PWM               375     /* 兼容保留：圆弧内慢速滚动基准 PWM */
#define MISSION_ARC_SLOW_OUTER_PWM         435     /* 兼容保留：圆弧末端降速外轮上限 */
#define MISSION_ARC_CRUISE_OUTER_PWM       445     /* 兼容保留：圆弧全程巡航外轮上限 */
#define MISSION_TURN_MAX_PWM               480     /* 兼容 max_pwm 参数，仅用于选择常速档 */
#define MISSION_MERGE_TURN_PWM             440     /* 兼容旧版水平段搜线，选择慢速档 */
#define MISSION_MERGE_PIVOT_PWM            470     /* 交界处单侧前进直角转弯 PWM */
#define MISSION_MOTOR_PWM_MAX              999     /* 电机驱动 PWM 上限 */

/* 宽时间兜底保护换算（cm -> ms，里程计为主门控、本宏仅作防卡死兜底） */
#define MISSION_SPEED_CM_PER_S             28.0f
#define MISSION_CM_TO_MS(cm)               ((uint32_t)((((float)(cm)) * 1000.0f) / (MISSION_SPEED_CM_PER_S)))

/* ======================== 2. IMU 与航向控制参数 ======================== */
#define MISSION_IMU_PERIOD_MS              10U     /* MPU6050 航向角积分更新周期（ms，100 Hz） */
#define MISSION_YAW_HOLD_STOP_CMS          0.5f    /* STOP 模式下双侧轮速绝对值均不超过此值才暂停航向积分 */
#define MISSION_TRACK_PERIOD_MS            1U      /* 五路灰度采样周期（ms，1 kHz） */

/* 航向角方向符号：+1.0f 表示逆时针（左转）为正；若 MPU6050 倒装则改为 -1.0f */
#define MISSION_YAW_SIGN                   (1.0f)

/* 定航向直行 P 控制参数 */
#define MISSION_YAW_HOLD_KP                8.0f    /* 航向保持比例增益（PWM / deg） */
#define MISSION_YAW_HOLD_MAX_DIFF          220     /* 定航向直行左右轮最大差速幅值（PWM） */

/* 循迹陀螺仪角速度阻尼与 2 号线回正提前交接参数 */
#define MISSION_TRACK_GYRO_KD              0.55f   /* 循迹时叠加陀螺仪 Z 轴角速度阻尼，抑制左右摇摆 */
#define MISSION_ALIGN0_EARLY_YAW_DEG       8.0f    /* 回正 0° 时航向进入 ±8° 内才启用见线提前交接 */
#define MISSION_ALIGN0_CENTER_HITS         3U      /* 中路 S2 连续压黑 3 ms 确认正对 2 号线 */
#define MISSION_SOFT_TAKEOVER_MS           160U    /* 转向切回直道后前 160 ms 软接管限速 */

/* 原地转向：航向 PD 给出等速反向的轮速目标，编码器 PI 控制两侧电机 */
#define MISSION_TURN_KP                    0.30f   /* 单轮目标速度增益（(cm/s)/deg） */
#define MISSION_TURN_MIN_CMS               6.0f
#define MISSION_TURN_MAX_CMS               13.0f
#define MISSION_TURN_SLOW_MAX_CMS          10.0f
#define MISSION_TURN_KD                    0.14f   /* 角速度前瞻刹车系数（s，连续前瞻提前收油滑停） */
#define MISSION_TURN_STOP_GZ_DPS           15.0f   /* 判定已基本停稳的角速度阈值（°/s） */
#define MISSION_TURN_TOL_DEG               5.0f    /* 转向进入停稳判定的角度容差（deg） */
#define MISSION_TURN_SETTLE_MS             60U     /* 容差内停稳保持时间（ms，稳定后确认到位） */
#define MISSION_TURN_TIMEOUT_MS            2200U   /* 单次转向最大超时保护（ms） */

/* 上电静止陀螺仪零偏校准与发车延迟 */
#define MISSION_CALIB_SAMPLES              200U    /* Z 轴零偏校准采样点数 */
#define MISSION_CALIB_INTERVAL_MS          5U      /* Z 轴零偏校准采样间隔（ms） */
#define MISSION_START_DELAY_MS             500U    /* 校准完成后发车前静止等待时间（ms） */
#define MISSION_CALIB_LED_PERIOD_MS        80U     /* 校准/等待发车期间 PA12 快闪半周期（ms） */

/* ======================== 3. 视觉识别参数 ======================== */
#define MISSION_NO_VISION_MODE             1U      /* 1U = 无视觉测试模式（跳过 USART3，短停后直接使用预设数字） */
#define MISSION_NO_VISION_PAUSE_MS         1000U   /* 无视觉模式下在 1/2/3 号短横线处停车模拟识别时长（ms） */
#define MISSION_STOP_AFTER_TASK1           0U      /* 1U = 专测任务一（进入 2/3 号水平段循迹 35 cm 后停车闪灯）；0U = 连续执行任务二～五 */
#define MISSION_STOP_AFTER_TASK2           0U      /* 1U = 专测任务二（转回主路 0° 并沿主路循迹 25 cm 后停车闪灯）；0U = 连续执行任务三～五 */
#define MISSION_START_AT_TASK2             0U      /* 0U = 从任务一连续跑；1U = 直接放 2 号短横线前单测任务二 */
#define MISSION_START_AT_T2_CROSS          0U      /* 1U = 直接放五边形十字路口前主线上起步，识别十字后左转跑五边形测试 */
#define MISSION_START_AT_TASK3             0U      /* 1U = 直接放 M3 短横线后单测任务三（跳过 M3 识别，使用 MISSION_FALLBACK_D3） */
#define MISSION_STOP_AFTER_TASK3           0U      /* 1U = 专测任务三（出环回到中轴 180° 前行一段后停车闪灯）；0U = 连续返程回起点 */
#define MISSION_RECOG_TIMEOUT_MS           2500U   /* 单次停车识别超时时间（ms） */
#define MISSION_RECOG_RETRY_MS             300U    /* 识别请求帧重发周期（ms） */

#ifndef CHAOX_ROUTE_MIRROR
#define CHAOX_ROUTE_MIRROR                 0U      /* 0U = 固定 2/4/6；1U = 固定 3/5/7；2U = 逐轮交替 246<->357 */
#endif

/* 调试/超时兜底默认数字（视觉离线或超时时启用，防止赛中永久停滞） */
#if (CHAOX_ROUTE_MIRROR == 1U)
#define MISSION_FALLBACK_D1                3U      /* 阶段 1 镜像默认数字（合法集合 {2, 3}） */
#define MISSION_FALLBACK_D2                5U      /* 阶段 2 镜像默认数字（合法集合 {4, 5}） */
#define MISSION_FALLBACK_D3                7U      /* 阶段 3 镜像默认数字（合法集合 {6, 7, 8, 9}） */
#else
#define MISSION_FALLBACK_D1                2U      /* 阶段 1 默认数字（合法集合 {2, 3}） */
#define MISSION_FALLBACK_D2                4U      /* 阶段 2 默认数字（合法集合 {4, 5}） */
#define MISSION_FALLBACK_D3                6U      /* 阶段 3 默认数字（合法集合 {6, 7, 8, 9}） */
#endif

/* ======================== 4. 场地几何尺寸宏（单位 cm） ======================== */
/* 任务 1：起点 -> 1 号短横线 -> 断线端 -> 45° 空白区 -> 2/3 水平段 + R30 圆弧汇回主路 */
#define MISSION_DIST_START_TO_MARK1_CM     45.0f   /* 1 号起点到 1 号短横线距离 */
#define MISSION_DIST_START_TO_MARK1_MIN_CM 5.0f    /* 1 号短横线检测最小门控距离（约 180 ms，仅防起步瞬间抖动） */
#define MISSION_MARK1_WINDOW_CM            15.0f   /* 仅在首横线名义位置 ±15 cm 内启用细线补判 */
#define MISSION_MARK1_WINDOW_MS            8U      /* 最近 8 ms 内至少 3 路各压黑两帧，且覆盖中线两侧 */
#if MISSION_MARK1_WINDOW_MS < 2U || MISSION_MARK1_WINDOW_MS > 8U
#error "MISSION_MARK1_WINDOW_MS must be 2..8"
#endif
#define MISSION_DIST_MARK1_TO_GAP_CM       15.0f   /* 1 号短横线到断线端距离 */
#define MISSION_T1_GAP_BRAKE_MS            60U     /* 断线端对齐后先刹停，再原地转 45° */
#define MISSION_T1_GAP_TURN_DEG            45.0f   /* 任务一断线端穿越空白区转向角（deg，闭环里程 + IMU 标准 45°） */
#define MISSION_DIST_GAP_CM                45.0f   /* 第一处 45° 空白区名义长度 */
#define MISSION_DIST_GAP_MIN_CM            8.0f    /* 空白区盲走最小门控（8 cm 足够离开断线端，绝不屏蔽 2/3 号线） */
#define MISSION_DIST_GAP_MAX_CM            48.0f   /* 空白区盲走最大保护距离（45 cm 标准空白段 + 3 cm 裕量） */
#define MISSION_DIST_BRANCH_HORIZ_CM       40.0f   /* 2/3 号接线水平段长度 */
/* 任务一专用。先降速抑制接线惯性，前移量单独标定，不影响返程。 */
#define MISSION_T1_REJOIN_CM               3.8f
#define MISSION_T1_SCAN_DEG                20.0f   /* 回正 0° 未见线时的小幅双侧搜线范围（deg） */
#define MISSION_T1_CAPTURE_DEG             8.0f    /* 回正阶段即捕即切允许的最大偏航角（deg） */
#define MISSION_T1_SCAN_CAPTURE_DEG        14.0f   /* 扫线阶段允许捕获的最大偏航角（deg），避免歪着大角度冲出 */
#define MISSION_T1_CAPTURE_MS              4U      /* 中间三路 S1/S2/S3 任意见黑连续确认时长（ms） */
#define MISSION_T1_SEARCH_MS               3000U   /* 搜线超时上限（ms），超时后降级切入水平/圆弧循迹 */
#define MISSION_T1_RETRY_WHITE_MS          120U
#define MISSION_T1_ARC_PREP_CM             23.0f
#define MISSION_T1_ARC_FEED_CM             (MISSION_DIST_BRANCH_HORIZ_CM - MISSION_PIVOT_ALIGN_CM)
#define MISSION_T1_ARC_TIMEOUT_MS          13000U
#define MISSION_T1_MERGE_MIN_CM            28.0f   /* 放宽最小并线距离，兼容 45° 斜穿落点偏后 */
#define MISSION_T1_MERGE_FORCE_CM          38.0f   /* 转角到位后的强制并线最小距离（cm） */

/* 任务一地图主导模式：水平段按里程入弧，R30 灰度循迹，按转角或 T 字口出弧。 */
#define MISSION_MAP_GUIDED_T1              1U      /* 1U = 启用地图主导任务一 */
#if (MISSION_MAP_GUIDED_T1 != 0U)
#define MISSION_T1_ALIGN0_TIMEOUT_MS       1400U   /* T1_ALIGN_0（45° 回正）独立超时防过转兜底（ms，放宽避免 10°~22° 半路硬截断） */
#define MISSION_T1_ALIGN0_REV_GLITCH_DEG   10.0f   /* T1_ALIGN_0 回正中 |yaw| 较历史最优值反向增大超此阈值判定为 IMU 假角速度毛刺（deg） */
#define MISSION_T1_ALIGN0_FALLBACK_MS      680U    /* T1_ALIGN_0 检测到反向毛刺后按正常 45° 转向耗时提前停转并归零航向（ms） */
#define MISSION_T1_ARC_SPEED_CMS           11.0f   /* R30 基速，单轮修正上限等于基速 */
#define MISSION_T1_ARC_FF_DIFF_CMS         2.6f    /* R30 正常巡航速度（11 cm/s）下单轮曲率前馈差速（cm/s，兼顾 246 不内切与 357 不外漂） */
#define MISSION_T1_ARC_TRACK_KP            2.3f    /* 每单位灰度偏差的单轮修正量（cm/s），拉回 S2 对黑 */
#define MISSION_T1_ARC_RECOVER_OUTER_CMS   14.0f   /* 丢线时外轮速度，内轮刹停 */
#define MISSION_T1_ARC_SLOW_YAW_DEG        70.0f   /* 地图版 R30 末段循迹和找线同步降速 */
#define MISSION_T1_ARC_SLOW_CMS            9.0f
#define MISSION_T1_ARC_SLOW_FF_DIFF_CMS    2.2f    /* R30 末段降速（9 cm/s）下单轮曲率前馈差速（cm/s） */
#define MISSION_T1_ARC_SLOW_OUTER_CMS      12.0f   /* 末段丢线找线时的外轮速度（cm/s） */
#define MISSION_T1_ARC_EXIT_YAW_DEG        84.0f   /* 沿 U 型弧贴近垂直主线，满 84° 或见 T 口黑带切入 5 步闭环回中轴 */
#define MISSION_T1_ARC_T_MIN_YAW_DEG       60.0f   /* 开始检测主路 T 字口的最小转角（兼容 68°~71.5° 撞主线 T 口与双线分叉提前出弧） */
#define MISSION_T1_ARC_T_BLACK_MIN         3U      /* T 字口单帧最少压黑路数 */
#define MISSION_T1_ARC_T_HITS              2U      /* T 字口连续有效灰度帧数 */
#define MISSION_MAP_T1_HORIZ_MIN_CM        4.0f    /* 水平段最小直行距离（cm），达到后允许按灰度内偏提前入弧 */
#define MISSION_MAP_T1_HORIZ_CM            8.0f    /* 水平段强制入弧里程上限兜底（cm） */
#else
#define MISSION_T1_ARC_DIFF_CMS            4.8f    /* 循迹版 R30 单轮差速前馈（cm/s） */
#endif
#define MISSION_MAP_LIGHT_TRACK_MAX_CMS    1.5f    /* 有线时的极轻柔灰度微调上限（cm/s，全白完全忽略） */

/* 仅用于任务二并线至十字对齐的主直道。 */
#define MISSION_T2_MAIN_TRACK_KP           1.6f
#define MISSION_T2_MAIN_TRACK_MAX_CMS      7.5f
#define MISSION_T2_MAIN_YAW_BAND_DEG       3.0f    /* 窄线可见时，带内由灰度回中和角速度阻尼控制 */
#define MISSION_T2_MAIN_ENTRY_YAW_DEG      0.0f    /* 取消并线后默认左偏，避免落偏左时越走越左 */
#define MISSION_T2_MAIN_ENTRY_CM           12.0f   /* 首次见窄线或到达此里程后取消偏角 */

#define MISSION_ARC_LOCK_MS                300U    /* 入弧前 300 ms 屏蔽与预期弯道方向相反的外侧单灯 */
#define MISSION_ARC_SLOW_YAW_DEG           40.0f   /* R30 圆弧转角达到 ±40° 后提前降速 */
#define MISSION_ARC_MERGE_YAW_DEG          60.0f   /* R30 圆弧转角达到 ±60° 后开启主路多路压黑检测，防 2 号水平段误触发 */
#define MISSION_ARC_FORCE_YAW_DEG          70.0f   /* R30 圆弧转角达到 ±70° 强制进入直角弯汇入主路 */
#define MISSION_T1_MERGE_SETTLE_MS         320U    /* Phase 0：见 T 口/出弧后刹停停稳时长（ms） */
#define MISSION_T1_MERGE_PIVOT_SPEED_CMS   10.0f   /* Phase 1：锁相对朝向纯 IMU 前移对齐轮轴的低速直行速度（cm/s） */
#define MISSION_T1_MERGE_PIVOT_ADVANCE_CM  4.2f    /* Phase 1：沿停稳朝向前移对齐后轮轴心的编码器读数里程（cm，对应实际约 9 cm） */
#define MISSION_T1_MERGE_SHORT_BRAKE_MS    60U     /* Phase 2：轴心对齐后短刹停稳时长（ms） */
#define MISSION_T1_MERGE_FALLBACK_EXTRA_DEG 18.0f  /* Phase 3：原地回正宽兜底角增量（deg，防未压线时提前截停） */
#define MISSION_T1_MERGE_SAFE_AVOID_DEG    38.0f   /* Phase 3：安全避让窗最小已转角（deg，转满后才允许 S2 见黑即停） */
#define MISSION_T1_MERGE_ALIGN_TIMEOUT_MS  1800U   /* Phase 3：原地回正单相最大转动超时兜底（ms） */
#define MISSION_T2_SOFT_TAKEOVER_MS        160U    /* 转完切入 T2_TO_MARK2 后慢速软接管灰度循迹时长（ms） */
#define MISSION_T2_SOFT_TAKEOVER_SPEED_CMS 10.0f   /* 转完切入 T2_TO_MARK2 软接管期慢速（cm/s） */
#define MISSION_ARC_MERGE_ALIGN_MS         0U      /* 圆弧 T 口检测到后不再继续前移，立刻原地转回 0° 汇入主线 */
#define MISSION_ARC_MERGE_TARGET_DEG       12.0f   /* 交界处汇入主线的加角目标（d1=2 左转至 +12°，d1=3 右转至 -12°） */
#define MISSION_DIST_REJOIN_TO_MARK2_MIN_CM 3.5f   /* 斜切撞线汇入主路后到 2 号短横线最小门控距离（过滤斜压主线误判） */
#define MISSION_DIST_REJOIN_TO_MARK2_MAX_CM 60.0f  /* 汇入主路 0° 后找 2 号短横线最大保护距离 */

/* 任务 2：2 号短横线 -> 十字路口 -> 支线 -> 正五边形 -> 回主路 */
#define MISSION_DIST_MARK2_TO_CROSS_CM     52.9f   /* 2 号短横线到主路十字路口实测距离（track-map.svg） */
#define MISSION_T2_CROSS_PAUSE_MS          350U    /* 五边形十字路口检测到后先刹停停稳时长（ms） */
#define MISSION_T2_CROSS_ALIGN_CM          4.0f    /* 五边形十字路口停稳后再前移距离（cm），随后原地拐入支线 */
#define MISSION_PIVOT_ALIGN_MS             280U    /* 路口停车后轴心对齐前移时间（ms，与实测靠后圆心对齐一致） */
#define MISSION_DIST_BRANCH_CM             18.0f   /* 十字路口到五边形接入顶点的竖直支线实测长度（track-map.svg 基准） */
#define MISSION_MAP_T2_BRANCH_CM           5.0f    /* 十字路口转 90° 后进入支线前移里程（cm，沿用 59c7dba 实车验证值） */
#define MISSION_MAP_T2_BRANCH_BACK_CM      10.0f   /* 出五边形转回支线后返程的最大里程保护（cm，优先由主路十字在 ≥1.0 cm 后触发） */
#define MISSION_T2_BRANCH_BACK_MIN_CM      1.0f    /* 返程支线开启主路十字检测的最小里程门控（cm，实测主路十字在 2.3~3.4 cm） */
#define MISSION_T2_TURN_BRANCH_LINE_WIN_DEG 18.0f  /* 十字路口转进支线距目标角 ±18° 内（|yaw|>=72°）才允许中路 S2 见线提前停转，防 62° 过早斜冲 */
#define MISSION_T2_TURN_BRANCH_MIN_MS       150U   /* 十字路口转进支线见线提前停转的最小驻留时长（ms），防刚起步在主路上误触发 */
#define MISSION_T2_TURN_MAIN_LINE_WIN_DEG  38.0f   /* 支线回主路转弯距目标角 ±38° 内允许中路 S2 见线提前停转（deg，兼容五边形出口偏心提前见主线） */
#define MISSION_T2_TURN_MAIN_LINE_MIN_MS   150U    /* 支线回主路转弯见线提前停转的最小驻留时长（ms），防刚起步在支线上误触发 */

/* 五边形全圈连续循迹（沿用 59c7dba 实车验证参数，仅优化末边出圈与出支线）。 */
#define MISSION_PENT_ENTRY_YAW_DEG         36.0f   /* 接入顶点切入第一条边的航向角幅值（deg，沿用 59c7dba 实车验证值） */
#define MISSION_PENT_ENTRY_LINE_WIN_DEG    28.0f   /* 进五边形第一条边转弯距目标角 ±28° 内允许中路 S2 见线提前停转（deg） */
#define MISSION_PENT_ENTRY_LINE_MIN_MS     150U    /* 进五边形第一条边转弯见线提前停转的最小驻留时长（ms） */
#define MISSION_PENT_SPEED_CMS             12.0f   /* 循迹与丢线短前移基速（cm/s） */
#define MISSION_PENT_WHITE_CONFIRM_MS      45U     /* 滤波后持续全白的确认时长（ms） */
#define MISSION_PENT_CORNER_ALIGN_CM       5.5f    /* 前 4 个拐角全白确认后前移对齐中轴的距离（cm） */
#define MISSION_PENT_EXIT_ALIGN_CM         2.0f    /* 第 5 条边回接入顶点后前移对齐距离（cm，短于普通拐角避免冲到支线左侧） */
#define MISSION_PENT_RECOVER_CMS           9.0f    /* 按绕行方向原地找线的单轮速度幅值（cm/s） */
#define MISSION_PENT_RECOVER_MAX_DEG       150.0f  /* 单次丢线允许转过的最大角度（deg），降低误触发 T2_PENT_FAULT 停机 */
#define MISSION_PENT_RECOVER_TIMEOUT_MS    3000U   /* 连续无黑线的最长时间（ms，含确认、前移和自转） */
#define MISSION_PENT_EXIT_MIN_TURN_DEG     250.0f  /* 第 5 条边走完出圈所需的最小累计转角（deg，过滤前 4 条边） */
#define MISSION_PENT_EXIT_YAW_TOL_DEG      32.0f   /* 第 5 条边走完时与末边对应角（∓36°）的允许航向偏差（deg） */
#define MISSION_PENT_EXIT_CORNER_COUNT     4U      /* 走完 4 个拐角（进入第 5 条边）即允许按拐角+里程出圈 */
#define MISSION_PENT_EXIT_CORNER_MIN_CM    80.0f   /* 拐角计数出圈判据的最小累计里程（cm） */
#define MISSION_PENT_EXIT_CORNER_MIN_TURN_DEG 220.0f /* 拐角计数出圈判据的最小净累计转角下限（deg） */
#define MISSION_PENT_EXIT_EDGE_MIN_CM      8.0f    /* 第 5 条边最短循迹里程门控（cm，最近一次拐角见线后至少走满此里程才允许出圈） */
#define MISSION_PENT_CORNER_MIN_TURN_DEG   30.0f   /* 单次 RECOVER 旋转满此角度后重新见线才计为完成 1 个拐角（deg） */
#define MISSION_PENT_EXIT_REL_TURN_DEG     54.0f   /* 五边形末边回接入顶点后转向返程支线的相对转角（deg） */
#define MISSION_T2_TURN_BACK_LINE_WIN_DEG  25.0f   /* 末边回支线转弯距目标角 ±25° 内允许中路 S2 见线提前停转（deg） */
#define MISSION_T2_TURN_BACK_LINE_MIN_MS   150U    /* 末边回支线转弯见线提前停转的最小驻留时长（ms） */
#define MISSION_PENT_LOOP_DONE_DEG         345.0f  /* 兜底判圈：沿绕行方向的净累计转角达到此值强制退出（deg） */
#define MISSION_PENT_LOOP_MIN_CM           78.0f   /* 判圈最小行驶里程（cm，4 边实测 ~67~70 cm、5 边实测 ~86 cm，防止陀螺仪偏航时从纯 IMU 出圈分支或兜底分支在第 4 边提前出圈） */
#define MISSION_PENT_LOOP_MAX_CM           280.0f  /* 整圈行驶里程上限（cm），超限停机 */
#define MISSION_PENT_LOOP_TIMEOUT_MS       40000U  /* 整圈时限（ms），超时停机 */
#define MISSION_PENT_IMU_STALE_MS          600U    /* 五边形阶段 IMU 离线判故障门槛（ms），避免 I2C4 杜邦线短时抖动几十毫秒就误锁死 T2_PENT_FAULT */

/* 任务 3 & 4：十字路口 -> 3 号短横线 -> 圆环入口 -> R44.1 圆环弧 -> 过 O 斜线 -> 返程出环（新赛道实测尺寸） */
#define MISSION_DIST_CROSS_TO_MARK3_CM     99.9f   /* 主路十字路口到 3 号短横线距离（新赛道实测） */
#define MISSION_DIST_CROSS_TO_MARK3_MIN_CM 15.0f   /* 十字路口回中轴后检测 M3 的最小编码器门控距离（实测 M3 在 ~38.4 cm） */
#define MISSION_DIST_MARK3_TO_RING_CM      21.0f   /* 3 号短横线到圆环入口距离（新赛道实测） */
#define MISSION_DIST_MARK3_TO_RING_MIN_CM  3.0f    /* M3 识别后检测圆环入口的最小编码器门控距离（实测剩余 ~8.0 cm） */
#define MISSION_T3_ENTRY_PAUSE_MS          350U    /* 圆环入口检测到后先刹停停稳时长（ms，同任务二十字路口） */
#define MISSION_T3_ENTRY_ALIGN_CM          4.0f    /* 圆环入口停稳后再微前移对齐轴心距离（cm） */
#define MISSION_T3_ENTRY_TURN_DEG          85.0f   /* 入环兜底目标角（deg，d3=6/8 为 +85°，d3=7/9 为 -85°） */
#define MISSION_T3_RETURN_TURN_DEG         129.0f  /* 对侧出口从圆内转入返程圆弧的兜底转角（deg，112°+17°） */
#define MISSION_T3_ENTRY_CATCH_MIN_YAW_DEG 35.0f   /* 入环转角达到 ±35° 后开启中路 S2 见黑即停 */
#define MISSION_T3_ENTRY_CATCH_HITS        1U      /* 转角窗内中路 S2 一见黑即停（1 帧确认） */
#define MISSION_T3_ARC_NODE_MIN_CM         6.0f    /* 45° 弧段开启 6/7 号点交叉口检测的最小门控距离（cm） */
#define MISSION_T3_NODE_ALIGN_CM           7.5f    /* 圆弧检测到 6/7/8/9 交叉口后沿弧微前移对齐轮轴距离（cm） */
#define MISSION_T5_EXIT_ALIGN_CM           6.0f    /* 返程圆弧检测到圆环入口中轴分支后沿弧微前移对齐轮轴距离（cm） */
#define MISSION_T5_EXIT_TURN_EXTRA_DEG     38.0f   /* 出圆转回中轴 180° 的额外兜底扫线行程（deg），避免航向漂移时提前截停在 S2 见黑前 */
#define MISSION_T4_DIAG_CATCH_MIN_TURN_DEG 40.0f   /* T4_TURN_DIAG 相对起始角转过 40° 避开圆弧后即开启中间三灯见黑即停（防 IMU 偶发少积分被拦） */
#define MISSION_RING_RADIUS_CM             44.1f   /* 圆环半径（新赛道实测 D=88.2 cm） */
#define MISSION_DIST_RING_ARC_45_CM        34.6f   /* 圆环 45° 弧长（R=44.1 cm） */
#define MISSION_DIST_RING_ARC_135_CM       103.9f  /* 圆环 135° 弧长（R=44.1 cm） */
#define MISSION_RING_SLOW_REMAIN_DEG       20.0f   /* 圆环距目标转角 ≤20° 时提前降速 */
#define MISSION_ARC_YAW_TOL_DEG            2.0f    /* 圆环累计转角提前切换容差（deg） */
#define MISSION_DIST_RING_DIAG_CM          88.2f   /* 过中心区 O 的斜线直径长度（新赛道实测） */
#define MISSION_T3_TRACK_KP                2.2f    /* 任务三有窄线时的灰度纠偏增益（cm/s per error） */
#define MISSION_T3_TRACK_MAX_CMS           9.5f    /* 任务三有窄线时的灰度纠偏上限（cm/s） */
#define MISSION_T3_ARC_YAW_BAND_DEG        10.0f   /* 圆弧段见窄线时的 IMU 航向死区（deg），避免 IMU 与灰度抢控制权 */
#define MISSION_T3_ARC_FF_CMS              2.6f    /* 圆环弧段曲率差速前馈（cm/s），抵消圆弧自身曲率避免航向滞后甩出圆外 */
#define MISSION_T3_ARC_SPEED_CMS           10.5f   /* 圆弧慢速巡航，确保 S2 稳咬黑线 */
#define MISSION_T3_ARC_TRACK_KP            1.8f    /* 高权重灰度纠偏，S3/S4 压黑时立刻把 S2 拉回黑线 */
#define MISSION_T3_ARC_RECOVER_OUTER_CMS   13.5f   /* 圆弧全白丢线时外轮速度（cm/s），内轮刹停 0 强拉回线 */
#define MISSION_T3_LOST_SEARCH_CMS         4.0f    /* 任务三全白时按循迹历史方向找线的差速偏置（cm/s） */
#define MISSION_T3_LOST_MAX_YAW_DEG        18.0f   /* 任务三全白历史找线允许偏离理论航向的最大角度（deg） */
#define MISSION_T3_EXIT_MAIN_CM            25.0f   /* 任务三单测模式回到中轴 180° 后直行出来一段再停稳的距离（cm） */

/* 任务 5：中轴一条龙返程（新赛道实测：圆环入口->U_Join 216.8 cm -> 空白段 89.5 cm -> Gap->M1 15.5 cm -> M1->Start 41.4 cm） */
#if (CHAOX_ROUTE_MIRROR != 0U)
#define MISSION_RETURN_SIDE                3U      /* 返程固定走的分路侧：镜像模式走下方 3 号 */
#else
#define MISSION_RETURN_SIDE                2U      /* 返程固定走的分路侧：2 = 上方 2 号（默认），3 = 下方 3 号 */
#endif
#define MISSION_DIST_RETURN_MAIN_CM        90.0f   /* 圆环入口返程到第二处十字路口主路长度 */
#define MISSION_DIST_PASS_CROSS_CM         16.0f   /* 返程锁航向直穿第二处十字路口距离 */
#define MISSION_DIST_RETURN_TO_GAP_MIN_CM  95.0f   /* 过十字路口后到 2/3 断线端的最小门控距离 */
#define MISSION_DIST_RETURN_TO_GAP_MAX_CM  165.0f  /* 过十字路口后到 2/3 断线端的最大保护距离 */
#define MISSION_DIST_START_SEG_CM          60.0f   /* 返程断线端到 1 号起点的起点段长度 */
#define MISSION_T5_RET_TRACK_KP            2.2f    /* 返程直道窄线纯灰度循迹增益（cm/s per error） */
#define MISSION_T5_RET_TRACK_MAX_CMS       9.5f    /* 返程直道灰度差速上限（cm/s） */
#define MISSION_T5_RET_REF_ALPHA           0.05f   /* 居中走稳时返程中轴基准航向低通更新系数（10 ms/步） */
#define MISSION_T5_RET_REF_MAX_GZ_DPS      12.0f   /* 允许更新返程中轴基准航向的最大角速度（deg/s） */
#define MISSION_T5_RET_GAP_WHITE_MS        1200U   /* 中轴实线连续全白 >=1200 ms 确认进入大空白段（过滤短白，无距离硬编码） */
#define MISSION_T5_RET_END_WHITE_MS        300U    /* 过 M1 重见窄线后连续全白 300 ms 确认到达 1 号起点尽头停稳 */

/* 通用特征检测滤波与转弯圆心对齐参数 */
#define MISSION_CROSS_BLACK_MIN_CNT        3U      /* 短横线/十字路口瞬时判定阈值（5 路中至少 3 路压黑持续 2 ms） */
#define MISSION_CROSS_REARM_MS             60U     /* 横线/路口重武装：需先连续 60 ms 稳定窄线（1..2 路压黑） */
#define MISSION_GAP_WHITE_CONFIRM_MS       35U     /* 断线端确认所需连续全白时长（ms，防起步微摆提前转弯） */
#define MISSION_GAP_PIVOT_ALIGN_MS         280U    /* 检测到断线端后沿 0° 继续前移时长（ms，对齐断线端旋转轴心） */
#define MISSION_GAP_REJOIN_ADVANCE_MS      100U    /* 45° 穿越见线后沿 ±45° 继续前移时长（ms，微前移即停住回正 0°，避免冲过水平线） */
#define MISSION_GAP_LINE_HIT_FRAMES        3U      /* 空白区见线退出所需连续压黑帧数（14 cm/s 闭环下连续 3 ms 压黑精准捕获） */
#define MISSION_MARK2_YAW_GATE_DEG         40.0f   /* 判定 2 号短横线时允许偏离 0° 航向的最大角度 */

/* ======================== 5. 提示与扩展钩子 ======================== */
#define MISSION_LED_PORT                   GPIOA
#define MISSION_LED_PIN                    GPIO_PIN_12
#define MISSION_LED_FINISH_PERIOD_MS       200U    /* 任务完成后 PA12 LED 闪烁半周期（ms） */

/* 预留蜂鸣器提示钩子（PC4 BUZ2，当前默认关闭，后续 CubeMX 开启 PC4 后置 1 即可） */
#define MISSION_BUZZER_ENABLE              0U
#define MISSION_BUZZER_PORT                GPIOC
#define MISSION_BUZZER_PIN                 GPIO_PIN_4

/* MPU6050 冒烟测试 USART3 串口实时打印配置 */
#define MISSION_IMU_SMOKE_PRINT_UART       1U      /* 1U = 开启通过 USART3 打印冒烟测试角度与状态 */
#define MISSION_IMU_SMOKE_PRINT_PERIOD_MS  100U    /* 正常态 100 ms / 10 Hz 打印一次 */

/* 正常任务运行实时串口日志配置（仅 MISSION_NO_VISION_MODE != 0U 时经 USART3 非阻塞输出） */
#define MISSION_LOG_ENABLE                 1U      /* 1U = 开启任务运行实时串口日志 */
#define MISSION_LOG_PERIOD_MS              50U     /* 周期日志间隔（ms，默认 50 ms = 20 Hz） */

#if (MISSION_RETURN_SIDE != 2U) && (MISSION_RETURN_SIDE != 3U)
#error "MISSION_RETURN_SIDE must be 2U or 3U"
#endif

#ifdef __cplusplus
}
#endif

#endif /* __MISSION_CONFIG_H */
