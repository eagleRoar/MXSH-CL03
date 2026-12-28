//====================================================================//
// 项目：MXSH-CL03（伸缩露营灯增加灯板）
// 主控：XC8P8508（SOP14，OTP 2K×14bit ROM，IRC 8MHz/4 Clocks，Fcpu=2MHz）
// 版本：0.0.6
//   0.0.1：初版，按需求表 R-01~R-21 实现：
//          霍尔总开关/默认常亮4200K、短按四档循环、长按无极调光(反向)、
//          定时档2700K+30min+ZS、RGB自动变色/双击锁色、红光慢闪500ms、
//          OFF档、长按3S进出休眠、2.9V低电保护红灯闪3s关机、边充边用
//   0.0.2：上电先检测 2.9V（R-20）：未插充电器且 VDD<2.9V(LVD) 时
//          不先点亮 4200K，直接进入低电保护/低功耗（红灯闪 3s 后关机
//          SLEEP，仅充电器可唤醒）；否则仍按霍尔状态进入默认常亮档
//   0.0.3：按客户 2026-12-26 确认修改：
//          1) 无极调光最低亮度 30%（30~100%）；每次长按方向与上次相反，
//             100% 长按降到 30% 后，下次长按从 30% 往上调到 100%，循环
//          2) 彩灯自动变色顺序按哈瑞宝：红->绿->橙->黄->蓝->粉（无 Off），
//             每色约 1s 自动切换
//          3) 用户休眠插 USB(P53)：4200K 闪 3 次 -> 进入 OFF 档待机（不直接
//             常亮）；OFF 档下短按或霍尔低电平(打开)才默认 4200K；
//             插 USB 不影响其他功能，可边充边用
//   0.0.4：上电启动可靠性加固（对齐 06 哈瑞宝 while 死等的教训）：
//          上电阶段所有等待只用 TCC 计数值轮询（不依赖 TCIF/EI/IMR）：
//          把原 main() 里依赖 1ms 中断的等待移入初始化 bsp_init()，
//          改为 10×1ms 的 TCC 轮询等 LVD 稳定，进 main 前不依赖中断；
//          功能/时序/参数不变
//   0.0.5：按“简洁、模块化、低耦合高内聚、工程师看得懂”重构（行为不变）：
//          1) 按键独立为 key 模块：只做去抖 + 手势识别，每 1ms 调用
//             key_scan_1ms() 返回事件（短按/双击/长按/长按保持/松开），
//             不含任何档位/灯效/定时逻辑，业务层按事件分发
//          2) 分四层：系统硬件(bsp_) -> 按键(key_) -> 灯效输出(lamp_)
//             -> 业务模式(mode_)；模式进入/切换/任务/按键响应各司其职
//          3) 修正命名：mode_enter_4200k() 明确表示“进入并点亮默认
//             4200K 常亮档”；休眠中按住按键时插 USB 也按 USB 激活处理
//          功能/时序/参数与 0.0.4 一致
//   0.0.6：按客户反馈优化 2 点：
//          1) 无极调光最低亮度 30% -> 10%（范围 10~100%），反向循环不变
//          2) 彩灯自动变色改为平滑渐变（原来每色跳变）：三路 PWM 通道值
//             每 20ms 走一步、每段 50 步(约 1s)线性渐变到下一色，顺序仍为
//             红->绿->橙->黄->蓝->粉->红；双击锁色停在当前颜色（渐变
//             中间色也停住）；自动渐变/锁色时均可长按无极调光
//          3) 命名整理（行为不变）：数字/缩写含义写清楚，如 blink_red3 ->
//             blink_red_3_time、blink_white3 -> blink_white_3_time、
//             MODE_W4200 -> MODE_4200K、KEY_DB_MS -> KEY_DEBOUNCE_MS、
//             g_rgb_seg -> g_rgb_target、g_key_hold3_sent -> g_key_long_3s_sent
//
// 需求依据：01-requirment/需求表 - 20261224.xlsx
// 原理图  ：02-schematic/JX-XR-MXSH–CL03V1.pdf
// 规格书  ：04-data/XC8P8508-V1.3.pdf
//====================================================================//
// 一、引脚定义（按原理图逐脚核对）
//   1 脚 P52 <- SW1 轻触按键（另一端 GND，内部上拉，按下=低）
//   2 脚 P53 <- VBUS 检测（R7 51K 到 VBUS / R8 100K 到 GND，插充电器=高）
//   3 脚 P54 <- U3 霍尔开关 40113 输出（低=打开/亮灯，高=磁铁/全灭）
//   4 脚 P57 -> 悬空（配置为输出低，避免浮空）
//   5 脚 GND
//   6 脚 P60 -> PWM2 / RGB 绿阴极（经 R13 3.3R，低电平亮）
//   7 脚 P61 -> PWM1 / RGB 红阴极（经 R11 10R，低电平亮）
//   8 脚 P66 -> PWM3 / RGB 蓝阴极（经 R12 5.1R，低电平亮）
//   9 脚 P67 -> ZS 定时指示灯阳极（经 R10 1K 到 GND，高电平亮）
//  10 脚 VDD = VBAT（无外部晶振，P55/P56 配置输出低）
//  11 脚 P55（OSCO，悬空，IRC 模式作 GP 输出低）
//  12 脚 P56（OSCI，悬空，IRC 模式作 GP 输出低）
//  13 脚 P50 -> IPWM2 映射 P50 -> R16 1K -> Q1(SI2302) 栅极 -> W1~W6 4200K
//  14 脚 P51 -> IPWM1 映射 P51 -> R20 1K -> Q2(SI2302) 栅极 -> Y1~Y6 2700K
//
// 亮度映射（硬件 PWM，PRD=1000，Fcpu=2MHz 1:1 -> 2kHz）：
//   RGB 低电平亮：PWM 高占空比 = PDC/PRD，亮灯比例 = 1-PDC/PRD；
//   白光栅极高电平亮（IPWM 互补）：高电平比例 = 1-PDC/PRD；
//   统一：亮度 B% -> PDC = (100-B)*10；B=100 写 1(约99.9%，写0实测恒高不亮)；
//         B=0 写 1001(>PRD 恒高，RGB 灭/IPWM 恒低关栅极)。
//   P61/P60 分别与 PWM1/PWM2 共用通道：白光档把对应 RGB 脚设输入高阻，
//   避免 IPWM 互补输出时把 RGB 红/绿灯带亮。
//====================================================================//
// 二、行为
//   上电(P54 低)：bsp_init() 内用 TCC 轮询等 LVD 稳定约 10ms（不依赖中断/
//        TCIF）；未插充电器且 VDD<2.9V -> 不亮灯，直接进低电保护(红灯闪3s
//        后关机SLEEP，仅充电器可唤醒)，低电优先于霍尔处理；否则默认常亮档
//        4200K 100%，ZS 灭
//   霍尔打开(P54 高->低)：默认常亮档 4200K 100%，ZS 灭
//   霍尔高：关闭所有灯并休眠等待霍尔变低（按键无效）
//   短按循环：常亮4200K -> 定时档2700K(30min,ZS亮) -> 彩灯RGB自动渐变
//             -> 红光慢闪(500ms亮/500ms灭) -> OFF档 -> 常亮4200K
//   长按(常亮/定时/彩灯)：按住500ms进入无极调光，每50ms步进1%，
//        亮度范围 10%~100%（最低10%）；每次长按方向与上次相反：
//        100% 长按降至 10%，下次长按从 10% 升至 100%，如此循环
//   彩灯档快速短按两次：锁定当前颜色（渐变中间色也停住）；再快速短按两次
//        恢复自动渐变
//   彩灯自动渐变顺序（按哈瑞宝）：红->绿->橙->黄->蓝->粉->红（无Off），
//        每 20ms 更新一步、约 1s 平滑渐变到下一色；渐变/锁色时均可调光
//   OFF档长按3s：红灯闪3次(200ms亮/200ms灭) -> 用户休眠(SLEEP)
//   用户休眠：长按3s -> 4200K闪3次(200ms亮/灭) -> 退出并进默认常亮档；
//        插入充电器(P53高) -> 4200K闪3次 -> 进入OFF档待机（全灭），
//        之后短按或霍尔低电平(打开)才默认 4200K；插USB可边充边用；短按不退出
//   低电保护：未插充电器且 VBAT<2.9V 持续200ms -> 红灯闪3s(250ms亮/灭×6)
//        -> 关机休眠，仅充电器(P53)可唤醒激活；充电中不触发；红灯闪灯期间
//        插充电器立即取消并恢复默认常亮档
//   OFF档/霍尔灭灯/休眠/低电关机均进 SLEEP 省电，不运行时基停走
//====================================================================//
// 三、代码结构（便于阅读和维护，原则见工作流 coding-style.md）
//   bsp_  : 硬件/系统层。上电初始化、1ms 节拍等待、PWM 写、SLEEP 唤醒。
//   key_  : 按键模块。只认引脚电平 -> 去抖 -> 手势事件，不碰任何业务：
//            每 1ms 调用 key_scan_1ms()，返回 KEY_EVT_*：
//            SHORT 短按/DOUBLE 双击/LONG 长按/HOLD 长按保持/RELEASE 松开
//            上下文 KEY_CTX_ACTIVE(500ms长按,双击窗口) / OFF(3s) / SLEEP(3s)
//   lamp_ : 灯效输出层。全灭、亮度换算、4200K/2700K/RGB/红光输出、闪灯提示。
//   mode_ : 业务模式层。各档进入/切换、调光、RGB/红光/定时任务、低电、
//            OFF 待机、用户休眠、霍尔灭灯；只响应 key 事件和调用 lamp_/bsp_。
//====================================================================//
// 四、烧录选项（XJIDE，8508 OPTION 字，已按 XC8P8508.XML 逐项解码）
//   1FE8 3F77 08FF 2AFF 3FFF 3FFF 3FFC FFFF
//   封装14/16/18/20PIN、WDT禁止、加密禁止、Clocks=4、IRC 8M、倍频禁止、
//   LVR=2.4V、复位18ms、P57=GPIO无上拉、P5/P6 独立唤醒、
//   上下拉软件可控、查表2K、RTC禁止、多源同时唤醒、四级驱动增强、
//   IRC LDO、POWER HIGH、VDD 内部5V
//====================================================================//
// 五、时基
//   release/debug 同一时基（板上无晶振，均为内部 IRC）：
//   CONTW(0x02)：TCC 预分频 1:8，Fcpu=2MHz -> TCC 计数 4us；
//   TCC 初值 6 -> (256-6)*4us = 1ms；ISR 里 TCC += 6 自补偿中断延迟，
//   不写 TCC=6（写 TCC 会清预分频器）。
//====================================================================//
#if defined(MXSH_CL03_SHARED_IMPL)      // 仅当被 debug/release 变体工程 include 时编译

#include "XC8P8508.h"
#include "XJ_8508Define.h"

//==================== 调试开关（由两个变体工程定义）====================//
#ifndef DEBUG
  #define DEBUG    0
#endif

//==================== 版本标识 ====================//
#define VERSION    "0.0.6"

//==================== 引脚与电平宏 ====================//
#define PIN_KEY_MASK     0x04       // P52
#define PIN_VBUS_MASK    0x08       // P53
#define PIN_HALL_MASK    0x10       // P54
#define KEY_DOWN()       ((PORT5 & PIN_KEY_MASK) == 0)
#define VBUS_PLUGGED()   ((PORT5 & PIN_VBUS_MASK) != 0)
#define HALL_HIGH()      ((PORT5 & PIN_HALL_MASK) != 0)
#define LVD_IS_LOW()     ((LVDCON & 0x40) != 0)

#define LAMP_RED_ON()    (PORT6 = 0x41)   // P61 低=红亮，其余灭
#define LAMP_RED_OFF()   (PORT6 = 0x43)   // P61 高=红灭，其余灭

//==================== 工作模式（业务状态）====================//
#define MODE_OFF         0          // OFF 档（SLEEP 待机）
#define MODE_4200K       1          // 常亮档 4200K
#define MODE_2700K       2          // 定时档 2700K + 30min + ZS
#define MODE_RGB         3          // 彩灯档 RGB 自动变色/锁色
#define MODE_RED_FLASH    4          // 红光慢闪档
#define MODE_LOW_BAT      5          // 低电保护/关机休眠

//==================== 按键上下文与事件 ====================//
#define KEY_CTX_ACTIVE   0          // 活动档：单击延迟300ms判双击，长按500ms调光
#define KEY_CTX_OFF      1          // OFF待机：松手<3s为短按，按满3s为长按
#define KEY_CTX_SLEEP    2          // 用户休眠：只认按满3s，短按忽略

#define KEY_EVT_NONE     0
#define KEY_EVT_SHORT    1          // 短按
#define KEY_EVT_DOUBLE   2          // 双击
#define KEY_EVT_LONG     3          // 长按（ACTIVE=500ms，OFF/SLEEP=3000ms）
#define KEY_EVT_HOLD     4          // 长按持续期间每50ms一次（调光步进）
#define KEY_EVT_RELEASE  5          // 长按后松开

//==================== 时间参数 ====================//
#define KEY_DEBOUNCE_MS        10     // 按键去抖 10ms
#define KEY_DOUBLE_MS          300    // 双击判定窗口 300ms
#define KEY_LONG_MS            500    // 活动档长按判定 500ms（进入调光）
#define KEY_LONG_3S_MS         3000   // OFF/休眠档长按判定 3000ms（3s 进休眠/退出）
#define DIM_STEP_MS            50     // 调光步进周期 50ms（每步 1%）
#define DIM_MIN_PCT            10     // 无极调光最低亮度 10%（客户 2026-12-28 由 30% 降到 10%）
#define TIMER_30MIN_SEC        1800   // 定时档 30min 倒计时（秒）
#define RGB_FADE_STEP_MS       20     // 彩灯渐变步进 20ms
#define RGB_FADE_STEPS         50     // 每段渐变步数：50 步 x 20ms = 1s 过渡到下一色
#define RED_FLASH_HALF_MS      500    // 红光慢闪半周期 500ms
#define BLINK_HALF_MS          200    // 提示闪灯（闪 3 次）半周期 200ms
#define LOW_BAT_HALF_MS        250    // 低电红灯闪烁半周期 250ms
#define LOW_BAT_BLINK_CNT      6      // 低电红灯闪烁次数 6 次（共 3s）
#define LVD_FILTER_MS          200    // LVD 低电 200ms 滤波

//==================== 全局变量（全部在 bsp_init 显式赋初值，不清整片 RAM）====================//
volatile unsigned char g_tick_ms;           // 1ms 节拍（TCC ISR 递增，bsp_tick_wait 消耗）

// 业务状态
unsigned char g_mode;                       // 当前档位 MODE_*
unsigned char g_bright_pct;                 // 当前档亮度 10~100（%）
unsigned char g_dim_up;                     // 下次长按调光方向 0=降 1=升
unsigned char g_dimming;                    // 1=正在长按调光
unsigned char g_lvd_low_ms;                 // LVD 低电持续计时(ms)

// 按键模块内部状态
unsigned char g_key_context;                // 按键上下文 KEY_CTX_*
unsigned char g_key_stable_level;           // 去抖后的稳定电平 0=松 1=按
unsigned char g_key_press_ok;               // 本次按下是否已通过去抖确认
unsigned char g_key_debounce_ms;            // 去抖计时(ms)
unsigned char g_key_second_press;           // 本次按下是双击的第二下
unsigned char g_key_long_sent;              // ACTIVE 长按事件已发出
unsigned char g_key_long_3s_sent;           // OFF/SLEEP 3s 长按事件已发出
unsigned char g_key_repeat_ms;              // 长按保持事件间隔计时(ms)（调光步进）
unsigned int  g_key_press_ms;               // 按下持续时间(ms)
unsigned int  g_key_double_wait_ms;         // 双击等待剩余时间(ms)

// 彩灯自动渐变（哈瑞宝顺序：红->绿->橙->黄->蓝->粉，无 Off）
unsigned char g_rgb_target;                 // 正在渐变去的目标色 0红 1绿 2橙 3黄 4蓝 5粉
unsigned char g_rgb_r;                      // 当前红通道值 0~100
unsigned char g_rgb_g;                      // 当前绿通道值 0~100
unsigned char g_rgb_b;                      // 当前蓝通道值 0~100
signed char   g_rgb_step_r;                 // 本段每步红通道增量(-2~2)
signed char   g_rgb_step_g;                 // 本段每步绿通道增量(-2~2)
signed char   g_rgb_step_b;                 // 本段每步蓝通道增量(-2~2)
unsigned char g_rgb_step_cnt;               // 本段渐变已走步数 0~50
unsigned int  g_rgb_fade_ms;                // 渐变步进计时(ms)
unsigned char g_rgb_lock;                   // 1=锁定当前颜色（停止渐变）

// 红光慢闪
unsigned int  g_red_flash_ms;               // 半周期计时(ms)
unsigned char g_red_flash_on;               // 1=红灯亮 0=灭

// 30min 定时（倒计时）
unsigned int  g_timer_remain_sec;           // 剩余秒
unsigned int  g_timer_remain_ms;            // 秒内毫秒计数

// PWM 动态写 IOC 寄存器临时量（IOCP_W1 内联汇编引用全局符号）
volatile unsigned char g_pwm_hi_byte;       // 写入值高字节（PRD 高4位+PDC 高4位）
volatile unsigned char g_pwm_lo_byte;       // 写入值低字节

//==================== 函数声明 ====================//
// 系统/硬件层
void bsp_init(void);
void bsp_tick_wait(void);
void bsp_wait_ms(unsigned int ms);
void bsp_sleep_p5(unsigned char mask);
// 按键模块
void key_clear(unsigned char context, unsigned char stable);
void key_reset(unsigned char context);
void key_arm(unsigned char context);
unsigned char key_scan_1ms(void);
unsigned char key_is_down(void);
// 灯效输出层
void lamp_all_off(void);
void lamp_pwm_duty(unsigned char channel, unsigned int pdc);
unsigned int lamp_bright_pdc(unsigned char bright_pct);
unsigned int lamp_rgb_pdc(unsigned char channel_level);
void lamp_output_4200k(unsigned char bright_pct);
void lamp_output_2700k(unsigned char bright_pct);
void lamp_rgb_update(void);
signed char lamp_rgb_step_delta(unsigned char cur, unsigned char target);
void lamp_rgb_fade_prepare(void);
void lamp_rgb_fade_step(void);
void lamp_apply_bright(void);
void blink_red_3_time(void);
void blink_white_3_time(void);
// 业务模式层
void mode_enter_off(void);
void mode_enter_4200k(void);
void mode_enter_2700k(void);
void mode_enter_rgb(void);
void mode_enter_red_flash(void);
unsigned char mode_is_active(void);
void mode_next(void);
void dim_step(void);
void mode_active_key(unsigned char ev);
void mode_rgb_task(void);
void mode_red_flash_task(void);
void mode_timer_task(void);
unsigned char battery_poll_1ms(void);
void mode_run_active(void);
void hall_off_wait_open(void);
void mode_off_standby(void);
unsigned char mode_user_sleep(void);
void mode_low_bat_process(void);

//====================================================================//
// 主程序：只做上电判定与模式分发
//   优先级：低电保护 > 霍尔总开关 > OFF待机 > 活动档位
//====================================================================//
void main(void)
{
    bsp_init();

    if (!VBUS_PLUGGED() && LVD_IS_LOW())
    {
        g_mode = MODE_LOW_BAT;
    }
    else if (!HALL_HIGH())
    {
        mode_enter_4200k();             // 上电默认：常亮档 4200K 100%
    }

    while (1)
    {
        if (g_mode == MODE_LOW_BAT)
        {
            mode_low_bat_process();          // 红灯闪3s + SLEEP 等充电器
            g_mode = MODE_4200K;
            if (!HALL_HIGH())
            {
                mode_enter_4200k();         // 充电激活后默认 4200K 常亮档
            }
            continue;
        }

        if (HALL_HIGH())
        {
            hall_off_wait_open();           // 霍尔高：全灭 SLEEP，等霍尔回低
            mode_enter_4200k();             // 霍尔重新打开 -> 默认 4200K 常亮档
            continue;
        }

        if (g_mode == MODE_OFF)
        {
            mode_off_standby();             // OFF 待机，返回时退出到默认 4200K
            if (!HALL_HIGH())
            {
                mode_enter_4200k();
            }
            continue;
        }

        mode_run_active();                  // 活动档位运行
    }
}

//====================================================================//
// 系统/硬件层（bsp）
//====================================================================//
void bsp_init(void)
{
    unsigned char i;

    DI();
    IOCP_W(WDTCR, 0x00);

    // 输出初值：P50/P51 低=Q1/Q2 关；P60/P61/P66 高=RGB 灭；P67 低=ZS 灭
    PORT5 = 0x00;
    PORT6 = 0x43;           // bit0/1/6=1，bit7=0
    PORT7 = 0x00;

    // 先全部设为输入高阻，等 PWM 占空比锁存后再切输出，避免上电闪灯
    IOCP_W(P5CR, 0x1F);     // P50~P54 输入，P55/P56/P57 输出低
    IOCP_W(P6CR, 0xFF);
    IOCP_W(P7CR, 0x00);

    // 上下拉：仅 P52 按键开内部上拉(PHDCR1 bit2=0)，其余全部关闭
    IOCP_W(PHDCR0, 0xFF);
    IOCP_W(PHDCR1, 0xFB);
    IOCP_W(PHDCR2, 0xFF);
    IOCP_W(PDCR, 0xFF);
    IOCP_W(P6ODCR, 0x00);
    IOCP_W(P6PHCR, 0xFF);

    // 四级驱动增强（选项已选 P67-P66/P62-P60 四级，软件必须使能）
    P6HDCR = 0xFF;
    P6HSCR = 0xFF;

    // LVD：检测 VDD，2.9V（LVDSEL=01001），使能
    LVDCON = 0x89;

    // PWM 映射：IPWM2->P50(bit5:4=01)，IPWM1->P51(bit3:2=01)
    IOCP_W(PWMSCR, 0x14);

    // 三路 LED PWM：PRD=1000(0x3E8)，PDC=1001(0x3E9)=灭
    IOCP_W(PRDCH1, 0x33);
    IOCP_W(PRDL1, 0xE8);
    IOCP_W(PDCL1, 0xE9);
    IOCP_W(PRDCH2, 0x33);
    IOCP_W(PRDL2, 0xE8);
    IOCP_W(PDCL2, 0xE9);
    IOCP_W(PRDCH3, 0x33);
    IOCP_W(PRDL3, 0xE8);
    IOCP_W(PDCL3, 0xE9);

    // 用 TCC 做约 0.8ms 等待：期间 P6/P5 仍为输入高阻，LED 不亮
    CONTW(0x02);            // TCC 1:8 分频，4us/计数
    TCC = 0;
    PWM1CON = 0xE0;         // T1EN + IPWM1EN + PWM1EN，先锁存“灭”占空比
    PWM2CON = 0xE0;         // T2EN + IPWM2EN + PWM2EN
    PWM3CON = 0xA0;         // T3EN + PWM3EN
    while (TCC < 200) { }

    // 再等 LVD 输出稳定约 10ms（10×1ms）：同样轮询 TCC 计数值，
    // 不依赖 TCIF/EI/IMR（对齐 06 哈瑞宝 while 死等的修复写法）
    for (i = 0; i < 10; i++)
    {
        TCC = 0;
        while (TCC < 250) { }
    }

    // PWM 占空比已锁存为灭，切为输出：P50/P51 输出使能(PWM/IOC 接管)，
    // P60/P61/P66 输出高(灭)，P67 输出低(ZS 灭)
    IOCP_W(P5CR, 0x1C);     // P52/P53/P54 输入，其余输出
    IOCP_W(P6CR, 0x00);     // P6 全输出
    PWM1CON = 0xA0;         // 关 IPWM1（P51 回 GPIO 低=2700K 灭）
    PWM2CON = 0xA0;         // 关 IPWM2（P50 回 GPIO 低=4200K 灭）
    PWM3CON = 0xA0;

    // 全局变量初值
    g_tick_ms = 0;
    g_mode = MODE_4200K;
    g_bright_pct = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_low_ms = 0;

    g_key_context = KEY_CTX_ACTIVE;
    g_key_stable_level = 0;
    g_key_press_ok = 0;
    g_key_debounce_ms = 0;
    g_key_second_press = 0;
    g_key_long_sent = 0;
    g_key_long_3s_sent = 0;
    g_key_repeat_ms = 0;
    g_key_press_ms = 0;
    g_key_double_wait_ms = 0;

    g_rgb_target = 0;
    g_rgb_r = 0;
    g_rgb_g = 0;
    g_rgb_b = 0;
    g_rgb_step_r = 0;
    g_rgb_step_g = 0;
    g_rgb_step_b = 0;
    g_rgb_step_cnt = 0;
    g_rgb_fade_ms = 0;
    g_rgb_lock = 0;
    g_red_flash_ms = 0;
    g_red_flash_on = 0;
    g_timer_remain_sec = 0;
    g_timer_remain_ms = 0;
    g_pwm_hi_byte = 0;
    g_pwm_lo_byte = 0;

    // 1ms 时基：TCC=6 -> (256-6)*4us=1000us
    TCC = 6;
    ISR = 0x00;
    IOCP_W(IMR, 0x01);      // 仅 TCIE
    EI();
}

// 等待 1ms 节拍（主循环与阻塞式闪灯/计时共用）
void bsp_tick_wait(void)
{
    while (1)
    {
        DI();
        if (g_tick_ms)
        {
            g_tick_ms--;
            EI();
            return;
        }
        EI();
    }
}

void bsp_wait_ms(unsigned int ms)
{
    while (ms)
    {
        bsp_tick_wait();
        ms--;
    }
}

// SLEEP 睡眠等待（端口变化查询方式唤醒，DI 不进中断向量）
//   mask：P5ICECR 使能位，bit2=P52 key，bit3=P53 VBUS，bit4=P54 hall
void bsp_sleep_p5(unsigned char mask)
{
    LVDCON = 0x09;          // 睡前关 LVD 省电
    P5ICECR = mask;
    P6ICECR = 0x00;
    ISR = 0x00;
    DI();
    IOCP_W(WDTCR, 0x00);
    CPUCON = 0x00;          // IDLE=0：SLEEP 深度休眠
    IOCP_W(IMR, 0x08);      // P5ICIE
    SLEEP();
    NOP();
    NOP();
    NOP();
    NOP();
    CWDT();

    // 唤醒后恢复
    P5ICECR = 0x00;
    P6ICECR = 0x00;
    CONTW(0x02);
    TCC = 6;
    ISR = 0x00;
    IOCP_W(WDTCR, 0x00);
    IOCP_W(IMR, 0x01);
    LVDCON = 0x89;
    g_tick_ms = 0;
    EI();
}

//====================================================================//
// 按键模块（key）：只输出手势事件，不含任何业务逻辑
//====================================================================//
void key_clear(unsigned char context, unsigned char stable)
{
    g_key_context = context;
    g_key_stable_level = stable;
    g_key_press_ok = 0;
    g_key_debounce_ms = 0;
    g_key_second_press = 0;
    g_key_long_sent = 0;
    g_key_long_3s_sent = 0;
    g_key_repeat_ms = 0;
    g_key_press_ms = 0;
    g_key_double_wait_ms = 0;
}

// 进入新模式/档位时调用：当前若正按着键不算一次新按键（需先松开）
void key_reset(unsigned char context)
{
    key_clear(context, KEY_DOWN() ? 1 : 0);
}

// 休眠唤醒后重新开始检测按键：按“松开”状态重新去抖（防毛刺）
void key_arm(unsigned char context)
{
    key_clear(context, 0);
}

unsigned char key_is_down(void)
{
    return g_key_stable_level;
}

// 每 1ms 调用一次，返回 KEY_EVT_*（无事件返回 KEY_EVT_NONE）
unsigned char key_scan_1ms(void)
{
    unsigned char raw;
    unsigned char ev;

    raw = KEY_DOWN() ? 1 : 0;
    ev = KEY_EVT_NONE;

    // 1) 去抖 + 按下/松开沿
    if (raw != g_key_stable_level)
    {
        g_key_debounce_ms++;
        if (g_key_debounce_ms >= KEY_DEBOUNCE_MS)
        {
            g_key_debounce_ms = 0;
            g_key_stable_level = raw;
            if (raw)
            {
                // 按下沿
                g_key_press_ok = 1;
                g_key_press_ms = 0;
                g_key_repeat_ms = 0;
                g_key_long_sent = 0;
                g_key_long_3s_sent = 0;
                if (g_key_context == KEY_CTX_ACTIVE && g_key_double_wait_ms)
                {
                    g_key_double_wait_ms = 0;      // 双击窗口内第二下：取消单击
                    g_key_second_press = 1;
                }
                else
                {
                    g_key_second_press = 0;
                }
            }
            else
            {
                // 松开沿：只有经过有效按下才产生事件
                if (g_key_press_ok)
                {
                    g_key_press_ok = 0;
                    if (g_key_context == KEY_CTX_ACTIVE)
                    {
                        if (g_key_second_press)
                        {
                            g_key_second_press = 0;
                            ev = g_key_long_sent ? KEY_EVT_RELEASE : KEY_EVT_DOUBLE;
                        }
                        else if (g_key_long_sent)
                        {
                            ev = KEY_EVT_RELEASE;
                        }
                        else
                        {
                            g_key_double_wait_ms = KEY_DOUBLE_MS;  // 等双击窗口
                        }
                    }
                    else if (g_key_context == KEY_CTX_OFF)
                    {
                        ev = g_key_long_3s_sent ? KEY_EVT_RELEASE : KEY_EVT_SHORT;
                    }
                    else
                    {
                        ev = KEY_EVT_RELEASE;
                    }
                }
                g_key_second_press = 0;
                g_key_long_sent = 0;
                g_key_long_3s_sent = 0;
            }
        }
    }
    else
    {
        g_key_debounce_ms = 0;
    }

    // 2) 按住计时：长按 / 调光保持
    if (g_key_stable_level && g_key_press_ok)
    {
        if (g_key_press_ms < 60000)
        {
            g_key_press_ms++;
        }
        if (g_key_context == KEY_CTX_ACTIVE)
        {
            if (!g_key_long_sent && g_key_press_ms >= KEY_LONG_MS)
            {
                g_key_long_sent = 1;
                g_key_repeat_ms = 0;
                ev = KEY_EVT_LONG;
            }
            else if (g_key_long_sent)
            {
                g_key_repeat_ms++;
                if (g_key_repeat_ms >= DIM_STEP_MS)
                {
                    g_key_repeat_ms = 0;
                    ev = KEY_EVT_HOLD;
                }
            }
        }
        else if (!g_key_long_3s_sent && g_key_press_ms >= KEY_LONG_3S_MS)
        {
            g_key_long_3s_sent = 1;
            ev = KEY_EVT_LONG;
        }
    }

    // 3) 双击窗口结束 -> 单击
    if (g_key_double_wait_ms)
    {
        g_key_double_wait_ms--;
        if (g_key_double_wait_ms == 0)
        {
            ev = KEY_EVT_SHORT;
        }
    }
    return ev;
}

//====================================================================//
// 灯效输出层（lamp）：只负责把亮度/颜色/闪灯画到硬件上
//====================================================================//
// PWM 占空比动态写入（IOCP_W 只支持数字字面量，动态值走 IOCP_W1）
//   pdc 范围 1~1001：PRDCH 高 4 位固定 PRD 高位=3，低 4 位=PDC 高 4 位
void lamp_pwm_duty(unsigned char channel, unsigned int pdc)
{
    g_pwm_hi_byte = (unsigned char)(0x30 | (pdc >> 8));
    g_pwm_lo_byte = (unsigned char)(pdc & 0x00FF);
    if (channel == 1)
    {
        IOCP_W1(PRDCH1, _g_pwm_hi_byte);
        IOCP_W1(PDCL1, _g_pwm_lo_byte);
    }
    else if (channel == 2)
    {
        IOCP_W1(PRDCH2, _g_pwm_hi_byte);
        IOCP_W1(PDCL2, _g_pwm_lo_byte);
    }
    else
    {
        IOCP_W1(PRDCH3, _g_pwm_hi_byte);
        IOCP_W1(PDCL3, _g_pwm_lo_byte);
    }
}

unsigned int lamp_bright_pdc(unsigned char bright_pct)
{
    if (bright_pct >= 100)
    {
        return 1;           // 100%：写 0 实测恒高不亮，写 1 约 99.9%
    }
    if (bright_pct == 0)
    {
        return 1001;        // 灭：大于 PRD 恒高(RGB 灭 / IPWM 恒低关栅极)
    }
    return ((unsigned int)(100 - bright_pct)) * 10;
}

unsigned int lamp_rgb_pdc(unsigned char channel_level)
{
    unsigned char scaled_level;
    if (channel_level == 0 || g_bright_pct == 0)
    {
        return 1001;
    }
    if (g_bright_pct >= 100)
    {
        scaled_level = channel_level;
    }
    else
    {
        scaled_level = (unsigned char)(((unsigned int)channel_level * g_bright_pct) / 100);
    }
    return lamp_bright_pdc(scaled_level);
}

// 全灭：关 PWM、占空比回“灭”、所有输出脚置安全电平
void lamp_all_off(void)
{
    PWM0CON = 0x00;
    PWM1CON = 0x00;
    PWM2CON = 0x00;
    PWM3CON = 0x00;
    PWM4CON = 0x00;

    IOCP_W(PRDCH1, 0x33);
    IOCP_W(PRDL1, 0xE8);
    IOCP_W(PDCL1, 0xE9);
    IOCP_W(PRDCH2, 0x33);
    IOCP_W(PRDL2, 0xE8);
    IOCP_W(PDCL2, 0xE9);
    IOCP_W(PRDCH3, 0x33);
    IOCP_W(PRDL3, 0xE8);
    IOCP_W(PDCL3, 0xE9);

    PORT5 = 0x00;           // P50/P51 低=白光关；P55/P56/P57 低
    PORT6 = 0x43;           // P60/P61/P66 高=RGB 灭；P67 低=ZS 灭
    IOCP_W(P5CR, 0x1C);
    IOCP_W(P6CR, 0x00);
}

// 点亮 4200K 灯：P50 经 IPWM2 驱动 Q1；P60 设输入避免把 RGB 绿带亮
void lamp_output_4200k(unsigned char bright_pct)
{
    lamp_all_off();
    lamp_pwm_duty(2, lamp_bright_pdc(bright_pct));
    PWM1CON = 0xA0;         // P61/PWM1 恒高灭
    PWM2CON = 0xE0;         // PWM2 + IPWM2 -> P50 4200K
    PWM3CON = 0xA0;         // P66/PWM3 恒高灭
    IOCP_W(P6CR, 0x01);     // P60 设输入
}

// 点亮 2700K 灯 + ZS 定时指示：P51 经 IPWM1 驱动 Q2；P61 设输入避免带亮 RGB 红
void lamp_output_2700k(unsigned char bright_pct)
{
    lamp_all_off();
    lamp_pwm_duty(1, lamp_bright_pdc(bright_pct));
    PORT6 = 0xC3;           // P67(ZS) 高亮；RGB 脚高灭
    IOCP_W(P6CR, 0x02);     // P61 设输入
    PWM1CON = 0xE0;         // PWM1 + IPWM1 -> P51 2700K
    PWM2CON = 0xA0;         // P60 恒高灭
    PWM3CON = 0xA0;
}

// 把当前 RGB 通道值（0~100，已含档位亮度 g_bright_pct）输出到三路 PWM
//   红 P61/PWM1、绿 P60/PWM2、蓝 P66/PWM3；调光时直接调用即可生效
void lamp_rgb_update(void)
{
    lamp_pwm_duty(1, lamp_rgb_pdc(g_rgb_r));   // 红 P61/PWM1
    lamp_pwm_duty(2, lamp_rgb_pdc(g_rgb_g));   // 绿 P60/PWM2
    lamp_pwm_duty(3, lamp_rgb_pdc(g_rgb_b));   // 蓝 P66/PWM3
}

// 单通道每步增量：色表通道值只有 0/50/100，配合 50 步/段：
//   差 100 -> 每步 +/-2，差 50 -> 每步 +/-1，差 0 -> 0
signed char lamp_rgb_step_delta(unsigned char cur, unsigned char target)
{
    if (target > cur)
    {
        return ((target - cur) >= 100) ? 2 : 1;
    }
    if (cur > target)
    {
        return ((cur - target) >= 100) ? -2 : -1;
    }
    return 0;
}

// 按当前颜色到目标色 g_rgb_target 计算每步增量（在纯色起点调用）：
// 目标色（哈瑞宝顺序，无 Off）：
//   红(100,0,0) -> 绿(0,100,0) -> 橙(100,50,0) -> 黄(100,100,0)
//   -> 蓝(0,0,100) -> 粉(100,0,100) -> 红
void lamp_rgb_fade_prepare(void)
{
    unsigned char to_r;
    unsigned char to_g;
    unsigned char to_b;

    switch (g_rgb_target)
    {
        case 0: to_r = 100; to_g = 0;   to_b = 0;   break;    // 红
        case 1: to_r = 0;   to_g = 100; to_b = 0;   break;    // 绿
        case 2: to_r = 100; to_g = 50;  to_b = 0;   break;    // 橙
        case 3: to_r = 100; to_g = 100; to_b = 0;   break;    // 黄
        case 4: to_r = 0;   to_g = 0;   to_b = 100; break;    // 蓝
        default: to_r = 100; to_g = 0;  to_b = 100; break;    // 粉
    }

    g_rgb_step_r = lamp_rgb_step_delta(g_rgb_r, to_r);
    g_rgb_step_g = lamp_rgb_step_delta(g_rgb_g, to_g);
    g_rgb_step_b = lamp_rgb_step_delta(g_rgb_b, to_b);
}

// 彩灯渐变走一步：当前通道值按增量靠近目标色并输出
// 每段 50 步（20ms/步）走完正好到达目标纯色，见 RGB_FADE_STEPS
void lamp_rgb_fade_step(void)
{
    g_rgb_r = (unsigned char)((int)g_rgb_r + (int)g_rgb_step_r);
    g_rgb_g = (unsigned char)((int)g_rgb_g + (int)g_rgb_step_g);
    g_rgb_b = (unsigned char)((int)g_rgb_b + (int)g_rgb_step_b);
    lamp_rgb_update();
}

// 当前档位亮度变化后立即生效
void lamp_apply_bright(void)
{
    if (g_mode == MODE_4200K)
    {
        lamp_pwm_duty(2, lamp_bright_pdc(g_bright_pct));
    }
    else if (g_mode == MODE_2700K)
    {
        lamp_pwm_duty(1, lamp_bright_pdc(g_bright_pct));
    }
    else if (g_mode == MODE_RGB)
    {
        lamp_rgb_update();
    }
}

// 红灯闪 3 次（进入休眠提示）
void blink_red_3_time(void)
{
    unsigned char i;
    lamp_all_off();
    for (i = 0; i < 3; i++)
    {
        LAMP_RED_ON();
        bsp_wait_ms(BLINK_HALF_MS);
        LAMP_RED_OFF();
        bsp_wait_ms(BLINK_HALF_MS);
    }
}

// 4200K 暖白闪 3 次（退出休眠提示）
void blink_white_3_time(void)
{
    unsigned char i;
    for (i = 0; i < 3; i++)
    {
        lamp_output_4200k(100);
        bsp_wait_ms(BLINK_HALF_MS);
        lamp_all_off();
        bsp_wait_ms(BLINK_HALF_MS);
    }
}

//====================================================================//
// 业务模式层（mode）：档位进入/切换、周期任务、按键事件响应
//====================================================================//
void mode_enter_off(void)
{
    g_mode = MODE_OFF;
    g_dimming = 0;
    lamp_all_off();
}

// 进入默认常亮档：4200K 100%，ZS 灭
void mode_enter_4200k(void)
{
    g_mode = MODE_4200K;
    g_bright_pct = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_low_ms = 0;
    key_reset(KEY_CTX_ACTIVE);
    lamp_output_4200k(100);
}

// 进入定时档：2700K 100% + 30min + ZS 亮
void mode_enter_2700k(void)
{
    g_mode = MODE_2700K;
    g_bright_pct = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_low_ms = 0;
    g_timer_remain_sec = TIMER_30MIN_SEC;
    g_timer_remain_ms = 0;
    key_reset(KEY_CTX_ACTIVE);
    lamp_output_2700k(100);
}

// 进入彩灯档：从红色开始平滑自动渐变（下一目标色绿），亮度 100%
void mode_enter_rgb(void)
{
    g_mode = MODE_RGB;
    g_bright_pct = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_low_ms = 0;
    g_rgb_target = 1;          // 目标色：绿（当前显示红，进入后向绿渐变）
    g_rgb_r = 100;          // 初始显示红 (100,0,0)
    g_rgb_g = 0;
    g_rgb_b = 0;
    g_rgb_step_cnt = 0;
    g_rgb_fade_ms = 0;
    g_rgb_lock = 0;
    key_reset(KEY_CTX_ACTIVE);
    lamp_all_off();
    PWM1CON = 0xA0;         // 仅 PWM1/PWM2/PWM3 输出，不启用 IPWM
    PWM2CON = 0xA0;
    PWM3CON = 0xA0;
    lamp_rgb_fade_prepare();    // 红 -> 绿 每步增量
    lamp_rgb_update();      // 初始红色 100%
}

// 进入红光慢闪档
void mode_enter_red_flash(void)
{
    g_mode = MODE_RED_FLASH;
    g_bright_pct = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_low_ms = 0;
    g_red_flash_ms = 0;
    g_red_flash_on = 1;
    key_reset(KEY_CTX_ACTIVE);
    lamp_all_off();
    LAMP_RED_ON();
}

unsigned char mode_is_active(void)
{
    return (g_mode >= MODE_4200K && g_mode <= MODE_RED_FLASH) ? 1 : 0;
}

// 单击：常亮4200 -> 定时2700 -> 彩灯 -> 红光慢闪 -> OFF
void mode_next(void)
{
    if (g_mode == MODE_4200K)
    {
        mode_enter_2700k();
    }
    else if (g_mode == MODE_2700K)
    {
        mode_enter_rgb();
    }
    else if (g_mode == MODE_RGB)
    {
        mode_enter_red_flash();
    }
    else if (g_mode == MODE_RED_FLASH)
    {
        mode_enter_off();
    }
}

void dim_step(void)
{
    if (g_dim_up)
    {
        if (g_bright_pct < 100)
        {
            g_bright_pct++;
        }
    }
    else
    {
        if (g_bright_pct > DIM_MIN_PCT)
        {
            g_bright_pct--;
        }
    }
    lamp_apply_bright();
}

// 活动档位按键事件分发（按键模块只给事件，这里决定业务动作）
void mode_active_key(unsigned char ev)
{
    if (ev == KEY_EVT_SHORT)
    {
        mode_next();
    }
    else if (ev == KEY_EVT_DOUBLE)
    {
        if (g_mode == MODE_RGB)
        {
            g_rgb_lock = !g_rgb_lock;       // 仅彩灯档双击锁色/解锁
        }
    }
    else if (ev == KEY_EVT_LONG)
    {
        if (g_mode == MODE_4200K || g_mode == MODE_2700K || g_mode == MODE_RGB)
        {
            g_dimming = 1;                  // 常亮/定时/彩灯长按开始调光
        }
    }
    else if (ev == KEY_EVT_HOLD)
    {
        if (g_dimming)
        {
            dim_step();
        }
    }
    else if (ev == KEY_EVT_RELEASE)
    {
        if (g_dimming)
        {
            g_dimming = 0;
            g_dim_up = !g_dim_up;           // 每次调光后反向
        }
    }
}

// 彩灯自动渐变：每 20ms 走一步，每段 50 步(~1s)到达目标纯色后切下一色
// 双击锁色时停住当前颜色（含渐变中间色），此时长按调光仍然生效
void mode_rgb_task(void)
{
    if (g_rgb_lock)
    {
        return;
    }
    g_rgb_fade_ms++;
    if (g_rgb_fade_ms < RGB_FADE_STEP_MS)
    {
        return;
    }
    g_rgb_fade_ms = 0;
    lamp_rgb_fade_step();
    g_rgb_step_cnt++;
    if (g_rgb_step_cnt >= RGB_FADE_STEPS)
    {
        g_rgb_step_cnt = 0;
        g_rgb_target++;
        if (g_rgb_target >= 6)
        {
            g_rgb_target = 0;
        }
        lamp_rgb_fade_prepare();    // 以当前纯色为起点，瞄准下一目标色
    }
}

void mode_red_flash_task(void)
{
    g_red_flash_ms++;
    if (g_red_flash_ms >= RED_FLASH_HALF_MS)
    {
        g_red_flash_ms = 0;
        g_red_flash_on = !g_red_flash_on;
        if (g_red_flash_on)
        {
            LAMP_RED_ON();
        }
        else
        {
            LAMP_RED_OFF();
        }
    }
}

void mode_timer_task(void)
{
    g_timer_remain_ms++;
    if (g_timer_remain_ms >= 1000)
    {
        g_timer_remain_ms = 0;
        if (g_timer_remain_sec)
        {
            g_timer_remain_sec--;
        }
        if (g_timer_remain_sec == 0)
        {
            mode_enter_off();           // 30min 到，关灯进 OFF 档
        }
    }
}

// 低电压检测：未插充电器且 LVD 2.9V 连续低 200ms 返回 1
unsigned char battery_poll_1ms(void)
{
    if (VBUS_PLUGGED())
    {
        g_lvd_low_ms = 0;
        return 0;
    }
    if (LVD_IS_LOW())
    {
        if (g_lvd_low_ms < LVD_FILTER_MS)
        {
            g_lvd_low_ms++;
        }
        if (g_lvd_low_ms >= LVD_FILTER_MS)
        {
            g_lvd_low_ms = 0;
            return 1;
        }
    }
    else
    {
        g_lvd_low_ms = 0;
    }
    return 0;
}

// 活动档位主循环（1ms 节拍）
void mode_run_active(void)
{
    unsigned char ev;

    while (mode_is_active())
    {
        bsp_tick_wait();

        if (HALL_HIGH())
        {
            lamp_all_off();
            return;
        }

        ev = key_scan_1ms();
        if (ev != KEY_EVT_NONE)
        {
            mode_active_key(ev);
            if (!mode_is_active())
            {
                return;                 // 单击切到 OFF
            }
        }

        if (battery_poll_1ms())
        {
            g_mode = MODE_LOW_BAT;
            lamp_all_off();
            return;
        }

        if (g_mode == MODE_RGB)
        {
            mode_rgb_task();
        }
        else if (g_mode == MODE_RED_FLASH)
        {
            mode_red_flash_task();
        }
        else if (g_mode == MODE_2700K)
        {
            mode_timer_task();
        }
    }
}

// 霍尔高电平灭灯待机：全灭 + SLEEP，返回时霍尔已回到低电平（打开）
void hall_off_wait_open(void)
{
    lamp_all_off();
    while (HALL_HIGH())
    {
        bsp_sleep_p5(0x10);         // 仅 P54 霍尔变化唤醒
    }
}

// 用户休眠：SLEEP 等 P52 长按 3s 或 P53 充电器
//   返回 0：长按 3s 退出（已闪 4200K 3 次）-> 主循环进默认 4200K
//   返回 1：插 USB 激活（已闪 4200K 3 次）-> 留在 OFF 档待机
unsigned char mode_user_sleep(void)
{
    unsigned char ev;

    lamp_all_off();
    while (1)
    {
        // 插着 USB 时 P53 不会产生电平变化，先直接判 VBUS，避免睡死
        if (VBUS_PLUGGED())
        {
            blink_white_3_time();
            g_mode = MODE_OFF;
            return 1;
        }
        bsp_sleep_p5(0x0C);         // P52 按键 + P53 充电器
        if (VBUS_PLUGGED())
        {
            blink_white_3_time();
            g_mode = MODE_OFF;
            return 1;
        }
        if (KEY_DOWN())
        {
            key_arm(KEY_CTX_SLEEP);
            while (1)
            {
                bsp_tick_wait();
                if (VBUS_PLUGGED())
                {
                    blink_white_3_time();
                    g_mode = MODE_OFF;
                    return 1;
                }
                ev = key_scan_1ms();
                if (ev == KEY_EVT_LONG)
                {
                    blink_white_3_time();
                    return 0;       // 长按 3s 退出 -> 默认 4200K
                }
                if (!KEY_DOWN() && !key_is_down())
                {
                    break;          // 短按/毛刺：继续休眠
                }
            }
        }
    }
}

// OFF 档待机：SLEEP 等 P52 按键 / P54 霍尔
//   短按(<3s)：退出 -> 默认 4200K
//   长按(>=3s)：红灯闪 3 次 -> 用户休眠
//       - 休眠中长按 3s 退出 -> 默认 4200K
//       - 休眠中插 USB 激活 -> 留在 OFF 档待机
//   霍尔变为高：全灭等待霍尔回低 -> 返回后默认 4200K
void mode_off_standby(void)
{
    unsigned char ev;

    lamp_all_off();
    g_mode = MODE_OFF;
    while (1)
    {
        if (HALL_HIGH())
        {
            hall_off_wait_open();
            return;
        }
        bsp_sleep_p5(0x14);         // P52 按键 + P54 霍尔
        if (HALL_HIGH())
        {
            continue;
        }
        if (KEY_DOWN())
        {
            key_arm(KEY_CTX_OFF);
            while (1)
            {
                bsp_tick_wait();
                if (HALL_HIGH())
                {
                    hall_off_wait_open();
                    return;
                }
                ev = key_scan_1ms();
                if (ev == KEY_EVT_SHORT)
                {
                    return;         // 短按 <3s：退出 -> 默认 4200K
                }
                if (ev == KEY_EVT_LONG)
                {
                    blink_red_3_time();
                    if (mode_user_sleep() == 1)
                    {
                        break;      // USB 激活：回 OFF 待机
                    }
                    return;         // 长按 3s 退出休眠 -> 默认 4200K
                }
                if (!KEY_DOWN() && !key_is_down())
                {
                    break;          // 毛刺/未成单击：回待机
                }
            }
        }
    }
}

// 低电保护：红灯闪 3s（250ms 亮/灭 ×6）后关机休眠，仅 P53 充电器唤醒
//   期间插充电器立即取消返回（主循环恢复默认 4200K）
void mode_low_bat_process(void)
{
    unsigned char i;

    lamp_all_off();
    for (i = 0; i < LOW_BAT_BLINK_CNT; i++)
    {
        if (VBUS_PLUGGED())
        {
            return;
        }
        LAMP_RED_ON();
        bsp_wait_ms(LOW_BAT_HALF_MS);
        LAMP_RED_OFF();
        if (VBUS_PLUGGED())
        {
            return;
        }
        bsp_wait_ms(LOW_BAT_HALF_MS);
    }
    lamp_all_off();

    while (1)
    {
        if (VBUS_PLUGGED())
        {
            return;
        }
        bsp_sleep_p5(0x08);         // 仅 P53 充电器插入可唤醒
    }
}

//====================================================================//
// TCC 1ms 中断
//====================================================================//
void int_isr(void) __interrupt
{
    __asm__("org 0x08");
    PUSH(_A_BUFF, _R3_BUFF);

    if (TCIF)
    {
        ISR = 0xFE;         // 先清 TCIF
        TCC += 6;           // 自补偿中断延迟，保持 1ms 节拍
        g_tick_ms++;
    }

    POP(_A_BUFF, _R3_BUFF);
}

#endif   // MXSH_CL03_SHARED_IMPL
