//====================================================================//
// 项目：MXSH-CL03（伸缩露营灯增加灯板）
// 主控：XC8P8508（SOP14，OTP 2K×14bit ROM，IRC 8MHz/4 Clocks，Fcpu=2MHz）
// 版本：0.0.5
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
//          3) 修正命名：mode_enter_w4200() 明确表示“进入并点亮默认
//             4200K 常亮档”；休眠中按住按键时插 USB 也按 USB 激活处理
//          功能/时序/参数与 0.0.4 一致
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
//   短按循环：常亮4200K -> 定时档2700K(30min,ZS亮) -> 彩灯RGB自动变色
//             -> 红光慢闪(500ms亮/500ms灭) -> OFF档 -> 常亮4200K
//   长按(常亮/定时/彩灯)：按住500ms进入无极调光，每50ms步进1%，
//        亮度范围 30%~100%（最低30%）；每次长按方向与上次相反：
//        100% 长按降至 30%，下次长按从 30% 升至 100%，如此循环
//   彩灯档快速短按两次：锁定当前颜色；再快速短按两次恢复自动变色
//   彩灯自动变色顺序（按哈瑞宝）：红->绿->橙->黄->蓝->粉->红（无Off），
//        每色约 1s 自动切换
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
#define VERSION    "0.0.5"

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
#define MODE_W4200       1          // 常亮档 4200K
#define MODE_W2700       2          // 定时档 2700K + 30min + ZS
#define MODE_RGB         3          // 彩灯档 RGB 自动变色/锁色
#define MODE_REDFLASH    4          // 红光慢闪档
#define MODE_LOWBAT      5          // 低电保护/关机休眠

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
#define KEY_DB_MS        10
#define KEY_DOUBLE_MS    300
#define KEY_DIM_MS       500
#define KEY_SLEEP_MS     3000
#define DIM_STEP_MS      50
#define DIM_MIN          30          // 无极调光最低亮度 30%（客户 2026-12-26 确认）
#define TIMER_30MIN_SEC  1800
#define RGB_COLOR_MS     1000        // 彩灯自动变色每色保持 1s
#define RED_HALF_MS      500
#define BLINK_HALF_MS    200
#define LOWBAT_HALF_MS   250
#define LOWBAT_CNT       6
#define LVD_FILTER_MS    200

//==================== 全局变量（全部在 bsp_init 显式赋初值，不清整片 RAM）====================//
volatile unsigned char g_ms;        // 1ms 节拍（TCC ISR 递增）

// 业务状态
unsigned char g_mode;
unsigned char g_bright;             // 当前档亮度 30~100
unsigned char g_dim_up;             // 下次长按调光方向 0=降 1=升
unsigned char g_dimming;            // 1=正在长按调光
unsigned char g_lvd_cnt;            // LVD 低电滤波计数(ms)

// 按键模块内部状态
unsigned char g_key_ctx;
unsigned char g_key_stable;         // 去抖后的稳定电平 0=松 1=按
unsigned char g_key_pressed;        // 本次按下是否已被去抖确认
unsigned char g_key_db;             // 去抖计数
unsigned char g_key_second;         // 本次按下是双击的第二下
unsigned char g_key_long_sent;      // ACTIVE 长按事件已发出
unsigned char g_key_hold3_sent;     // OFF/SLEEP 3s 长按事件已发出
unsigned char g_key_step_ms;        // 调光步进计时
unsigned int  g_key_hold_ms;        // 按下持续时间(ms)
unsigned int  g_key_wait_ms;        // 单击等待(双击窗口,ms)

// 彩灯自动变色（哈瑞宝顺序：红->绿->橙->黄->蓝->粉，无 Off）
unsigned char g_rgb_seg;            // 0红 1绿 2橙 3黄 4蓝 5粉
unsigned int  g_rgb_ms;             // 当前颜色保持计时(ms)
unsigned char g_rgb_lock;           // 1=锁定颜色

// 红光慢闪
unsigned int  g_red_ms;
unsigned char g_red_on;

// 30min 定时
unsigned int  g_timer_sec;
unsigned int  g_timer_ms;

// PWM 动态写 IOC 寄存器临时量（IOCP_W1 内联汇编引用全局符号）
volatile unsigned char g_ph;
volatile unsigned char g_pl;

//==================== 函数声明 ====================//
// 系统/硬件层
void bsp_init(void);
void bsp_tick_wait(void);
void bsp_wait_ms(unsigned int ms);
void bsp_sleep_p5(unsigned char mask);
// 按键模块
void key_clear(unsigned char ctx, unsigned char stable);
void key_reset(unsigned char ctx);
void key_arm(unsigned char ctx);
unsigned char key_scan_1ms(void);
unsigned char key_is_down(void);
// 灯效输出层
void lamp_all_off(void);
void lamp_pwm_duty(unsigned char ch, unsigned int pdc);
unsigned int lamp_bright_pdc(unsigned char b);
unsigned int lamp_rgb_pdc(unsigned char w);
void lamp_output_4200(unsigned char bright);
void lamp_output_2700(unsigned char bright);
void lamp_rgb_update(void);
void lamp_apply_bright(void);
void blink_red3(void);
void blink_white3(void);
// 业务模式层
void mode_enter_off(void);
void mode_enter_w4200(void);
void mode_enter_w2700(void);
void mode_enter_rgb(void);
void mode_enter_redflash(void);
unsigned char mode_is_active(void);
void mode_next(void);
void dim_step(void);
void mode_active_key(unsigned char ev);
void mode_rgb_task(void);
void mode_redflash_task(void);
void mode_timer_task(void);
unsigned char battery_poll_1ms(void);
void mode_run_active(void);
void hall_off_wait_open(void);
void mode_off_standby(void);
unsigned char mode_user_sleep(void);
void mode_lowbat_process(void);

//====================================================================//
// 主程序：只做上电判定与模式分发
//   优先级：低电保护 > 霍尔总开关 > OFF待机 > 活动档位
//====================================================================//
void main(void)
{
    bsp_init();

    if (!VBUS_PLUGGED() && LVD_IS_LOW())
    {
        g_mode = MODE_LOWBAT;
    }
    else if (!HALL_HIGH())
    {
        mode_enter_w4200();             // 上电默认：常亮档 4200K 100%
    }

    while (1)
    {
        if (g_mode == MODE_LOWBAT)
        {
            mode_lowbat_process();          // 红灯闪3s + SLEEP 等充电器
            g_mode = MODE_W4200;
            if (!HALL_HIGH())
            {
                mode_enter_w4200();         // 充电激活后默认 4200K 常亮档
            }
            continue;
        }

        if (HALL_HIGH())
        {
            hall_off_wait_open();           // 霍尔高：全灭 SLEEP，等霍尔回低
            mode_enter_w4200();             // 霍尔重新打开 -> 默认 4200K 常亮档
            continue;
        }

        if (g_mode == MODE_OFF)
        {
            mode_off_standby();             // OFF 待机，返回时退出到默认 4200K
            if (!HALL_HIGH())
            {
                mode_enter_w4200();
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
    g_ms = 0;
    g_mode = MODE_W4200;
    g_bright = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_cnt = 0;

    g_key_ctx = KEY_CTX_ACTIVE;
    g_key_stable = 0;
    g_key_pressed = 0;
    g_key_db = 0;
    g_key_second = 0;
    g_key_long_sent = 0;
    g_key_hold3_sent = 0;
    g_key_step_ms = 0;
    g_key_hold_ms = 0;
    g_key_wait_ms = 0;

    g_rgb_seg = 0;
    g_rgb_ms = 0;
    g_rgb_lock = 0;
    g_red_ms = 0;
    g_red_on = 0;
    g_timer_sec = 0;
    g_timer_ms = 0;
    g_ph = 0;
    g_pl = 0;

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
        if (g_ms)
        {
            g_ms--;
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
    g_ms = 0;
    EI();
}

//====================================================================//
// 按键模块（key）：只输出手势事件，不含任何业务逻辑
//====================================================================//
void key_clear(unsigned char ctx, unsigned char stable)
{
    g_key_ctx = ctx;
    g_key_stable = stable;
    g_key_pressed = 0;
    g_key_db = 0;
    g_key_second = 0;
    g_key_long_sent = 0;
    g_key_hold3_sent = 0;
    g_key_step_ms = 0;
    g_key_hold_ms = 0;
    g_key_wait_ms = 0;
}

// 进入新模式/档位时调用：当前若正按着键不算一次新按键（需先松开）
void key_reset(unsigned char ctx)
{
    key_clear(ctx, KEY_DOWN() ? 1 : 0);
}

// 休眠唤醒后重新开始检测按键：按“松开”状态重新去抖（防毛刺）
void key_arm(unsigned char ctx)
{
    key_clear(ctx, 0);
}

unsigned char key_is_down(void)
{
    return g_key_stable;
}

// 每 1ms 调用一次，返回 KEY_EVT_*（无事件返回 KEY_EVT_NONE）
unsigned char key_scan_1ms(void)
{
    unsigned char raw;
    unsigned char ev;

    raw = KEY_DOWN() ? 1 : 0;
    ev = KEY_EVT_NONE;

    // 1) 去抖 + 按下/松开沿
    if (raw != g_key_stable)
    {
        g_key_db++;
        if (g_key_db >= KEY_DB_MS)
        {
            g_key_db = 0;
            g_key_stable = raw;
            if (raw)
            {
                // 按下沿
                g_key_pressed = 1;
                g_key_hold_ms = 0;
                g_key_step_ms = 0;
                g_key_long_sent = 0;
                g_key_hold3_sent = 0;
                if (g_key_ctx == KEY_CTX_ACTIVE && g_key_wait_ms)
                {
                    g_key_wait_ms = 0;      // 双击窗口内第二下：取消单击
                    g_key_second = 1;
                }
                else
                {
                    g_key_second = 0;
                }
            }
            else
            {
                // 松开沿：只有经过有效按下才产生事件
                if (g_key_pressed)
                {
                    g_key_pressed = 0;
                    if (g_key_ctx == KEY_CTX_ACTIVE)
                    {
                        if (g_key_second)
                        {
                            g_key_second = 0;
                            ev = g_key_long_sent ? KEY_EVT_RELEASE : KEY_EVT_DOUBLE;
                        }
                        else if (g_key_long_sent)
                        {
                            ev = KEY_EVT_RELEASE;
                        }
                        else
                        {
                            g_key_wait_ms = KEY_DOUBLE_MS;  // 等双击窗口
                        }
                    }
                    else if (g_key_ctx == KEY_CTX_OFF)
                    {
                        ev = g_key_hold3_sent ? KEY_EVT_RELEASE : KEY_EVT_SHORT;
                    }
                    else
                    {
                        ev = KEY_EVT_RELEASE;
                    }
                }
                g_key_second = 0;
                g_key_long_sent = 0;
                g_key_hold3_sent = 0;
            }
        }
    }
    else
    {
        g_key_db = 0;
    }

    // 2) 按住计时：长按 / 调光保持
    if (g_key_stable && g_key_pressed)
    {
        if (g_key_hold_ms < 60000)
        {
            g_key_hold_ms++;
        }
        if (g_key_ctx == KEY_CTX_ACTIVE)
        {
            if (!g_key_long_sent && g_key_hold_ms >= KEY_DIM_MS)
            {
                g_key_long_sent = 1;
                g_key_step_ms = 0;
                ev = KEY_EVT_LONG;
            }
            else if (g_key_long_sent)
            {
                g_key_step_ms++;
                if (g_key_step_ms >= DIM_STEP_MS)
                {
                    g_key_step_ms = 0;
                    ev = KEY_EVT_HOLD;
                }
            }
        }
        else if (!g_key_hold3_sent && g_key_hold_ms >= KEY_SLEEP_MS)
        {
            g_key_hold3_sent = 1;
            ev = KEY_EVT_LONG;
        }
    }

    // 3) 双击窗口结束 -> 单击
    if (g_key_wait_ms)
    {
        g_key_wait_ms--;
        if (g_key_wait_ms == 0)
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
void lamp_pwm_duty(unsigned char ch, unsigned int pdc)
{
    g_ph = (unsigned char)(0x30 | (pdc >> 8));
    g_pl = (unsigned char)(pdc & 0x00FF);
    if (ch == 1)
    {
        IOCP_W1(PRDCH1, _g_ph);
        IOCP_W1(PDCL1, _g_pl);
    }
    else if (ch == 2)
    {
        IOCP_W1(PRDCH2, _g_ph);
        IOCP_W1(PDCL2, _g_pl);
    }
    else
    {
        IOCP_W1(PRDCH3, _g_ph);
        IOCP_W1(PDCL3, _g_pl);
    }
}

unsigned int lamp_bright_pdc(unsigned char b)
{
    if (b >= 100)
    {
        return 1;           // 100%：写 0 实测恒高不亮，写 1 约 99.9%
    }
    if (b == 0)
    {
        return 1001;        // 灭：大于 PRD 恒高(RGB 灭 / IPWM 恒低关栅极)
    }
    return ((unsigned int)(100 - b)) * 10;
}

unsigned int lamp_rgb_pdc(unsigned char w)
{
    unsigned char s;
    if (w == 0 || g_bright == 0)
    {
        return 1001;
    }
    if (g_bright >= 100)
    {
        s = w;
    }
    else
    {
        s = (unsigned char)(((unsigned int)w * g_bright) / 100);
    }
    return lamp_bright_pdc(s);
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
void lamp_output_4200(unsigned char bright)
{
    lamp_all_off();
    lamp_pwm_duty(2, lamp_bright_pdc(bright));
    PWM1CON = 0xA0;         // P61/PWM1 恒高灭
    PWM2CON = 0xE0;         // PWM2 + IPWM2 -> P50 4200K
    PWM3CON = 0xA0;         // P66/PWM3 恒高灭
    IOCP_W(P6CR, 0x01);     // P60 设输入
}

// 点亮 2700K 灯 + ZS 定时指示：P51 经 IPWM1 驱动 Q2；P61 设输入避免带亮 RGB 红
void lamp_output_2700(unsigned char bright)
{
    lamp_all_off();
    lamp_pwm_duty(1, lamp_bright_pdc(bright));
    PORT6 = 0xC3;           // P67(ZS) 高亮；RGB 脚高灭
    IOCP_W(P6CR, 0x02);     // P61 设输入
    PWM1CON = 0xE0;         // PWM1 + IPWM1 -> P51 2700K
    PWM2CON = 0xA0;         // P60 恒高灭
    PWM3CON = 0xA0;
}

// RGB 自动变色（按哈瑞宝顺序，无 Off）：
//   红 -> 绿 -> 橙 -> 黄 -> 蓝 -> 粉 -> 红，每色约 1s
//   橙 = 红全亮+绿半亮；粉 = 红全亮+蓝全亮（与哈瑞宝配色一致）
void lamp_rgb_update(void)
{
    unsigned char r;
    unsigned char g;
    unsigned char b;

    switch (g_rgb_seg)
    {
        case 0: r = 100; g = 0;   b = 0;   break;    // 红
        case 1: r = 0;   g = 100; b = 0;   break;    // 绿
        case 2: r = 100; g = 50;  b = 0;   break;    // 橙
        case 3: r = 100; g = 100; b = 0;   break;    // 黄
        case 4: r = 0;   g = 0;   b = 100; break;    // 蓝
        default: r = 100; g = 0;  b = 100; break;    // 粉
    }
    lamp_pwm_duty(1, lamp_rgb_pdc(r));   // 红 P61/PWM1
    lamp_pwm_duty(2, lamp_rgb_pdc(g));   // 绿 P60/PWM2
    lamp_pwm_duty(3, lamp_rgb_pdc(b));   // 蓝 P66/PWM3
}

// 当前档位亮度变化后立即生效
void lamp_apply_bright(void)
{
    if (g_mode == MODE_W4200)
    {
        lamp_pwm_duty(2, lamp_bright_pdc(g_bright));
    }
    else if (g_mode == MODE_W2700)
    {
        lamp_pwm_duty(1, lamp_bright_pdc(g_bright));
    }
    else if (g_mode == MODE_RGB)
    {
        lamp_rgb_update();
    }
}

// 红灯闪 3 次（进入休眠提示）
void blink_red3(void)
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
void blink_white3(void)
{
    unsigned char i;
    for (i = 0; i < 3; i++)
    {
        lamp_output_4200(100);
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
void mode_enter_w4200(void)
{
    g_mode = MODE_W4200;
    g_bright = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_cnt = 0;
    key_reset(KEY_CTX_ACTIVE);
    lamp_output_4200(100);
}

// 进入定时档：2700K 100% + 30min + ZS 亮
void mode_enter_w2700(void)
{
    g_mode = MODE_W2700;
    g_bright = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_cnt = 0;
    g_timer_sec = TIMER_30MIN_SEC;
    g_timer_ms = 0;
    key_reset(KEY_CTX_ACTIVE);
    lamp_output_2700(100);
}

// 进入彩灯档：从红色开始自动变色，亮度 100%
void mode_enter_rgb(void)
{
    g_mode = MODE_RGB;
    g_bright = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_cnt = 0;
    g_rgb_seg = 0;
    g_rgb_ms = 0;
    g_rgb_lock = 0;
    key_reset(KEY_CTX_ACTIVE);
    lamp_all_off();
    PWM1CON = 0xA0;         // 仅 PWM1/PWM2/PWM3 输出，不启用 IPWM
    PWM2CON = 0xA0;
    PWM3CON = 0xA0;
    lamp_rgb_update();      // 初始红色 100%
}

// 进入红光慢闪档
void mode_enter_redflash(void)
{
    g_mode = MODE_REDFLASH;
    g_bright = 100;
    g_dim_up = 0;
    g_dimming = 0;
    g_lvd_cnt = 0;
    g_red_ms = 0;
    g_red_on = 1;
    key_reset(KEY_CTX_ACTIVE);
    lamp_all_off();
    LAMP_RED_ON();
}

unsigned char mode_is_active(void)
{
    return (g_mode >= MODE_W4200 && g_mode <= MODE_REDFLASH) ? 1 : 0;
}

// 单击：常亮4200 -> 定时2700 -> 彩灯 -> 红光慢闪 -> OFF
void mode_next(void)
{
    if (g_mode == MODE_W4200)
    {
        mode_enter_w2700();
    }
    else if (g_mode == MODE_W2700)
    {
        mode_enter_rgb();
    }
    else if (g_mode == MODE_RGB)
    {
        mode_enter_redflash();
    }
    else if (g_mode == MODE_REDFLASH)
    {
        mode_enter_off();
    }
}

void dim_step(void)
{
    if (g_dim_up)
    {
        if (g_bright < 100)
        {
            g_bright++;
        }
    }
    else
    {
        if (g_bright > DIM_MIN)
        {
            g_bright--;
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
        if (g_mode == MODE_W4200 || g_mode == MODE_W2700 || g_mode == MODE_RGB)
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

void mode_rgb_task(void)
{
    if (g_rgb_lock)
    {
        return;
    }
    g_rgb_ms++;
    if (g_rgb_ms >= RGB_COLOR_MS)
    {
        g_rgb_ms = 0;
        g_rgb_seg++;
        if (g_rgb_seg >= 6)
        {
            g_rgb_seg = 0;
        }
        lamp_rgb_update();
    }
}

void mode_redflash_task(void)
{
    g_red_ms++;
    if (g_red_ms >= RED_HALF_MS)
    {
        g_red_ms = 0;
        g_red_on = !g_red_on;
        if (g_red_on)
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
    g_timer_ms++;
    if (g_timer_ms >= 1000)
    {
        g_timer_ms = 0;
        if (g_timer_sec)
        {
            g_timer_sec--;
        }
        if (g_timer_sec == 0)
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
        g_lvd_cnt = 0;
        return 0;
    }
    if (LVD_IS_LOW())
    {
        if (g_lvd_cnt < LVD_FILTER_MS)
        {
            g_lvd_cnt++;
        }
        if (g_lvd_cnt >= LVD_FILTER_MS)
        {
            g_lvd_cnt = 0;
            return 1;
        }
    }
    else
    {
        g_lvd_cnt = 0;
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
            g_mode = MODE_LOWBAT;
            lamp_all_off();
            return;
        }

        if (g_mode == MODE_RGB)
        {
            mode_rgb_task();
        }
        else if (g_mode == MODE_REDFLASH)
        {
            mode_redflash_task();
        }
        else if (g_mode == MODE_W2700)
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
            blink_white3();
            g_mode = MODE_OFF;
            return 1;
        }
        bsp_sleep_p5(0x0C);         // P52 按键 + P53 充电器
        if (VBUS_PLUGGED())
        {
            blink_white3();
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
                    blink_white3();
                    g_mode = MODE_OFF;
                    return 1;
                }
                ev = key_scan_1ms();
                if (ev == KEY_EVT_LONG)
                {
                    blink_white3();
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
                    blink_red3();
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
void mode_lowbat_process(void)
{
    unsigned char i;

    lamp_all_off();
    for (i = 0; i < LOWBAT_CNT; i++)
    {
        if (VBUS_PLUGGED())
        {
            return;
        }
        LAMP_RED_ON();
        bsp_wait_ms(LOWBAT_HALF_MS);
        LAMP_RED_OFF();
        if (VBUS_PLUGGED())
        {
            return;
        }
        bsp_wait_ms(LOWBAT_HALF_MS);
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
        g_ms++;
    }

    POP(_A_BUFF, _R3_BUFF);
}

#endif   // MXSH_CL03_SHARED_IMPL
