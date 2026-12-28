//====================================================================//
// 项目：MXSH-CL03（伸缩露营灯增加灯板）
// 主控：XC8P8508（SOP14，OTP 2K×14bit ROM，IRC 8MHz/4 Clocks，Fcpu=2MHz）
// 版本：0.0.4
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
//          把原 main() 里依赖 1ms 中断的 file_wait_ms(10) 移入 file_init()，
//          改为 10×1ms 的 TCC 轮询等 LVD 稳定，进 main 前不依赖中断；
//          功能/时序/参数不变
//
// 需求依据：01-requirment/需求表 - 20261224.xlsx
// 原理图  ：02-schematic/JX-XR-MXSH–CL03V1.pdf
// 规格书  ：04-data/XC8P8508-V1.3.pdf
//====================================================================//
// 一、引脚定义（按原理图逐脚核对）
//   1 脚 P52 ← SW1 轻触按键（另一端 GND，内部上拉，按下=低）
//   2 脚 P53 ← VBUS 检测（R7 51K 到 VBUS / R8 100K 到 GND，插充电器=高）
//   3 脚 P54 ← U3 霍尔开关 40113 输出（低=打开/亮灯，高=磁铁/全灭）
//   4 脚 P57 → 悬空（配置为输出低，避免浮空）
//   5 脚 GND
//   6 脚 P60 → PWM2 / RGB 绿阴极（经 R13 3.3R，低电平亮）
//   7 脚 P61 → PWM1 / RGB 红阴极（经 R11 10R，低电平亮）
//   8 脚 P66 → PWM3 / RGB 蓝阴极（经 R12 5.1R，低电平亮）
//   9 脚 P67 → ZS 定时指示灯阳极（经 R10 1K 到 GND，高电平亮）
//  10 脚 VDD = VBAT（无外部晶振，P55/P56 配置输出低）
//  11 脚 P55（OSCO，悬空，IRC 模式作 GP 输出低）
//  12 脚 P56（OSCI，悬空，IRC 模式作 GP 输出低）
//  13 脚 P50 → IPWM2 映射 P50 → R16 1K → Q1(SI2302) 栅极 → W1~W6 4200K
//  14 脚 P51 → IPWM1 映射 P51 → R20 1K → Q2(SI2302) 栅极 → Y1~Y6 2700K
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
//   上电(P54 低)：在 file_init() 内用 TCC 轮询等 LVD 稳定约 10ms（不依赖
//        中断/TCIF）；未插充电器且 VDD<2.9V -> 不亮灯，
//        直接进低电保护(红灯闪3s后关机SLEEP，仅充电器可唤醒)，
//        低电状态下优先于霍尔处理；否则默认常亮档 4200K 100%，ZS 灭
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
// 三、烧录选项（XJIDE，8508 OPTION 字，已按 XC8P8508.XML 逐项解码）
//   1FE8 3F77 08FF 2AFF 3FFF 3FFF 3FFC FFFF
//   封装14/16/18/20PIN、WDT禁止、加密禁止、Clocks=4、IRC 8M、倍频禁止、
//   LVR=2.4V、复位18ms、P57=GPIO无上拉、P5/P6 独立唤醒、
//   上下拉软件可控、查表2K、RTC禁止、多源同时唤醒、四级驱动增强、
//   IRC LDO、POWER HIGH、VDD 内部5V
//====================================================================//
// 四、时基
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
#define VERSION    "0.0.4"

//==================== 引脚宏 ====================//
#define PIN_KEY_MASK     0x04       // P52
#define PIN_VBUS_MASK    0x08       // P53
#define PIN_HALL_MASK    0x10       // P54
#define KEY_DOWN()       ((PORT5 & PIN_KEY_MASK) == 0)
#define VBUS_PLUGGED()   ((PORT5 & PIN_VBUS_MASK) != 0)
#define HALL_HIGH()      ((PORT5 & PIN_HALL_MASK) != 0)

//==================== 状态定义 ====================//
#define ST_OFF           0          // OFF 档（SLEEP 待机）
#define ST_W4200         1          // 常亮档 4200K
#define ST_W2700         2          // 定时档 2700K + 30min + ZS
#define ST_RGB           3          // 彩灯档 RGB 自动变色/锁色
#define ST_REDFLASH      4          // 红光慢闪档
#define ST_LOWBAT        5          // 低电保护/关机休眠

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

//==================== 全局变量（全部显式赋初值，不做整片清 RAM）====================//
volatile unsigned char g_ms;        // 1ms 节拍（TCC ISR 递增）
unsigned char g_state;
unsigned char g_bright;             // 当前档亮度 30~100（DIM_MIN~100）
unsigned char g_dim_up;             // 下次长按调光方向 0=降 1=升
unsigned char g_lvd_cnt;            // LVD 低电滤波计数(ms)

// 按键状态机
unsigned char g_kstate;             // 去抖后的引脚状态 0=松 1=按
unsigned char g_kpress;             // 本次按下是否有效
unsigned char g_kdb;                // 去抖计数
unsigned char g_ksecond;            // 本次按下属于双击的第二下
unsigned char g_kplong;             // 本次按下已判长按
unsigned char g_kdim;               // 正在调光
unsigned char g_kdimdone;           // 本次按下已开始过调光
unsigned char g_kdim_ms;            // 调光步进计时
unsigned int  g_khold;              // 按下持续时间(ms)
unsigned int  g_kwait;              // 单击等待(ms)，用于双击判定

// RGB 自动变色（哈瑞宝顺序：红->绿->橙->黄->蓝->粉，无 Off）
unsigned char g_rgb_seg;            // 颜色序号 0红 1绿 2橙 3黄 4蓝 5粉
unsigned int  g_rgb_ms;             // 当前颜色保持计时(ms)，16 位避免 >255 常数比较恒假
unsigned char g_rgb_lock;           // 1=锁定颜色

// 红光慢闪（半周期 500ms，必须用 16 位，8 位比较 500 会被编译器判恒假）
unsigned int  g_red_ms;
unsigned char g_red_on;

// 30min 定时
unsigned int  g_timer_sec;
unsigned int  g_timer_ms;

// PWM 动态写 IOC 寄存器临时量（IOCP_W1 内联汇编引用全局符号）
volatile unsigned char g_ph;
volatile unsigned char g_pl;

//==================== 函数声明 ====================//
void file_init(void);
void file_tick_wait(void);
void file_wait_ms(unsigned int ms);
void file_all_off(void);
void file_pwm_duty(unsigned char ch, unsigned int pdc);
unsigned int file_bright_pdc(unsigned char b);
unsigned int file_rgb_pdc(unsigned char w);
void file_apply_bright(void);
void file_rgb_update(void);
void file_key_reset(void);
void file_enter_4200(void);
void file_enter_2700(void);
void file_enter_rgb(void);
void file_enter_redflash(void);
void file_single_action(void);
void file_key_task(void);
void file_lvd_task(void);
void file_rgb_task(void);
void file_red_task(void);
void file_timer_task(void);
void file_run_active(void);
void file_sleep_p5(unsigned char mask);
unsigned char file_hold_3s(void);
void file_blink_red3(void);
void file_blink_white3(void);
void file_lowbat_protect(void);
unsigned char file_user_sleep(void);
void file_hall_off(void);
void file_off_standby(void);

//====================================================================//
// 主程序
//====================================================================//
void main(void)
{
    file_init();

    // 上电先检测 2.9V（R-20）：LVD 输出稳定等待已在 file_init() 内用 TCC
    // 轮询完成，上电路径不依赖中断；未插充电器且 VDD<2.9V 时不先亮灯，
    // 直接走低电保护（红灯闪 3s 后关机 SLEEP）
    if (!VBUS_PLUGGED() && (LVDCON & 0x40))
    {
        g_state = ST_LOWBAT;
    }
    else
    {
        g_state = ST_W4200;
        if (!HALL_HIGH())
        {
            file_enter_4200();
        }
    }

    while (1)
    {
        // 低电优先：上电低电/运行中低电均先做完保护再回到默认档
        if (g_state == ST_LOWBAT)
        {
            file_lowbat_protect();      // 红灯闪 3s + 关机休眠，等充电器唤醒
            file_enter_4200();          // 充电激活后默认常亮档
            continue;
        }

        // 霍尔高电平：总开关关闭，全灭并等待霍尔回到低电平
        if (HALL_HIGH())
        {
            file_hall_off();
            file_enter_4200();
            continue;
        }

        if (g_state >= ST_W4200 && g_state <= ST_REDFLASH)
        {
            file_run_active();          // 活动档位：1ms 节拍处理按键/定时/变色
        }
        else if (g_state == ST_OFF)
        {
            file_off_standby();         // OFF 档：SLEEP 等按键/霍尔
            file_enter_4200();          // 短按或霍尔重新打开后默认常亮档
        }
    }
}

//====================================================================//
// 初始化：方向/上下拉/驱动增强/PWM/LVD/1ms 时基
//====================================================================//
void file_init(void)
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
    g_state = ST_W4200;
    g_bright = 100;
    g_dim_up = 0;
    g_lvd_cnt = 0;
    g_kstate = 0;
    g_kpress = 0;
    g_kdb = 0;
    g_ksecond = 0;
    g_kplong = 0;
    g_kdim = 0;
    g_kdimdone = 0;
    g_kdim_ms = 0;
    g_khold = 0;
    g_kwait = 0;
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

//====================================================================//
// 等待 1ms 节拍（主循环与阻塞式闪灯/计时共用）
//====================================================================//
void file_tick_wait(void)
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

void file_wait_ms(unsigned int ms)
{
    while (ms)
    {
        file_tick_wait();
        ms--;
    }
}

//====================================================================//
// PWM 占空比动态写入（IOCP_W 只支持数字字面量，动态值走 IOCP_W1）
//   pdc 范围 1~1001：PRDCH 高 4 位固定 PRD 高位=3，低 4 位=PDC 高 4 位
//====================================================================//
void file_pwm_duty(unsigned char ch, unsigned int pdc)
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

unsigned int file_bright_pdc(unsigned char b)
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

unsigned int file_rgb_pdc(unsigned char w)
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
    return file_bright_pdc(s);
}

//====================================================================//
// 全灭：关 PWM、占空比回“灭”、所有输出脚置安全电平
//====================================================================//
void file_all_off(void)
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

//====================================================================//
// 当前档位亮度生效
//====================================================================//
void file_apply_bright(void)
{
    if (g_state == ST_W4200)
    {
        file_pwm_duty(2, file_bright_pdc(g_bright));
    }
    else if (g_state == ST_W2700)
    {
        file_pwm_duty(1, file_bright_pdc(g_bright));
    }
    else if (g_state == ST_RGB)
    {
        file_rgb_update();
    }
}

//====================================================================//
// RGB 自动变色（按哈瑞宝顺序，无 Off）：
//   红 -> 绿 -> 橙 -> 黄 -> 蓝 -> 粉 -> 红，每色约 1s
//   橙 = 红全亮+绿半亮；粉 = 红全亮+蓝全亮（与哈瑞宝配色一致）
//====================================================================//
void file_rgb_update(void)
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
    file_pwm_duty(1, file_rgb_pdc(r));   // 红 P61/PWM1
    file_pwm_duty(2, file_rgb_pdc(g));   // 绿 P60/PWM2
    file_pwm_duty(3, file_rgb_pdc(b));   // 蓝 P66/PWM3
}

void file_rgb_task(void)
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
        file_rgb_update();
    }
}

void file_red_task(void)
{
    g_red_ms++;
    if (g_red_ms >= RED_HALF_MS)
    {
        g_red_ms = 0;
        g_red_on = !g_red_on;
        if (g_red_on)
        {
            PORT6 = 0x41;   // P61 低=红亮
        }
        else
        {
            PORT6 = 0x43;   // P61 高=红灭
        }
    }
}

void file_timer_task(void)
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
            g_state = ST_OFF;       // 30min 到，关灯进 OFF 档
            file_all_off();
        }
    }
}

//====================================================================//
// 按键状态机复位（进入新档/唤醒后调用，当前按住的键需先松开才生效）
//====================================================================//
void file_key_reset(void)
{
    g_kstate = KEY_DOWN() ? 1 : 0;
    g_kpress = 0;
    g_kdb = 0;
    g_ksecond = 0;
    g_kplong = 0;
    g_khold = 0;
    g_kwait = 0;
    g_kdim = 0;
    g_kdimdone = 0;
    g_kdim_ms = 0;
}

//====================================================================//
// 各档位进入
//====================================================================//
void file_enter_4200(void)
{
    g_state = ST_W4200;
    g_bright = 100;
    g_dim_up = 0;
    g_lvd_cnt = 0;
    file_key_reset();
    file_all_off();
    file_pwm_duty(2, file_bright_pdc(100));
    PWM1CON = 0xA0;         // P61/PWM1 恒高灭
    PWM2CON = 0xE0;         // PWM2 + IPWM2 -> P50 4200K
    PWM3CON = 0xA0;         // P66/PWM3 恒高灭
    IOCP_W(P6CR, 0x01);     // P60 设输入，避免 PWM2 把 RGB 绿带亮
}

void file_enter_2700(void)
{
    g_state = ST_W2700;
    g_bright = 100;
    g_dim_up = 0;
    g_lvd_cnt = 0;
    g_timer_sec = TIMER_30MIN_SEC;
    g_timer_ms = 0;
    file_key_reset();
    file_all_off();
    file_pwm_duty(1, file_bright_pdc(100));
    PORT6 = 0xC3;           // P67(ZS) 高亮；RGB 脚高灭
    IOCP_W(P6CR, 0x02);     // P61 设输入，避免 PWM1 把 RGB 红带亮
    PWM1CON = 0xE0;         // PWM1 + IPWM1 -> P51 2700K
    PWM2CON = 0xA0;         // P60 恒高灭
    PWM3CON = 0xA0;
}

void file_enter_rgb(void)
{
    g_state = ST_RGB;
    g_bright = 100;
    g_dim_up = 0;
    g_lvd_cnt = 0;
    g_rgb_seg = 0;
    g_rgb_ms = 0;
    g_rgb_lock = 0;
    file_key_reset();
    file_all_off();
    PWM1CON = 0xA0;         // 仅 PWM1/PWM2/PWM3 输出，不启用 IPWM
    PWM2CON = 0xA0;
    PWM3CON = 0xA0;
    file_rgb_update();      // 初始红色 100%
}

void file_enter_redflash(void)
{
    g_state = ST_REDFLASH;
    g_bright = 100;
    g_lvd_cnt = 0;
    g_red_ms = 0;
    g_red_on = 1;
    file_key_reset();
    file_all_off();
    PORT6 = 0x41;           // P61 低=红亮
}

//====================================================================//
// 单击动作：常亮 -> 定时 -> 彩灯 -> 红光慢闪 -> OFF -> (OFF 档按键)->常亮
//====================================================================//
void file_single_action(void)
{
    if (g_state == ST_W4200)
    {
        file_enter_2700();
    }
    else if (g_state == ST_W2700)
    {
        file_enter_rgb();
    }
    else if (g_state == ST_RGB)
    {
        file_enter_redflash();
    }
    else if (g_state == ST_REDFLASH)
    {
        g_state = ST_OFF;
        file_all_off();
    }
}

//====================================================================//
// 活动档位按键任务（每 1ms 调用一次）
//====================================================================//
void file_key_task(void)
{
    unsigned char raw;
    raw = KEY_DOWN() ? 1 : 0;

    if (raw != g_kstate)
    {
        g_kdb++;
        if (g_kdb >= KEY_DB_MS)
        {
            g_kdb = 0;
            g_kstate = raw;
            if (raw)
            {
                // 按下沿
                g_kpress = 1;
                if (g_kwait)
                {
                    g_kwait = 0;        // 在双击窗口内按下：取消单击，判为双击第二下
                    g_ksecond = 1;
                }
                else
                {
                    g_ksecond = 0;
                }
                g_khold = 0;
                g_kplong = 0;
                g_kdim = 0;
                g_kdimdone = 0;
            }
            else
            {
                // 释放沿
                if (g_kpress)
                {
                    g_kpress = 0;
                    g_kdim = 0;
                    if (g_ksecond)
                    {
                        g_ksecond = 0;
                        if (!g_kplong && g_state == ST_RGB)
                        {
                            g_rgb_lock = !g_rgb_lock;   // 双击锁色/解锁
                        }
                    }
                    else if (!g_kplong)
                    {
                        g_kwait = KEY_DOUBLE_MS;    // 等待 300ms 判单击
                    }
                    if (g_kdimdone)
                    {
                        g_kdimdone = 0;
                        g_dim_up = !g_dim_up;       // 每次调光后反向
                    }
                    g_kplong = 0;
                }
            }
        }
    }
    else
    {
        g_kdb = 0;
    }

    if (g_kpress)
    {
        if (g_khold < 60000)
        {
            g_khold++;
        }
        if (g_khold == KEY_DIM_MS)
        {
            g_kplong = 1;
            if (g_state == ST_W4200 || g_state == ST_W2700 || g_state == ST_RGB)
            {
                g_kdim = 1;
                g_kdimdone = 1;
                g_kdim_ms = 0;
            }
        }
        if (g_kdim)
        {
            g_kdim_ms++;
            if (g_kdim_ms >= DIM_STEP_MS)
            {
                g_kdim_ms = 0;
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
                file_apply_bright();
            }
        }
    }

    if (g_kwait)
    {
        g_kwait--;
        if (g_kwait == 0)
        {
            file_single_action();
        }
    }
}

//====================================================================//
// 低电压检测任务：未插充电器且 LVD 2.9V 连续低 200ms 触发
//====================================================================//
void file_lvd_task(void)
{
    if (VBUS_PLUGGED())
    {
        g_lvd_cnt = 0;
        return;
    }
    if (LVDCON & 0x40)
    {
        if (g_lvd_cnt < LVD_FILTER_MS)
        {
            g_lvd_cnt++;
        }
        if (g_lvd_cnt >= LVD_FILTER_MS)
        {
            g_lvd_cnt = 0;
            g_state = ST_LOWBAT;
        }
    }
    else
    {
        g_lvd_cnt = 0;
    }
}

//====================================================================//
// 活动档位主循环（1ms 节拍，返回到主循环时可能切到 OFF/LOWBAT/霍尔）
//====================================================================//
void file_run_active(void)
{
    while (g_state >= ST_W4200 && g_state <= ST_REDFLASH)
    {
        file_tick_wait();

        if (HALL_HIGH())
        {
            file_all_off();
            return;
        }

        file_key_task();
        if (g_state < ST_W4200 || g_state > ST_REDFLASH)
        {
            return;
        }

        file_lvd_task();
        if (g_state == ST_LOWBAT)
        {
            file_all_off();
            return;
        }

        if (g_state == ST_RGB)
        {
            file_rgb_task();
        }
        else if (g_state == ST_REDFLASH)
        {
            file_red_task();
        }
        else if (g_state == ST_W2700)
        {
            file_timer_task();
        }
    }
}

//====================================================================//
// SLEEP 睡眠等待（端口变化唤醒，查询方式，DI 不进中断向量）
//   mask：P5ICECR 使能位，bit2=P52 key，bit3=P53 VBUS，bit4=P54 hall
//====================================================================//
void file_sleep_p5(unsigned char mask)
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
// 检测按键长按：0=短按释放 1=按满 3s 2=毛刺/霍尔中断
//====================================================================//
unsigned char file_hold_3s(void)
{
    unsigned char i;
    unsigned int t;

    // 前 10ms 去抖：必须持续按下
    for (i = 0; i < 10; i++)
    {
        file_tick_wait();
        if (HALL_HIGH())
        {
            return 2;
        }
        if (!KEY_DOWN())
        {
            return 2;
        }
    }

    t = 10;
    while (t < KEY_SLEEP_MS && KEY_DOWN())
    {
        if (HALL_HIGH())
        {
            return 2;
        }
        file_tick_wait();
        t++;
    }
    if (t >= KEY_SLEEP_MS)
    {
        return 1;
    }
    return 0;
}

//====================================================================//
// 红灯闪 3 次（进入休眠提示）
//====================================================================//
void file_blink_red3(void)
{
    unsigned char i;
    file_all_off();
    for (i = 0; i < 3; i++)
    {
        PORT6 = 0x41;
        file_wait_ms(BLINK_HALF_MS);
        PORT6 = 0x43;
        file_wait_ms(BLINK_HALF_MS);
    }
}

//====================================================================//
// 4200K 暖白闪 3 次（退出休眠提示）
//====================================================================//
void file_blink_white3(void)
{
    unsigned char i;
    for (i = 0; i < 3; i++)
    {
        file_all_off();
        file_pwm_duty(2, 1);
        PWM1CON = 0xA0;
        PWM2CON = 0xE0;
        PWM3CON = 0xA0;
        IOCP_W(P6CR, 0x01);
        file_wait_ms(BLINK_HALF_MS);
        file_all_off();
        file_wait_ms(BLINK_HALF_MS);
    }
}

//====================================================================//
// 低电保护：红灯闪 3s（250ms 亮/250ms 灭 ×6）后关机休眠
//   期间插充电器立即取消；关机后仅 P53 充电器唤醒
//====================================================================//
void file_lowbat_protect(void)
{
    unsigned char i;
    file_all_off();
    for (i = 0; i < LOWBAT_CNT; i++)
    {
        if (VBUS_PLUGGED())
        {
            return;
        }
        PORT6 = 0x41;
        file_wait_ms(LOWBAT_HALF_MS);
        PORT6 = 0x43;
        if (VBUS_PLUGGED())
        {
            return;
        }
        file_wait_ms(LOWBAT_HALF_MS);
    }
    file_all_off();

    while (1)
    {
        file_sleep_p5(0x08);        // 仅 P53 充电器插入可唤醒
        if (VBUS_PLUGGED())
        {
            return;
        }
    }
}

//====================================================================//
// 用户休眠：SLEEP 等 P52 长按 3s 或 P53 充电器
//   返回值：0 = 长按3s 退出 -> 进默认常亮档
//           1 = 插 USB 激活 -> 回 OFF 档待机（不直接常亮）
//   长按3s -> 4200K闪3次 -> 返回0；
//   插充电器 -> 4200K闪3次 -> 返回1（之后短按/霍尔打开才默认4200K）
//====================================================================//
unsigned char file_user_sleep(void)
{
    unsigned char r;
    file_all_off();
    while (1)
    {
        file_sleep_p5(0x0C);        // P52 按键 + P53 充电器
        if (VBUS_PLUGGED())
        {
            file_blink_white3();    // USB 激活：4200K 闪 3 次
            g_state = ST_OFF;
            return 1;               // 回 OFF 档待机
        }
        if (KEY_DOWN())
        {
            r = file_hold_3s();
            if (r == 1)
            {
                file_blink_white3();
                return 0;           // 长按 3s 退出 -> 默认常亮档
            }
        }
    }
}

//====================================================================//
// 霍尔高电平灭灯待机：SLEEP 等 P54 回到低电平
//====================================================================//
void file_hall_off(void)
{
    file_all_off();
    while (HALL_HIGH())
    {
        file_sleep_p5(0x10);        // 仅 P54 霍尔变化唤醒
    }
}

//====================================================================//
// OFF 档待机：SLEEP 等 P52 按键 / P54 霍尔
//   短按(<3s)：退出，进默认常亮档
//   长按(>=3s)：红灯闪3次 -> 用户休眠
//        - 长按3s 退出休眠 -> 进默认常亮档
//        - 插 USB 激活(4200K闪3次) -> 仍留 OFF 档待机（不直接亮灯）
//   霍尔变为高：全灭等待霍尔回低 -> 再进默认常亮档
//====================================================================//
void file_off_standby(void)
{
    unsigned char r;
    file_all_off();
    while (1)
    {
        if (HALL_HIGH())
        {
            file_hall_off();
            return;
        }
        file_sleep_p5(0x14);        // P52 按键 + P54 霍尔
        if (HALL_HIGH())
        {
            continue;
        }
        if (KEY_DOWN())
        {
            r = file_hold_3s();
            if (r == 2)
            {
                continue;
            }
            if (r == 1)
            {
                file_blink_red3();
                if (file_user_sleep() == 1)
                {
                    continue;       // USB 激活：4200K闪3次后回 OFF 档待机
                }
                return;             // 长按3s 退出：进默认常亮档
            }
            return;                 // 短按 -> 常亮 4200K
        }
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
