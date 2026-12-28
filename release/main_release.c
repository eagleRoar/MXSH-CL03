//====================================================================//
// 编译变体：release（正式板用）
//
// 本文件只是薄包装，真正的程序全在 ..\MXSH-CL03.c，不要在这里写逻辑。
//   release 与 debug 共用同一时基（8508 内部 IRC，Fcpu=2MHz；TCC 1:8 + 1ms
//   中断）；板上无晶振，不使能 RTC/LXT，烧录选项见 01-readme.txt。
// 输出：release\MXSH-CL03_release.xbin / .hex
//====================================================================//
#define DEBUG                   0
#define MXSH_CL03_SHARED_IMPL       1   // 允许 ../MXSH-CL03.c 的内容真正参与编译
#include "../MXSH-CL03.c"
