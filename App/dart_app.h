#ifndef DART_APP_H
#define DART_APP_H

/* 应用层最外层接口：初始化模块，并在主循环中按固定顺序调度。 */
/* 这里负责把模块串起来，不实现传感器驱动或飞行算法细节。 */
void DartApp_Init(void);
/* 主循环每次调用一次；各子模块根据自己的时间戳决定是否需要工作。 */
void DartApp_RunOnce(void);
/* 致命错误入口：请求停止输出，并继续保留关机按键服务。 */
void DartApp_Fatal(void);

#endif
