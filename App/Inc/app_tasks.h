#ifndef APP_TASKS_H
#define APP_TASKS_H

/* 初始化应用层所需的公共服务及各功能模块 */
void App_Init(void);

/* 控制任务的业务入口 */
void App_ControlTask(void *argument);


#endif /* APP_TASKS_H */
