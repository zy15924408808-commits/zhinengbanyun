/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "app_tasks.h"
#include "log.h"
#include "app_imu.h"
#include "app_config.h"
#include "app_status.h"
#include "app_ui.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for TaskControl */
osThreadId_t TaskControlHandle;
const osThreadAttr_t TaskControl_attributes = {
  .name = "TaskControl",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for UITask */
osThreadId_t UITaskHandle;
const osThreadAttr_t UITask_attributes = {
  .name = "UITask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Definitions for MotorRxTask */


/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartControl(void *argument);
void StartSensor(void *argument);
void StartUI(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
    Board_Init();
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of TaskControl */
  TaskControlHandle = osThreadNew(StartControl, NULL, &TaskControl_attributes);

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensor, NULL, &SensorTask_attributes);

  /* creation of UITask */
  UITaskHandle = osThreadNew(StartUI, NULL, &UITask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  App_RTOS_Init();
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}
/* USER CODE BEGIN Header_StartControl */
/**
* @brief Function implementing the TaskControl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControl */
void StartControl(void *argument)
{
  /* USER CODE BEGIN StartControl */
  App_ControlTask(argument);
  /* USER CODE END StartControl */
}

/* USER CODE BEGIN Header_StartSensor */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensor */
void StartSensor(void *argument)
{
  /* USER CODE BEGIN StartSensor */
  float qi;
  float qj;
  float qk;
  float qreal;
  float yaw_deg;
  uint32_t read_start;
  uint32_t read_ms;
  BSP_BNO080_EnableGameRotationVector(imu, IMU_REPORT_INTERVAL_MS);
  /* Infinite loop */
  for(;;)
  {
    read_ms = 0U;
    read_start = osKernelGetTickCount();
      if(BSP_BNO080_DataAvailable(imu))
      {
        /* 读包耗时：1ms分辨率；被高优先级任务打断时会偏大，只能当上限 */
        read_ms = osKernelGetTickCount() - read_start;
        BSP_BNO080_GetQuaternion(imu, &qi, &qj, &qk, &qreal);
#if APP_LOG_IMU
        /* BNO080输出的姿态四元数 */
        Log_Printf("Quaternion: i=%.3f j=%.3f k=%.3f real=%.3f\r\n",
                   qi, qj, qk, qreal);
#endif
        if(BSP_BNO080_GetYaw(imu, &yaw_deg))
        {
          /* 发布给控制任务，里程计用它做航向 */
          App_Imu_PublishYawDeg(yaw_deg);
#if APP_LOG_IMU
          /* 四元数计算出的航向角 */
          Log_Printf("Yaw: %.2f deg\r\n", yaw_deg);
#endif
        }
        else
        {
          /* 四元数无效 */
          Log_Printf("Yaw invalid\r\n");
        }
      }
      App_Imu_LogStats(imu, read_ms);
      osDelay(IMU_POLL_PERIOD_MS);
  }
  /* USER CODE END StartSensor */
}

/* USER CODE BEGIN Header_StartUI */
/**
* @brief Function implementing the UITask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUI */
void StartUI(void *argument)
{
  /* USER CODE BEGIN StartUI */
  App_OdomReport_t report;
  uint32_t seq;
  uint32_t last_seq = 0xFFFFFFFFU;  /* 保证上电后第一次一定会画 */
  uint8_t ticks = 0U;

  for(;;)
  {
      /* 只有控制任务发布了新结果才重画，避免无谓地占用 SPI */
      seq = App_Status_GetOdom(&report);
      if(seq != last_seq)
      {
          App_Ui_DrawOdom(oled, &report);
          if(BSP_OLED_Update(oled) != HAL_OK)
          {
              /* 刷新OLED屏幕失败 */
              Log_Printf("OLED update FAIL\r\n");
          }
          last_seq = seq;
      }

      /* 心跳灯：每 1 秒翻转一次，灯不闪说明 UI 任务卡住了 */
      if(++ticks >= 5U)
      {
          BSP_LED_Toggle(led1);
          ticks = 0U;
      }
      osDelay(200);
  }
  /* USER CODE END StartUI */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* 在接收中断中执行：复制数据并入队 */

/* USER CODE END Application */

