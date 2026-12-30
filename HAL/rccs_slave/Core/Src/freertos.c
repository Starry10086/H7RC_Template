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
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app/rtos_entry.h"
#include "cmsis_os2.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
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
osThreadId_t sensorTaskHandle;
uint32_t sensorTaskBuffer[ 1536 ];
osStaticThreadDef_t sensorTaskControlBlock;
const osThreadAttr_t sensorTask_attributes = {
  .name = "sensorTask",
  .cb_mem = &sensorTaskControlBlock,
  .cb_size = sizeof(sensorTaskControlBlock),
  .stack_mem = &sensorTaskBuffer[0],
  .stack_size = sizeof(sensorTaskBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};

osThreadId_t laserTaskHandle;
uint32_t laserTaskBuffer[ 512 ];
osStaticThreadDef_t laserTaskControlBlock;
const osThreadAttr_t laserTask_attributes = {
  .name = "laserTask",
  .cb_mem = &laserTaskControlBlock,
  .cb_size = sizeof(laserTaskControlBlock),
  .stack_mem = &laserTaskBuffer[0],
  .stack_size = sizeof(laserTaskBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};

osThreadId_t linkTaskHandle;
uint32_t linkTaskBuffer[ 3072 ];
osStaticThreadDef_t linkTaskControlBlock;
const osThreadAttr_t linkTask_attributes = {
  .name = "linkTask",
  .cb_mem = &linkTaskControlBlock,
  .cb_size = sizeof(linkTaskControlBlock),
  .stack_mem = &linkTaskBuffer[0],
  .stack_size = sizeof(linkTaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal
};

osThreadId_t diagnosticTaskHandle;
uint32_t diagnosticTaskBuffer[ 1024 ];
osStaticThreadDef_t diagnosticTaskControlBlock;
const osThreadAttr_t diagnosticTask_attributes = {
  .name = "diagnostaticTask",
  .cb_mem = &diagnosticTaskControlBlock,
  .cb_size = sizeof(diagnosticTaskControlBlock),
  .stack_mem = &diagnosticTaskBuffer[0],
  .stack_size = sizeof(diagnosticTaskBuffer),
  .priority = (osPriority_t) osPriorityLow
};
/* USER CODE END Variables */
/* Definitions for controlTask */
osThreadId_t controlTaskHandle;
uint32_t controlTaskBuffer[ 2048 ];
osStaticThreadDef_t controlTaskControlBlock;
const osThreadAttr_t controlTask_attributes = {
  .name = "controlTask",
  .cb_mem = &controlTaskControlBlock,
  .cb_size = sizeof(controlTaskControlBlock),
  .stack_mem = &controlTaskBuffer[0],
  .stack_size = sizeof(controlTaskBuffer),
  .priority = (osPriority_t) osPriorityRealtime,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartSensorTask(void *argument);
void StartLaserTask(void *argument);
void StartLinkTask(void *argument);
void StartDiagnosticTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartControlTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 1 */

/* Functions needed when configGENERATE_RUN_TIME_STATS is on */
__weak void configureTimerForRunTimeStats(void)
{

}

__weak unsigned long getRunTimeCounterValue(void)
{
return 0;
}
/* USER CODE END 1 */

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
   taskDISABLE_INTERRUPTS();
   for(;;){
   }
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */

   taskDISABLE_INTERRUPTS();
   while(1){};
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  AppRtos_Init();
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
  /* creation of controlTask */
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  sensorTaskHandle = osThreadNew(StartSensorTask, NULL, &sensorTask_attributes);
  laserTaskHandle = osThreadNew(StartLaserTask, NULL, &laserTask_attributes);
  linkTaskHandle = osThreadNew(StartLinkTask, NULL, &linkTask_attributes);
  diagnosticTaskHandle = osThreadNew(StartDiagnosticTask, NULL, &diagnosticTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartControlTask */
/**
  * @brief  Function implementing the controlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartControlTask */
    AppRtos_ControlTask();
  /* USER CODE END StartControlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void StartSensorTask(void *argument)
{
    AppRtos_SensorTask();
}

void StartLinkTask(void *argument)
{
    AppRtos_LinkTask();
}

void StartDiagnosticTask(void *argument)
{
    AppRtos_DiagnosticTask();
}
void StartLaserTask(void *argument)
{
    AppRtos_LaserTask();
}
/* USER CODE END Application */

