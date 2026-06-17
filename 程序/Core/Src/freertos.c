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
#include "app.h"
#include "oled.h"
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

/* USER CODE BEGIN Variables */
osThreadId_t rosTaskHandle;
osThreadId_t motorTaskHandle;
osThreadId_t safetyTaskHandle;
osThreadId_t displayTaskHandle;

static uint8_t Low_PowerMode = 0;
static uint8_t last_estop = 0;

const osThreadAttr_t rosTask_attributes = {
  .name = "rosTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

const osThreadAttr_t motorTask_attributes = {
  .name = "motorTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

const osThreadAttr_t safetyTask_attributes = {
  .name = "safetyTask",
  .stack_size = 64 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

const osThreadAttr_t displayTask_attributes = {
  .name = "displayTask",
  .stack_size = 64 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartROSTask(void *argument);
void StartMotorTask(void *argument);
void StartSafetyTask(void *argument);
void StartDisplayTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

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

  /* USER CODE BEGIN RTOS_THREADS */
  rosTaskHandle = osThreadNew(StartROSTask, NULL, &rosTask_attributes);
  motorTaskHandle = osThreadNew(StartMotorTask, NULL, &motorTask_attributes);
  safetyTaskHandle = osThreadNew(StartSafetyTask, NULL, &safetyTask_attributes);
  displayTaskHandle = osThreadNew(StartDisplayTask, NULL, &displayTask_attributes);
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

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

void StartROSTask(void *argument)
{
    for (;;)
    {
        ROS_Parse_Frame();
        ROS_Watchdog_Check();
        if (!emergency_stop)
            Motor_SetRPM(motor_left_rpm, motor_right_rpm);
        ROS_Send_All();
        osDelay(50);
    }
}

void StartMotorTask(void *argument)
{
    Motor_Init();
    for (;;)
    {
        osDelay(1000);
    }
}



void StartSafetyTask(void *argument)
{
    for (;;)
    {
        EmergencyStop_Check();

        if (emergency_stop && !last_estop)
        {
            estop_beep_flag = 1;
            Motor_Disable();
            show_motor_state = 1;
        }
        if (!emergency_stop && last_estop)
        {
            Motor_ReEnable();
            show_motor_state = 0;
        }
        last_estop = emergency_stop;

        battery_voltage = Battery_ReadVoltage();
        if (battery_voltage < MIN_BATTERY_VOLTAGE && battery_voltage > 5.0f)
        {
            if (Low_PowerMode == 0)
            {
                beep_flag = 1;
                Low_PowerMode = 1;
            }
            Motor_Disable();
        }
        else
        {
            Low_PowerMode = 0;
        }

        Buzzer_Process();
        osDelay(100);
    }
}

void StartDisplayTask(void *argument)
{
    for (;;)
    {
        OLED_ClearGRAM();

        // Line 1 (y=0): Car model + Charging current
        OLED_ShowString(0, 0, (uint8_t*)"HEF_V3");
        OLED_ShowString(55, 0, (uint8_t*)"Cur:");
        OLED_ShowString(87, 0, (uint8_t*)"ERR");
        OLED_ShowChar(120, 0, 'A', 12, 1);

        // Line 2 (y=10): GYRO_Z
        OLED_ShowString(0, 10, (uint8_t*)"GYRO_Z");
        OLED_ShowString(65, 10, (uint8_t*)"ERR");

        // Line 3 (y=20): Motor L target vs encoder
        OLED_ShowString(0, 20, (uint8_t*)"L:");
        oled_showfloat((float)motor_left_rpm, 15, 20, 2, 2);
        oled_showfloat((float)encoder_left / 10.0f, 75, 20, 2, 2);

        // Line 4 (y=30): Motor R target vs encoder
        OLED_ShowString(0, 30, (uint8_t*)"R:");
        oled_showfloat((float)motor_right_rpm, 15, 30, 2, 2);
        oled_showfloat((float)encoder_right / 10.0f, 75, 30, 2, 2);

        // Line 5 (y=40): RPM left vs right
        OLED_ShowString(0, 40, (uint8_t*)"RPM");
        oled_showfloat((float)encoder_left / 10.0f, 30, 40, 2, 2);
        oled_showfloat((float)encoder_right / 10.0f, 80, 40, 2, 2);

        // Line 6 (y=50): Control mode + Enable + Battery voltage
        OLED_ShowString(0, 50, (uint8_t*)"ROS");
        if (emergency_stop)
            OLED_ShowString(45, 50, (uint8_t*)"OFF");
        else
            OLED_ShowString(45, 50, (uint8_t*)" ON");
        oled_showfloat(battery_voltage, 75, 50, 2, 2);
        OLED_ShowChar(120, 50, 'V', 12, 1);

        OLED_Refresh_Gram();
        osDelay(100);
    }
}

/* USER CODE END Application */

