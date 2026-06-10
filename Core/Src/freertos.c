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
#include "mpu6050.h"
#include "GUI.h"
#include "tim.h"
#include "gpio.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
    // PID_Inc pid = {
    //     .Kp = 2.0f,
    //     .Ki = 0.1f,
    //     .Kd = 0.5f,
    //     .setpoint = g_sp
    // };
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float setpoint;
    float integral;
    float err, lerr, perr;
    float output;
} PID_Inc;

typedef struct {
    float Kp, Ki, Kd;
    float setpoint;
    float integral, output;
    float err, last_error;
    float out_max, out_min;
} PID_Pos;

float PID_Inc_Calc(PID_Inc *p, float mv);
float PID_Pos_Calc(PID_Pos *p, float mv);
/* USER CODE END PM */
#define OUT_MAX 2000.0f
#define OUT_MIN 1000.0f
/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for keyTask */
osThreadId_t keyTaskHandle;
const osThreadAttr_t keyTask_attributes = {
  .name = "keyTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for guiTask */
osThreadId_t guiTaskHandle;
const osThreadAttr_t guiTask_attributes = {
  .name = "guiTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/**
  * @brief  设置舵机方向和速度
  * @param  dir : 方向 (-1 反转 / 0 停 / 1 正转)
  * @param  spd : 速度 (0.0 ~ 1.0)
  * @note   TIM1 需配成 Prescaler=167, Period=19999 (1us计数, 20ms周期)，
  *         此时 CCR4 的值即为脉宽微秒数。
  */
void Servo_SetSpeed(int dir, float spd)
{
    float pw = 1500 + dir * spd * 1000;   // 中位1500us，±1000us
    if (pw > 2500) pw = 2500;
    if (pw < 500)  pw = 500;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, (uint16_t)(pw));
    printf("dir:%d, speed:%.1f, pw:%.1f\n", dir, spd, pw);
}

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartKeyTask(void *argument);
void StartGUITask(void *argument);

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

  /* creation of keyTask */
  keyTaskHandle = osThreadNew(StartKeyTask, NULL, &keyTask_attributes);

  /* creation of guiTask */
  guiTaskHandle = osThreadNew(StartGUITask, NULL, &guiTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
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
    float g_sp = 0;
    int dir = 1; float spd = 0;
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 1500);
    
    int mpuok = MPU_init();
    while (!mpuok && osKernelGetTickCount() < 3000)
    {
        osDelay(500);
        mpuok = MPU_init();
    }
    
    PID_Inc pid = {
        .Kp = 2.0f,
        .Ki = 0.1f,
        .Kd = 0.5f,
        .setpoint = g_sp
    };
    uint32_t tick = osKernelGetTickCount();
    uint8_t key_flags = 0;
    uint8_t pid_mode = 0; // 0: 速度控制 / 1: 角度控制
    while (1) {
        key_flags = osThreadFlagsWait(0x0F, osFlagsWaitAny, 0);
        if (key_flags & 0x04) {
          pid_mode = !pid_mode;
          if (pid_mode) {
              printf("Switched to Angle Control Mode\n");
              pid.setpoint = g_sp; // 切换到角度控制时，保持当前设定角度
          }
          else {
              printf("Switched to Speed Control Mode\n");
          }
        }
        if (key_flags & 0x01) { // K1: 正向调速/增加预设角
            if (pid_mode) {
                g_sp += 5.0f; // 角度控制模式：增加预设角度
                if (g_sp > 90.0f) g_sp = 90.0f;
                printf("Increased setpoint angle: %.1f\n", g_sp);
            }
            else {
                dir = 1; spd += 0.1f; // 速度控制模式：增加速度
                if (spd > 1.0f) spd = 1.0f;
                Servo_SetSpeed(dir, spd);
            }
        }
        if (key_flags & 0x08) { // K2: 加速
            if (pid_mode) {
                g_sp -= 5.0f; // 角度控制模式：减少预设角度
                if (g_sp < -90.0f) g_sp = -90.0f;
                printf("Decreased setpoint angle: %.1f\n", g_sp);
            }
            else {
                dir = -1; spd += 0.1f; // 速度控制模式：增加速度
                if (spd > 1.0f) spd = 1.0f;
                Servo_SetSpeed(dir, spd);
            }
        }
        if (mpuok)
        {
            MPU_getdata();                                                // 1 数据读取
            printf("%.1f, %.1f\n", g_sp, fAZ);
        }
        if (pid_mode) {
            float angle = fAZ;
            float out = PID_Inc_Calc(&pid, angle);                            // 2 PID计算输出
            float pw = 1500 + out;
            if (pw > 2000) pw = 2000;
            if (pw < 1000) pw = 1000;
            TIM1->CCR4 = (uint16_t)(pw);                                      // 3 控制执行
        }
        else {
            Servo_SetSpeed(dir, spd);
        }


        tick += 10;
        osDelayUntil(tick);                                               // 4 延时等待姿态变化
    }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartKeyTask */
/**
* @brief Function implementing the keyTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartKeyTask */
void StartKeyTask(void *argument)
{
  /* USER CODE BEGIN StartKeyTask */
  /* Infinite loop */
  uint8_t last_stable_keys = 0;
  uint8_t stable_keys = 0;
  for(;;)
  {
      // uint8_t sample = 0;
      // if (HAL_GPIO_ReadPin(K1_GPIO_Port, K1_Pin)==GPIO_PIN_RESET) { sample |= 0x01; }
      // if (HAL_GPIO_ReadPin(K2_GPIO_Port, K2_Pin)==GPIO_PIN_RESET) { sample |= 0x02; }
      // if (HAL_GPIO_ReadPin(K3_GPIO_Port, K3_Pin)==GPIO_PIN_RESET) { sample |= 0x04; }
      // if (HAL_GPIO_ReadPin(K4_GPIO_Port, K4_Pin)==GPIO_PIN_RESET) { sample |= 0x08; }
      // osDelay(10);
      // stable_keys = 0;
      // if (HAL_GPIO_ReadPin(K1_GPIO_Port, K1_Pin)==GPIO_PIN_RESET) { stable_keys |= 0x01; }
      // if (HAL_GPIO_ReadPin(K2_GPIO_Port, K2_Pin)==GPIO_PIN_RESET) { stable_keys |= 0x02; }
      // if (HAL_GPIO_ReadPin(K3_GPIO_Port, K3_Pin)==GPIO_PIN_RESET) { stable_keys |= 0x04; }
      // if (HAL_GPIO_ReadPin(K4_GPIO_Port, K4_Pin)==GPIO_PIN_RESET) { stable_keys |= 0x08; }
      // stable_keys &= sample;
      // uint8_t pressed = stable_keys & (uint8_t)(~last_stable_keys);
      // if (pressed != 0U) {
      //     osThreadFlagsSet(defaultTaskHandle, pressed & 0x0F);
      // }
      // last_stable_keys = stable_keys;

      uint8_t key_state = 0;
      if ((key_state & 0x03) == 0x01) {
          if (key_state & 0x01) { // K1: 正向调速/增加预设角
              osThreadFlagsSet(defaultTaskHandle, 0x01);
          }
          else if (key_state & 0x02) { // K2: 加速
              osThreadFlagsSet(defaultTaskHandle, 0x02);
          }
          else if (key_state & 0x04) { // K3: 切换闭环角度控制
              osThreadFlagsSet(defaultTaskHandle, 0x04);
          }
          else if (key_state & 0x08) { // K4: 反向调速/减小预设角
              osThreadFlagsSet(defaultTaskHandle, 0x08);
          }
      }
    osDelay(1);
  }
  /* USER CODE END StartKeyTask */
}

/* USER CODE BEGIN Header_StartGUITask */
/**
* @brief Function implementing the guiTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGUITask */
void StartGUITask(void *argument)
{
  /* USER CODE BEGIN StartGUITask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartGUITask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
float PID_Inc_Calc(PID_Inc *p, float mv) {
    p->err = p->setpoint - mv;
    float dP = p->Kp*(p->err - p->lerr);
    float dI = p->Ki*p->err;
    float dD = p->Kd*(p->err - 2*p->lerr + p->perr);
    p->output += dP + dI + dD;
    if (p->output > OUT_MAX) p->output = OUT_MAX;
    if (p->output < OUT_MIN) p->output = OUT_MIN;
    p->perr = p->lerr;
    p->lerr = p->err;
    return p->output;
}
float PID_Pos_Calc(PID_Pos *p, float mv) {
    p->err = p->setpoint - mv;
    p->integral += p->err;
    float dP = p->Kp*p->err;
    float dI = p->Ki*p->integral;
    float dD = p->Kd*(p->err - p->last_error);
    p->output = dP + dI + dD;
    if (p->output > p->out_max) p->output = p->out_max;
    if (p->output < p->out_min) p->output = p->out_min;
    p->last_error = p->err;
    return p->output;
}
/* USER CODE END Application */

