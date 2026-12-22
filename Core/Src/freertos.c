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
#include "state_estimator.h"
#include "imu.h"
#include "balance_controller.h"
#include "motor_controller.h"
#include "teleop_receiver.h"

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
/* Definitions for stateEstimator */
osThreadId_t stateEstimatorHandle;
const osThreadAttr_t stateEstimator_attributes = {
  .name = "stateEstimator",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for balanceControl */
osThreadId_t balanceControlHandle;
const osThreadAttr_t balanceControl_attributes = {
  .name = "balanceControl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for motorControl */
osThreadId_t motorControlHandle;
const osThreadAttr_t motorControl_attributes = {
  .name = "motorControl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for teleopReceiver */
osThreadId_t teleopReceiverHandle;
const osThreadAttr_t teleopReceiver_attributes = {
  .name = "teleopReceiver",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void state_estimator_task(void *argument);
void balance_controller_task(void *argument);
void motor_controller_task(void *argument);
void teleop_receiver_task(void *argument);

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
  /* Initialize each owner and wire its destination before starting any task. */
  if (motor_controller_init() != pdPASS ||
      balance_controller_init(motor_controller_active_object()) != pdPASS ||
      state_estimator_init(balance_controller_active_object()) != pdPASS ||
      teleop_receiver_init(balance_controller_active_object()) != pdPASS ||
      imu_active_object_init(state_estimator_active_object()) != pdPASS)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of stateEstimator */
  stateEstimatorHandle = osThreadNew(state_estimator_task, NULL, &stateEstimator_attributes);

  /* creation of balanceControl */
  balanceControlHandle = osThreadNew(balance_controller_task, NULL, &balanceControl_attributes);

  /* creation of motorControl */
  motorControlHandle = osThreadNew(motor_controller_task, NULL, &motorControl_attributes);

  /* creation of teleopReceiver */
  teleopReceiverHandle = osThreadNew(teleop_receiver_task, NULL, &teleopReceiver_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_state_estimator_task */
/** @brief Function implementing the state estimator thread. */
/* USER CODE END Header_state_estimator_task */
void state_estimator_task(void *argument)
{
  /* USER CODE BEGIN state_estimator_task */
  (void)argument;
  state_estimator_run();
  /* USER CODE END state_estimator_task */
}

/* USER CODE BEGIN Header_balance_controller_task */
/** @brief Function implementing the balance controller thread. */
/* USER CODE END Header_balance_controller_task */
void balance_controller_task(void *argument)
{
  /* USER CODE BEGIN balance_controller_task */
  (void)argument;
  balance_controller_run();
  /* USER CODE END balance_controller_task */
}

/* USER CODE BEGIN Header_motor_controller_task */
/** @brief Function implementing the motor controller thread. */
/* USER CODE END Header_motor_controller_task */
void motor_controller_task(void *argument)
{
  /* USER CODE BEGIN motor_controller_task */
  (void)argument;
  motor_controller_run();
  /* USER CODE END motor_controller_task */
}

/* USER CODE BEGIN Header_teleop_receiver_task */
/** @brief Function implementing the teleop receiver thread. */
/* USER CODE END Header_teleop_receiver_task */
void teleop_receiver_task(void *argument)
{
  /* USER CODE BEGIN teleop_receiver_task */
  (void)argument;
  teleop_receiver_run();
  /* USER CODE END teleop_receiver_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

