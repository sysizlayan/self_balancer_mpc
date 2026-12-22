#include "imu.h"
#include "spi.h"
#include "tim.h"
#include "active_objects.h"
#include <string.h>

/* LSM6DS3TR-C register addresses (datasheet DocID030071 Rev 3). */
#define REG_DRDY_PULSE_CFG_G  0x0BU
#define REG_INT1_CTRL         0x0DU
#define REG_WHO_AM_I          0x0FU
#define REG_CTRL1_XL          0x10U
#define REG_CTRL2_G           0x11U
#define REG_CTRL3_C           0x12U
#define REG_CTRL4_C           0x13U
#define REG_CTRL6_C           0x15U

#define IMU_WHO_AM_I          0x6AU
#define IMU_READ_BIT          0x80U
#define IMU_TRANSFER_SIZE     13U
#define IMU_DATA_OFFSET       4U
#define IMU_REGISTER_TIMEOUT  10U

typedef enum
{
  IMU_STATE_IDLE,
  IMU_STATE_RUNNING,
  IMU_STATE_WAITING_FOR_DMA,
  IMU_STATE_RECOVERY,
  IMU_STATE_FAULT
} imu_state_t;

typedef struct
{
  active_object_t active_object;
  const active_object_t *state_estimator;
  volatile imu_state_t state;
} imu_active_object_t;

static imu_active_object_t imu_object;

/* The first byte is the read command, followed by twelve dummy bytes. */
static const uint8_t read_tx_buffer[IMU_TRANSFER_SIZE] = {
  IMU_READ_BIT | 0x22U,
};
static uint8_t rx_buffer[IMU_TRANSFER_SIZE] __attribute__((aligned(4)));

volatile uint32_t imu_drop_count;
volatile uint32_t imu_error_count;

static void imu_convert_sample_to_si(imu_sample_t *sample)
{
  sample->gx_rad_s = (float)sample->gx_raw * IMU_GYRO_RAD_S_PER_LSB;
  sample->gy_rad_s = (float)sample->gy_raw * IMU_GYRO_RAD_S_PER_LSB;
  sample->gz_rad_s = (float)sample->gz_raw * IMU_GYRO_RAD_S_PER_LSB;
  sample->ax_m_s2 = (float)sample->ax_raw * IMU_ACCEL_M_S2_PER_LSB;
  sample->ay_m_s2 = (float)sample->ay_raw * IMU_ACCEL_M_S2_PER_LSB;
  sample->az_m_s2 = (float)sample->az_raw * IMU_ACCEL_M_S2_PER_LSB;
}

static HAL_StatusTypeDef imu_write_reg(uint8_t reg, uint8_t value)
{
  uint8_t tx[2] = {(uint8_t)(reg & 0x7FU), value};

  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, tx, sizeof(tx),
                                              IMU_REGISTER_TIMEOUT);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  return status;
}

static HAL_StatusTypeDef imu_read_reg(uint8_t reg, uint8_t *value)
{
  uint8_t tx[2] = {(uint8_t)(IMU_READ_BIT | (reg & 0x7FU)), 0U};
  uint8_t rx[2] = {0};

  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, sizeof(tx),
                                                     IMU_REGISTER_TIMEOUT);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

  if (status == HAL_OK)
  {
    *value = rx[1];
  }
  return status;
}

HAL_StatusTypeDef imu_init(void)
{
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  HAL_Delay(40U);

  uint8_t who;
  HAL_StatusTypeDef status = imu_read_reg(REG_WHO_AM_I, &who);
  if (status != HAL_OK)
  {
    return status;
  }
  if (who != IMU_WHO_AM_I)
  {
    return HAL_ERROR;
  }

  status = imu_write_reg(REG_CTRL3_C, 0x01U);
  if (status != HAL_OK)
  {
    return status;
  }

  uint32_t start = HAL_GetTick();
  uint8_t ctrl3;
  do
  {
    status = imu_read_reg(REG_CTRL3_C, &ctrl3);
    if (status != HAL_OK)
    {
      return status;
    }
    if (HAL_GetTick() - start >= 50U)
    {
      return HAL_TIMEOUT;
    }
  } while ((ctrl3 & 0x01U) != 0U);

  const uint8_t configuration[][2] = {
    {REG_CTRL4_C,          0x05U}, /* I2C disabled, gyroscope LPF1 enabled. */
    {REG_CTRL3_C,          0x44U}, /* BDU, auto-increment, little-endian, 4-wire SPI. */
    {REG_DRDY_PULSE_CFG_G, 0x00U}, /* Data-ready pulse output disabled. */
    {REG_INT1_CTRL,        0x00U}, /* No data-ready signal routed to INT1. */
    {REG_CTRL1_XL,         0xA1U}, /* 1.66 kHz, +/-4 g, 400 Hz analog bandwidth. */
    {REG_CTRL2_G,          0xACU}, /* 6.66 kHz, +/-2000 dps. */
    {REG_CTRL6_C,          0x03U}, /* Gyroscope LPF1 FTYPE=11, 937 Hz at 6.66 kHz. */
  };

  for (size_t i = 0; i < sizeof(configuration) / sizeof(configuration[0]); ++i)
  {
    status = imu_write_reg(configuration[i][0], configuration[i][1]);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  imu_object.state = IMU_STATE_IDLE;
  return HAL_OK;
}

BaseType_t imu_active_object_init(const active_object_t *state_estimator)
{
  if (state_estimator == NULL || state_estimator->queue == NULL)
  {
    return pdFAIL;
  }

  imu_object.state_estimator = state_estimator;
  imu_object.state = IMU_STATE_IDLE;
  return active_object_init(&imu_object.active_object, "ImuQueue");
}

const active_object_t *imu_active_object(void)
{
  return &imu_object.active_object;
}

static HAL_StatusTypeDef imu_start_dma_read(void)
{
  if (imu_object.state != IMU_STATE_RUNNING ||
      HAL_SPI_GetState(&hspi2) != HAL_SPI_STATE_READY)
  {
    ++imu_drop_count;
    return HAL_BUSY;
  }

  imu_object.state = IMU_STATE_WAITING_FOR_DMA;
  memset(rx_buffer, 0, sizeof(rx_buffer));

  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(&hspi2,
                                                         read_tx_buffer,
                                                         rx_buffer,
                                                         IMU_TRANSFER_SIZE);
  if (status != HAL_OK)
  {
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
    imu_object.state = IMU_STATE_RECOVERY;
    ++imu_error_count;
    return status;
  }

  /* Publish only after the complete 13-byte transaction. */
  __HAL_DMA_DISABLE_IT(hspi2.hdmarx, DMA_IT_HT);
  /* HAL leaves the TX DMA error callback unset for full-duplex transfers.
     Reuse the SPI DMA error callback so TX errors also become events. */
  hspi2.hdmatx->XferErrorCallback = hspi2.hdmarx->XferErrorCallback;
  return HAL_OK;
}

static HAL_StatusTypeDef imu_recover_transfer(void)
{
  if (imu_object.state != IMU_STATE_RECOVERY)
  {
    return HAL_OK;
  }

  HAL_NVIC_DisableIRQ(SPI2_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Stream4_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Stream3_IRQn);

  HAL_StatusTypeDef status = HAL_SPI_Abort(&hspi2);
  if (HAL_DMA_GetState(hspi2.hdmarx) == HAL_DMA_STATE_BUSY)
  {
    (void)HAL_DMA_Abort(hspi2.hdmarx);
  }
  if (HAL_DMA_GetState(hspi2.hdmatx) == HAL_DMA_STATE_BUSY)
  {
    (void)HAL_DMA_Abort(hspi2.hdmatx);
  }

  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
  HAL_NVIC_EnableIRQ(SPI2_IRQn);

  if (status == HAL_OK && HAL_DMA_GetState(hspi2.hdmarx) == HAL_DMA_STATE_READY &&
      HAL_DMA_GetState(hspi2.hdmatx) == HAL_DMA_STATE_READY)
  {
    imu_object.state = IMU_STATE_RUNNING;
    return HAL_OK;
  }

  imu_object.state = IMU_STATE_FAULT;
  return HAL_ERROR;
}

static void imu_handle_transfer_complete(void);
static void imu_handle_transfer_error(void);

static void imu_process_event(const app_event_t *event)
{
  switch (imu_object.state)
  {
  case IMU_STATE_IDLE:
    switch (event->signal)
    {
      case APP_EVENT_START:
        if (HAL_TIM_Base_Start_IT(&htim2) == HAL_OK)
        {
          imu_object.state = IMU_STATE_RUNNING;
        }
        else
        {
          imu_object.state = IMU_STATE_FAULT;
        }
        break;

      case APP_EVENT_FAULT:
        imu_object.state = IMU_STATE_FAULT;
        break;

      default:
        break;
    }
    break;

  case IMU_STATE_RUNNING:
    switch (event->signal)
    {
      case APP_EVENT_IMU_TICK:
        (void)imu_start_dma_read();
        break;

      case APP_EVENT_STOP:
        (void)HAL_TIM_Base_Stop_IT(&htim2);
        imu_object.state = IMU_STATE_IDLE;
        break;

      case APP_EVENT_FAULT:
        (void)HAL_TIM_Base_Stop_IT(&htim2);
        imu_object.state = IMU_STATE_FAULT;
        break;

      default:
        break;
    }
    break;

  case IMU_STATE_WAITING_FOR_DMA:
    switch (event->signal)
    {
      case APP_EVENT_IMU_TRANSFER_COMPLETE:
        imu_handle_transfer_complete();
        break;

      case APP_EVENT_IMU_TRANSFER_ERROR:
        imu_handle_transfer_error();
        break;

      default:
        break;
    }
    break;

  case IMU_STATE_RECOVERY:
    switch (event->signal)
    {
      case APP_EVENT_IMU_TICK:
        (void)imu_recover_transfer();
        break;

      case APP_EVENT_STOP:
        (void)HAL_TIM_Base_Stop_IT(&htim2);
        imu_object.state = IMU_STATE_IDLE;
        break;

      case APP_EVENT_RESET:
        imu_object.state = IMU_STATE_RUNNING;
        break;

      default:
        break;
    }
    break;

  case IMU_STATE_FAULT:
    switch (event->signal)
    {
      case APP_EVENT_STOP:
        (void)HAL_TIM_Base_Stop_IT(&htim2);
        imu_object.state = IMU_STATE_IDLE;
        break;

      case APP_EVENT_RESET:
        imu_object.state = IMU_STATE_IDLE;
        break;

      default:
        break;
    }
    break;
  }
}

static void imu_handle_transfer_complete(void)
{
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  imu_sample_t sample;
  memcpy(&sample.gx_raw, &rx_buffer[IMU_DATA_OFFSET],
         sizeof(sample.gx_raw) * 6U);
  imu_convert_sample_to_si(&sample);
  imu_object.state = IMU_STATE_RUNNING;

  const app_event_t event = {
    .signal = APP_EVENT_IMU_IS_READ,
    .payload.imu_sample = sample,
  };
  (void)active_object_post(imu_object.state_estimator, &event);
}

static void imu_handle_transfer_error(void)
{
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  imu_object.state = IMU_STATE_RECOVERY;
  ++imu_error_count;
  (void)imu_recover_transfer();
}

void imu_active_object_run(void)
{
  for (;;)
  {
    app_event_t event;
    active_object_receive(&imu_object.active_object, &event);
    imu_process_event(&event);
  }
}

void imu_active_object_timer_tick_from_isr(void)
{
  const app_event_t event = {.signal = APP_EVENT_IMU_TICK};
  BaseType_t higher_priority_task_woken = pdFALSE;
  (void)active_object_post_from_isr(&imu_object.active_object,
                                    &event,
                                    &higher_priority_task_woken);
  portYIELD_FROM_ISR(higher_priority_task_woken);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi != &hspi2)
  {
    return;
  }

  const app_event_t event = {.signal = APP_EVENT_IMU_TRANSFER_COMPLETE};
  BaseType_t higher_priority_task_woken = pdFALSE;
  (void)active_object_post_from_isr(&imu_object.active_object,
                                    &event,
                                    &higher_priority_task_woken);
  portYIELD_FROM_ISR(higher_priority_task_woken);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi != &hspi2)
  {
    return;
  }

  const app_event_t event = {.signal = APP_EVENT_IMU_TRANSFER_ERROR};
  BaseType_t higher_priority_task_woken = pdFALSE;
  (void)active_object_post_from_isr(&imu_object.active_object,
                                    &event,
                                    &higher_priority_task_woken);
  portYIELD_FROM_ISR(higher_priority_task_woken);
}
