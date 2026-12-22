#ifndef APP_EVENTS_H
#define APP_EVENTS_H

#include "imu.h"
#include "motor_position_encoder.h"

typedef enum
{
  APP_EVENT_START,
  APP_EVENT_IMU_TICK,         /* 1 kHz hardware-timer event */
  APP_EVENT_IMU_TRANSFER_COMPLETE,
  APP_EVENT_IMU_TRANSFER_ERROR,
  APP_EVENT_STOP,
  APP_EVENT_RESET,
  APP_EVENT_FAULT,           /* payload.u32: fault code */
  APP_EVENT_IMU_IS_READ,     /* payload.imu_sample */
  APP_EVENT_IMU_ERROR,       /* SPI/DMA recovery is required */
  APP_EVENT_STATE_ESTIMATE,  /* payload.state_estimate */
  APP_EVENT_TELEOP_INPUT,    /* payload.teleop_command */
  APP_EVENT_TELEOP_COMMAND,  /* payload.teleop_command */
  APP_EVENT_MOTOR_COMMAND,   /* payload.motor_command */
  APP_EVENT_COUNT
} app_event_signal_t;

typedef struct
{
  imu_sample_t raw_imu;
  motor_position_sample_t motor_position;
  float pitch_rad;
  float pitch_rate_rad_s;
  float left_wheel_speed_rad_s;
  float right_wheel_speed_rad_s;
  bool valid;
} state_estimate_t;

typedef struct
{
  float linear_velocity_m_s;
  float angular_velocity_rad_s;
} teleop_command_t;

typedef struct
{
  float left_duty;
  float right_duty;
} motor_command_t;

/* The signal identifies the active member. Payloads are copied with the event. */
typedef union
{
  bool boolean;
  int32_t i32;
  uint32_t u32;
  float scalar;
  imu_sample_t imu_sample;
  state_estimate_t state_estimate;
  teleop_command_t teleop_command;
  motor_command_t motor_command;
} app_event_payload_t;

typedef struct
{
  app_event_signal_t signal;
  app_event_payload_t payload;
} app_event_t;

#endif /* APP_EVENTS_H */
