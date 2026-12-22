# Active objects

## IMU

| State | Events |
| --- | --- |
| `IDLE` | `START -> RUNNING`, `FAULT -> FAULT` |
| `RUNNING` | `IMU_TICK -> DMA`, `STOP -> IDLE`, `FAULT -> FAULT` |
| `WAITING_FOR_DMA` | `TRANSFER_COMPLETE -> RUNNING`, `TRANSFER_ERROR -> RECOVERY` |
| `RECOVERY` | `IMU_TICK -> RUNNING/FAULT`, `RESET -> RUNNING`, `STOP -> IDLE` |
| `FAULT` | `RESET -> IDLE`, `STOP -> IDLE` |

## State estimator

| State | Events |
| --- | --- |
| `IDLE` | `START -> ESTIMATING`, `IMU_IS_READ`, `FAULT -> FAULT` |
| `ESTIMATING` | `IMU_IS_READ`, `STOP -> IDLE`, `FAULT -> FAULT` |
| `FAULT` | `IMU_IS_READ`, `RESET -> IDLE` |

## Balance controller

| State | Events |
| --- | --- |
| `IDLE` | `START -> BALANCING`, `FAULT -> FAULT` |
| `BALANCING` | `TELEOP_COMMAND`, `STATE_ESTIMATE`, `STOP -> IDLE`, `FAULT -> FAULT` |
| `FAULT` | `RESET -> IDLE` |

## Motor controller

| State | Events |
| --- | --- |
| `DISABLED` | `START -> ENABLED`, `FAULT -> FAULT` |
| `ENABLED` | `MOTOR_COMMAND`, `STOP -> DISABLED`, `FAULT -> FAULT` |
| `FAULT` | `RESET -> DISABLED` |

## Teleop receiver

| State | Events |
| --- | --- |
| `DISCONNECTED` | `START -> CONNECTED`, `FAULT -> FAULT` |
| `CONNECTED` | `TELEOP_INPUT`, `STOP -> DISCONNECTED`, `FAULT -> FAULT` |
| `FAULT` | `RESET -> DISCONNECTED` |

## Event producers

| Event | Producer |
| --- | --- |
| `START` | `active_object_init()` |
| `IMU_TICK` | TIM2 update interrupt |
| `IMU_TRANSFER_COMPLETE` | SPI2 DMA completion callback |
| `IMU_TRANSFER_ERROR` | SPI2 error callback |
| `IMU_IS_READ` | IMU active object |
| `STATE_ESTIMATE` | State estimator |
| `TELEOP_INPUT` | External teleop decoder |
| `TELEOP_COMMAND` | Teleop receiver |
| `MOTOR_COMMAND` | Balance controller |
| `STOP`, `RESET`, `FAULT` | External control logic |
| `IMU_ERROR` | Reserved |
