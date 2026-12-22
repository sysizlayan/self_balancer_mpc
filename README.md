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
| `IMU_ERROR` | IMU active object when acquisition cannot start or recover |

# Self-balancing MPC model

The generator models the robot as an inverted pendulum on a rolling base,
linearized about upright. The model assumes rolling without slip and covers
forward travel and pitch. The controller receives the state in this order.

$$
x = \begin{bmatrix} s & \theta & v & \omega \end{bmatrix}^{\mathsf T},
\qquad v = \dot{s}, \qquad \omega = \dot{\theta}.
$$

| State | Meaning | Unit |
| --- | --- | --- |
| $s$ | Forward axle displacement from the position origin | m |
| $\theta$ | Body pitch relative to upright, positive when leaning forward | rad |
| $v$ | Forward axle velocity | m/s |
| $\omega$ | Body pitch rate, positive in the same direction as pitch | rad/s |

The single input $u$ is a common torque command in N·m for both drive sides.
The generator models the torque delivered at each wheel as $G u$, where $G$
is the torque multiplication ratio from the command's reference shaft to the
wheel. For a wheel-side torque command, $G=1$. Positive $u$ drives the base
forward. The model represents drive torque through the equivalent longitudinal
force $F=2G u/r$ and omits the direct reaction torque on the body.
[Generator](./external/TinyMPC/examples/codegen_self_balancer.cpp)

## Dynamics and discretization

Let $m_c$ be the base mass excluding the wheels and pendulum body, $m_b$ the
body mass, and $m_w$, $J_w$, and $r$ the mass, spin inertia, and radius of
each wheel. Let $\ell$ be the height of the body center of mass above the
axle at upright, $J_b$ the body pitch inertia about its center of mass, and
$g$ the gravitational acceleration. The wheel spin inertia contributes an
equivalent translational mass $J_w/r^2$ per wheel. The resulting mass and
inertia terms are

$$
M = m_c + m_b + 2\left(m_w + \frac{J_w}{r^2}\right),
\qquad J = J_b + m_b\ell^2,
\qquad c = m_b\ell,
\qquad D = MJ - c^2.
$$

The linearized force and pitch equations couple forward and angular
acceleration. The gravity term reinforces a lean away from upright.

$$
\begin{bmatrix}
M & c \\
c & J
\end{bmatrix}
\begin{bmatrix}
\dot{v} \\
\dot{\omega}
\end{bmatrix} =
\begin{bmatrix}
F \\
cg\theta
\end{bmatrix}.
$$

Solving for the accelerations and applying forward Euler with controller
period $T_s$ gives $x_{k+1}=A_d x_k+B_d u_k$ with zero affine offset.

$$
A_d =
\begin{bmatrix}
1 & 0 & T_s & 0 \\
0 & 1 & 0 & T_s \\
0 & -T_s c^2 g / D & 1 & 0 \\
0 & T_s M c g / D & 0 & 1
\end{bmatrix},
\qquad
B_d = \frac{2GT_s}{rD}
\begin{bmatrix}
0 \\
0 \\
J \\
-c
\end{bmatrix}.
$$

The generator reads the physical parameters and $T_s$ from
[self_balancer_physical_inputs.hpp](./external/TinyMPC/examples/problem_data/self_balancer_physical_inputs.hpp).

## Measurements and state estimation

The model needs both wheel encoders and the IMU. The encoder driver supplies
accumulated counts and count increments. The IMU supplies angular velocity
and acceleration in SI units.
[Encoder sample](./Core/Inc/motor_position_encoder.h) · [IMU sample](./Core/Inc/imu.h)

- **Pitch and pitch rate.** Map the IMU axes to the robot frame and calibrate
  the upright offset. Use the bias-corrected pitch-axis gyro for $\omega$.
  Estimate $\theta$ by fusing the gyro with accelerometer tilt from the
  forward–vertical plane.
- **Forward position and velocity.** For each wheel $i\in\{L,R\}$, let $n_i$
  be the accumulated encoder count, $n_{i,0}$ the count at the position
  origin, $N_i$ the effective counts per wheel revolution, and $\sigma_i$
  the encoder polarity chosen so forward roll is positive. The encoder
  angle is $\sigma_i(2\pi/N_i)(n_i-n_{i,0})$. Include timer decoding and any
  motor-to-wheel gearing in $N_i$. Derive the encoder rate from the signed
  count increment over the actual elapsed time between reads.

Let $\phi_i$ and $\dot{\phi}_i$ denote the ground-relative rolling angle
and rate. For body-relative encoder readings, add $\theta-\theta_0$ to
each angle and $\omega$ to each rate. Here $\theta_0$ is pitch at the
position origin, and the forward-roll and forward-lean signs are aligned.
The longitudinal states are then

$$
s = \frac{r}{2}\left(\phi_L+\phi_R\right),
\qquad
v = \frac{r}{2}\left(\dot{\phi}_L+\dot{\phi}_R\right).
$$

The firmware updates its Kalman filters at the sensor cadence and posts the
latest state estimate. TinyMPC reads that estimate in model order every 10 ms
and sends common wheel torque to the motor controller. The board profile
provides the sensor calibration and the motor PWM and direction settings.
[State estimator](./Core/Src/state_estimator.c) · [State estimate event](./Core/Inc/app_events.h)
· [Implementation plan](./IMPLEMENTATION_PLAN.md)
