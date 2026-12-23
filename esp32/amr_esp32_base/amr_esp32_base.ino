// ════════════════════════════════════════════════════════════════
//  amr_esp32_base.ino  —  MCT443s AMR, ESP32 LOW-LEVEL firmware
//
//  The ESP32 is now only the "feet" of the robot:
//    - reads the 2 wheel encoders      -> publishes /wheel_speeds, /wheel_ticks
//    - reads the MPU-6050 gyro          -> publishes /imu
//    - receives wheel speed targets     <- subscribes /wheel_cmd
//    - runs ONE PID PER WHEEL           -> drives the BTS7960 motor driver
//    - SAFETY: no command for 0.5 s, or Pi disconnected -> motors stop
//  All decisions (lane following, lane change, EKF) are on the Raspberry Pi.
//
//  Kept from v16 (worked on the robot): pins, direction flags, encoder ISRs,
//  motor functions, MPU-6050 reading + bias calibration, PID struct.
//  Removed from v16: web server, waypoints, position PID, heading lock,
//  odometry/theta-sync (now on the Pi), servos, buzzer, Serial prints.
//
//  QoS: the 3 publishers are BEST EFFORT. "Reliable" made every publish wait
//  up to 1 s for an answer from the agent (we measured 1 Hz instead of 50 Hz).
//  Subscribers on the Pi must use best effort / SensorDataQoS for these topics.
//
//  TOPICS (all simple fixed-size messages):
//    /wheel_cmd    geometry_msgs/Vector3   Pi -> ESP32
//                    x = LEFT wheel, y = RIGHT wheel, z = mode
//                    z = 0 : x,y are wheel speeds in rad/s   (normal use, PID)
//                    z = 1 : x,y are raw PWM -255..255      (TEST only, no PID)
//    /esp32/feedback geometry_msgs/Vector3 ESP32 -> Pi, 50 Hz
//                    x = LEFT wheel speed, y = RIGHT wheel speed (rad/s, + = forward)
//                    z = yaw rate from the gyro (rad/s, + = turning LEFT)
//                    ONE small message (~54 bytes) instead of Vector3 + full Imu
//                    (~400 bytes): USB serial at 115200 carries only ~11.5 kB/s.
//                    base_bridge on the Pi builds /diff_drive_controller/odom
//                    and /imu from it, with Pi time stamps.
//    /wheel_ticks  geometry_msgs/Vector3   ESP32 -> Pi, 10 Hz
//                    x = LEFT, y = RIGHT total encoder counts (for CPR test)
//    /esp32/diag   geometry_msgs/Vector3   ESP32 -> Pi, 1 Hz  (health check)
//                    x = gyro noise variance (rad/s)^2, measured at boot
//                        (-1 = MPU-6050 not found)
//                    y = Arduino clock ms,  z = loop() turns per second
//
//  LED (GPIO 2):  blinking = waiting for the Pi agent,  ON = connected
//
//  Library: micro_ros_arduino (Jazzy)   Board: ESP32, Arduino core 3.x
//  NO Serial.print in this file: the USB serial line belongs to micro-ROS.
// ════════════════════════════════════════════════════════════════

#include <micro_ros_arduino.h>
#include <Wire.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/vector3.h>

// ─────────────────────────────────────────────────────────────
//  HARDWARE MAP  (same as v16)
// ─────────────────────────────────────────────────────────────
#define M1_RPWM    25
#define M1_LPWM    27
#define M2_RPWM    32
#define M2_LPWM    33

#define ENC1_A     19
#define ENC1_B     18
#define ENC2_A     34
#define ENC2_B     35

#define I2C_SDA    21
#define I2C_SCL    22

#define LED_PIN     2          // on-board LED = connection status

#define PWM_FREQ    1000
#define PWM_RES     8          // 0..255

// ─────────────────────────────────────────────────────────────
//  DIRECTION FLAGS  (same as v16 — tested on the robot)
// ─────────────────────────────────────────────────────────────
#define INVERT_ENC1   1
#define INVERT_ENC2   0
#define INVERT_M1     0
#define INVERT_M2     0

// ─────────────────────────────────────────────────────────────
//  WHICH SIDE IS WHICH  (CHECK IN TEST T2 / T4a)
//  In v16 the heading PID did "M1 = base + corr" and it turned the robot
//  the right way, which means motor M1 is most likely the RIGHT wheel.
//  So the default here is: LEFT wheel = M2 + ENC2, RIGHT wheel = M1 + ENC1.
//  If test T2 shows the left wheel moving "y" instead of "x", set to 1.
// ─────────────────────────────────────────────────────────────
#define LEFT_ENC_IS_1     0    // 0: left encoder = ENC2   1: left encoder = ENC1
#define LEFT_MOTOR_IS_1   0    // 0: left motor   = M2     1: left motor   = M1

// Gyro sign: ROS wants + when the robot turns LEFT (counter-clockwise from above).
// If test T3 shows the opposite sign, change to -1.0f
#define IMU_Z_SIGN   1.0f

// ─────────────────────────────────────────────────────────────
//  ENCODER
//  Test T2 (left wheel, 1 turn by hand) gave 912 counts per wheel turn.
//  Refine: turn each wheel 5 full turns, divide the count by 5, put it here.
// ─────────────────────────────────────────────────────────────
#define CPR   912.0f
const float RAD_PER_TICK = 2.0f * PI / CPR;

// ─────────────────────────────────────────────────────────────
//  WHEEL PID  (one per wheel, target in rad/s, output PWM)
//  Starting values = your v16 velocity gains converted from m/s to rad/s
//  (x wheel radius 0.0325 m) + a feed-forward term.  Tune in test T4.
// ─────────────────────────────────────────────────────────────
// Tuned from the base_bridge test (wheels lifted):
//   with K_FF = 12 the wheels only reached 8.1 of 12.3 rad/s (PWM ~148),
//   and KI = 1 needed ~20 s to close the gap  ->  K_FF = 148/8.1 ≈ 18, KI x15.
const float KP_W   = 11.4f;    // PWM per (rad/s) of error      (v16: 350 per m/s)
const float KI_W   = 15.0f;    // PWM per rad of summed error   (was 1.0: far too slow)
const float KD_W   =  0.065f;  // (v16: 2)
const float IMAX_W =  5.0f;    // limit of the summed error (rad) -> I term max = 15*5 = 75 PWM
// Feed-forward: PWM needed for 1 rad/s (measured: 148 PWM -> 8.1 rad/s)
const float K_FF   = 18.0f;

const float OMEGA_MAX_CMD = 25.0f;   // rad/s, any bigger target is clipped
const int   PWM_MAX       = 255;

// ─────────────────────────────────────────────────────────────
//  TIMING / SAFETY
// ─────────────────────────────────────────────────────────────
#define CTRL_MS          10      // control loop: 100 Hz
#define SPEED_WINDOW      4      // speed measured over 4 x 10 ms = 40 ms
#define CMD_TIMEOUT_MS  500      // no /wheel_cmd for 0.5 s -> STOP

// ─────────────────────────────────────────────────────────────
//  MPU-6050  (same registers as v16)
// ─────────────────────────────────────────────────────────────
#define MPU_ADDR         0x68
#define REG_PWR_MGMT_1   0x6B
#define REG_GYRO_CONFIG  0x1B
#define REG_GYRO_ZOUT_H  0x47
#define GYRO_LSB_DPS     131.0f
const float D2R = 0.01745329f;

float gGyroBias   = 0.0f;
float gGyroVarRad = 1e-5f;   // variance of the gyro noise (rad/s)^2, measured at boot
bool  gImuOk      = false;

// ─────────────────────────────────────────────────────────────
//  SHARED DATA (control task <-> micro-ROS loop), protected by a mutex
// ─────────────────────────────────────────────────────────────
volatile long gEnc1 = 0, gEnc2 = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
float    gCmdL = 0, gCmdR = 0;     // targets from the Pi
int      gCmdMode = 0;             // 0 = rad/s PID, 1 = raw PWM
uint32_t gLastCmdMs = 0;
bool     gAgentOk = false;         // micro-ROS connected?

float gSpeedL = 0, gSpeedR = 0;    // measured wheel speeds (rad/s)
long  gTicksL = 0, gTicksR = 0;    // total counts
float gGyroSum = 0;                // yaw rate sum (rad/s) since last /imu publish
int   gGyroN   = 0;

// ─────────────────────────────────────────────────────────────
//  ENCODER ISRs  (same as v16)
// ─────────────────────────────────────────────────────────────
void IRAM_ATTR isr_enc1() {
  int s = (digitalRead(ENC1_B) == HIGH) ? 1 : -1;
#if INVERT_ENC1
  s = -s;
#endif
  portENTER_CRITICAL_ISR(&encMux); gEnc1 += s; portEXIT_CRITICAL_ISR(&encMux);
}
void IRAM_ATTR isr_enc2() {
  int s = (digitalRead(ENC2_B) == HIGH) ? -1 : 1;
#if INVERT_ENC2
  s = -s;
#endif
  portENTER_CRITICAL_ISR(&encMux); gEnc2 += s; portEXIT_CRITICAL_ISR(&encMux);
}

// ─────────────────────────────────────────────────────────────
//  MOTOR HELPERS  (same as v16) + left/right wrappers
// ─────────────────────────────────────────────────────────────
static inline void setMotor1(int pwm) {
#if INVERT_M1
  pwm = -pwm;
#endif
  if (pwm >= 0) { ledcWrite(M1_RPWM, pwm); ledcWrite(M1_LPWM, 0); }
  else          { ledcWrite(M1_RPWM, 0);   ledcWrite(M1_LPWM, -pwm); }
}
static inline void setMotor2(int pwm) {
#if INVERT_M2
  pwm = -pwm;
#endif
  if (pwm >= 0) { ledcWrite(M2_RPWM, pwm); ledcWrite(M2_LPWM, 0); }
  else          { ledcWrite(M2_RPWM, 0);   ledcWrite(M2_LPWM, -pwm); }
}
void stopMotors() {
  ledcWrite(M1_RPWM, 0); ledcWrite(M1_LPWM, 0);
  ledcWrite(M2_RPWM, 0); ledcWrite(M2_LPWM, 0);
}
void setLeftPWM(int pwm)  { pwm = constrain(pwm, -PWM_MAX, PWM_MAX); if (LEFT_MOTOR_IS_1) setMotor1(pwm); else setMotor2(pwm); }
void setRightPWM(int pwm) { pwm = constrain(pwm, -PWM_MAX, PWM_MAX); if (LEFT_MOTOR_IS_1) setMotor2(pwm); else setMotor1(pwm); }

void readTicks(long &left, long &right) {
  long e1, e2;
  portENTER_CRITICAL(&encMux); e1 = gEnc1; e2 = gEnc2; portEXIT_CRITICAL(&encMux);
  if (LEFT_ENC_IS_1) { left = e1; right = e2; } else { left = e2; right = e1; }
}

// ─────────────────────────────────────────────────────────────
//  IMU HELPERS  (same as v16, but no infinite loop if not found)
// ─────────────────────────────────────────────────────────────
static int16_t mpuRead16(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2);
  return (int16_t)(Wire.read() << 8 | Wire.read());
}
static void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
void initIMU() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) { gImuOk = false; return; }   // no IMU: wheels still work
  mpuWrite(REG_PWR_MGMT_1, 0x00); delay(150);
  mpuWrite(REG_GYRO_CONFIG, 0x00); delay(50);       // +-250 deg/s
  // Robot must be STILL now (4 s settle + 4 s bias), like in v16
  delay(4000);
  long sum = 0;
  for (int i = 0; i < 2000; i++) { sum += mpuRead16(REG_GYRO_ZOUT_H); delay(2); }
  gGyroBias = (float)sum / 2000.0f;
  // Measure the noise -> used as the IMU covariance for the EKF on the Pi
  double sumSq = 0;
  for (int i = 0; i < 500; i++) {
    float r = (mpuRead16(REG_GYRO_ZOUT_H) - gGyroBias) / GYRO_LSB_DPS * D2R;
    sumSq += r * r; delay(2);
  }
  gGyroVarRad = (float)(sumSq / 500.0);
  if (gGyroVarRad < 1e-6f) gGyroVarRad = 1e-6f;
  gImuOk = true;
}

// ─────────────────────────────────────────────────────────────
//  PID STRUCT  (same as v16)
// ─────────────────────────────────────────────────────────────
struct PID {
  float kp, ki, kd, iMax, integral = 0, prevError = 0;
  PID(float p, float i, float d, float im) : kp(p), ki(i), kd(d), iMax(im) {}
  float update(float err, float dt) {
    integral = constrain(integral + err * dt, -iMax, iMax);
    float out = kp * err + ki * integral + kd * (err - prevError) / dt;
    prevError = err; return out;
  }
  void reset() { integral = 0; prevError = 0; }
};

// ═════════════════════════════════════════════════════════════
//  CONTROL TASK  (100 Hz, core 0): encoders -> speed, gyro, wheel PIDs, safety
//  This task never calls micro-ROS; it only shares numbers through dataMux.
// ═════════════════════════════════════════════════════════════
void controlTask(void *) {
  const float dt = CTRL_MS * 1e-3f;
  PID pidL(KP_W, KI_W, KD_W, IMAX_W);
  PID pidR(KP_W, KI_W, KD_W, IMAX_W);

  long histL[SPEED_WINDOW + 1], histR[SPEED_WINDOW + 1];
  long l0, r0; readTicks(l0, r0);
  for (int i = 0; i <= SPEED_WINDOW; i++) { histL[i] = l0; histR[i] = r0; }
  int head = 0;

  TickType_t lastWake = xTaskGetTickCount();
  while (true) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(CTRL_MS));

    // ── 1. Wheel speeds from encoders (over a 40 ms window = smooth) ──
    long tl, tr; readTicks(tl, tr);
    head = (head + 1) % (SPEED_WINDOW + 1);
    histL[head] = tl; histR[head] = tr;
    int oldest = (head + 1) % (SPEED_WINDOW + 1);
    float wL = (tl - histL[oldest]) * RAD_PER_TICK / (SPEED_WINDOW * dt);
    float wR = (tr - histR[oldest]) * RAD_PER_TICK / (SPEED_WINDOW * dt);

    // ── 2. Gyro yaw rate (rad/s, + = left) ──
    float gz = 0;
    if (gImuOk) gz = IMU_Z_SIGN * (mpuRead16(REG_GYRO_ZOUT_H) - gGyroBias) / GYRO_LSB_DPS * D2R;

    // ── 3. Read the latest command + share measurements ──
    float cmdL, cmdR; int mode; uint32_t lastCmd; bool agentOk;
    portENTER_CRITICAL(&dataMux);
    cmdL = gCmdL; cmdR = gCmdR; mode = gCmdMode; lastCmd = gLastCmdMs; agentOk = gAgentOk;
    gSpeedL = wL; gSpeedR = wR; gTicksL = tl; gTicksR = tr;
    if (gImuOk) { gGyroSum += gz; gGyroN++; }
    portEXIT_CRITICAL(&dataMux);

    // ── 4. SAFETY: Pi silent for 0.5 s, or disconnected -> STOP ──
    bool timedOut = (millis() - lastCmd) > CMD_TIMEOUT_MS;
    if (!agentOk || timedOut) {
      pidL.reset(); pidR.reset();
      stopMotors();
      continue;
    }

    // ── 5a. TEST mode: raw PWM, no PID ──
    if (mode == 1) {
      pidL.reset(); pidR.reset();
      setLeftPWM((int)cmdL);
      setRightPWM((int)cmdR);
      continue;
    }

    // ── 5b. NORMAL mode: one PID per wheel (target rad/s) ──
    cmdL = constrain(cmdL, -OMEGA_MAX_CMD, OMEGA_MAX_CMD);
    cmdR = constrain(cmdR, -OMEGA_MAX_CMD, OMEGA_MAX_CMD);

    int pwmL = 0, pwmR = 0;
    if (fabsf(cmdL) < 0.05f) { pidL.reset(); }                     // target 0 -> really stop
    else { pwmL = (int)(K_FF * cmdL + pidL.update(cmdL - wL, dt)); }
    if (fabsf(cmdR) < 0.05f) { pidR.reset(); }
    else { pwmR = (int)(K_FF * cmdR + pidR.update(cmdR - wR, dt)); }

    setLeftPWM(pwmL);
    setRightPWM(pwmR);
  }
}

// ═════════════════════════════════════════════════════════════
//  micro-ROS
// ═════════════════════════════════════════════════════════════
rclc_support_t   support;
rcl_allocator_t  allocator;
rcl_node_t       node;
rclc_executor_t  executor;

rcl_publisher_t    pub_feedback, pub_ticks, pub_diag;
rcl_subscription_t sub_cmd;

geometry_msgs__msg__Vector3 msg_feedback, msg_ticks, msg_cmd, msg_diag;
uint32_t gLoopCount = 0;          // loop() turns per second (diagnostics)
uint8_t  gPingMiss  = 0;          // missed pings in a row

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
AgentState agentState = WAITING_AGENT;

#define RCCHECK(fn) { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) { return false; } }
#define RCSOFTCHECK(fn) { rcl_ret_t rc = (fn); (void)rc; }
// Uses the Arduino clock millis() (1 ms steps). The old version used the
// micro-ROS clock uxr_millis(); on this board it moves in 1-second (confirmed by /esp32/diag)
// steps, which made EVERYTHING run once per second (we measured 1.000 Hz).
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static uint32_t init = 0; \
  static bool first = true; \
  if (first) { init = millis(); first = false; } \
  if (millis() - init >= (uint32_t)(MS)) { X; init = millis(); } \
} while (0)

// /wheel_cmd arrives -> store it (the control task uses it)
void cb_wheel_cmd(const void * msgin) {
  const geometry_msgs__msg__Vector3 * m = (const geometry_msgs__msg__Vector3 *)msgin;
  portENTER_CRITICAL(&dataMux);
  gCmdL = (float)m->x;
  gCmdR = (float)m->y;
  gCmdMode = (m->z > 0.5) ? 1 : 0;
  gLastCmdMs = millis();
  portEXIT_CRITICAL(&dataMux);
}

void setAgentOk(bool ok) {
  portENTER_CRITICAL(&dataMux); gAgentOk = ok; portEXIT_CRITICAL(&dataMux);
}


bool createEntities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "amr_esp32", "", &support));

  RCCHECK(rclc_publisher_init_best_effort(&pub_feedback, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/esp32/feedback"));
  RCCHECK(rclc_publisher_init_best_effort(&pub_ticks, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/wheel_ticks"));

  RCCHECK(rclc_publisher_init_best_effort(&pub_diag, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/esp32/diag"));

  RCCHECK(rclc_subscription_init_default(&sub_cmd, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "/wheel_cmd"));

  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &sub_cmd, &msg_cmd,
                                         &cb_wheel_cmd, ON_NEW_DATA));

  return true;
}

void destroyEntities() {
  rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  RCSOFTCHECK(rcl_publisher_fini(&pub_feedback, &node));
  RCSOFTCHECK(rcl_publisher_fini(&pub_ticks, &node));
  RCSOFTCHECK(rcl_publisher_fini(&pub_diag, &node));
  RCSOFTCHECK(rcl_subscription_fini(&sub_cmd, &node));
  RCSOFTCHECK(rclc_executor_fini(&executor));
  RCSOFTCHECK(rcl_node_fini(&node));
  RCSOFTCHECK(rclc_support_fini(&support));
}

void publishFast() {          // 50 Hz: wheel speeds + yaw rate in ONE message
  float wl, wr, gsum; int gn;
  portENTER_CRITICAL(&dataMux);
  wl = gSpeedL; wr = gSpeedR; gsum = gGyroSum; gn = gGyroN; gGyroSum = 0; gGyroN = 0;
  portEXIT_CRITICAL(&dataMux);

  msg_feedback.x = wl;
  msg_feedback.y = wr;
  msg_feedback.z = (gImuOk && gn > 0) ? (gsum / gn) : 0.0;   // average of the last 2 gyro readings
  RCSOFTCHECK(rcl_publish(&pub_feedback, &msg_feedback, NULL));
}

void publishSlow() {          // 10 Hz: encoder counts (for the CPR test)
  long tl, tr;
  portENTER_CRITICAL(&dataMux); tl = gTicksL; tr = gTicksR; portEXIT_CRITICAL(&dataMux);
  msg_ticks.x = tl; msg_ticks.y = tr; msg_ticks.z = 0;
  RCSOFTCHECK(rcl_publish(&pub_ticks, &msg_ticks, NULL));
}

void publishDiag() {          // 1 Hz: health check of the firmware
  msg_diag.x = gImuOk ? (double)gGyroVarRad : -1.0;  // gyro noise variance, -1 = no IMU
  msg_diag.y = (double)(millis() % 100000);       // Arduino clock (ms)
  msg_diag.z = (double)gLoopCount;                // loop() turns in the last second
  gLoopCount = 0;
  RCSOFTCHECK(rcl_publish(&pub_diag, &msg_diag, NULL));
}

// ═════════════════════════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════════════════════════
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Motors OFF first (safety)
  ledcAttach(M1_RPWM, PWM_FREQ, PWM_RES);
  ledcAttach(M1_LPWM, PWM_FREQ, PWM_RES);
  ledcAttach(M2_RPWM, PWM_FREQ, PWM_RES);
  ledcAttach(M2_LPWM, PWM_FREQ, PWM_RES);
  stopMotors();

  // Encoders (same as v16)
  pinMode(ENC1_A, INPUT); pinMode(ENC1_B, INPUT);
  pinMode(ENC2_A, INPUT); pinMode(ENC2_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), isr_enc1, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isr_enc2, RISING);

  // IMU: keep the robot STILL for ~8 s after power-on (LED stays OFF)
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  initIMU();

  set_microros_transports();      // USB serial 115200
  delay(500);

  xTaskCreatePinnedToCore(controlTask, "CTRL", 4096, NULL, 3, NULL, 0);
  agentState = WAITING_AGENT;
}

// ═════════════════════════════════════════════════════════════
//  LOOP: micro-ROS connection state machine + publishing
// ═════════════════════════════════════════════════════════════
void loop() {
  switch (agentState) {
    case WAITING_AGENT:
      EXECUTE_EVERY_N_MS(500,
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        agentState = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;
      );
      break;

    case AGENT_AVAILABLE:
      if (createEntities()) {
        agentState = AGENT_CONNECTED;
        setAgentOk(true);
        digitalWrite(LED_PIN, HIGH);
      } else {
        destroyEntities();
        agentState = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      // One lost ping caused a false "disconnected" (motors stopped, reconnect).
      // Now: only after 3 missed pings in a row (~3 s) we call it disconnected.
      EXECUTE_EVERY_N_MS(1000,
        if (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) { gPingMiss = 0; }
        else if (++gPingMiss >= 3) { agentState = AGENT_DISCONNECTED; gPingMiss = 0; }
      );
      if (agentState == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor, 0);      // 0 = check for /wheel_cmd, do NOT wait
        gLoopCount++;
        EXECUTE_EVERY_N_MS(20,   publishFast());
        EXECUTE_EVERY_N_MS(100,  publishSlow());
        EXECUTE_EVERY_N_MS(1000, publishDiag());
      }
      break;

    case AGENT_DISCONNECTED:
      setAgentOk(false);              // control task stops the motors at once
      destroyEntities();
      digitalWrite(LED_PIN, LOW);
      agentState = WAITING_AGENT;
      break;
  }
}
