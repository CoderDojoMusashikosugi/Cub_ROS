// Reference Code https://www.hackster.io/amal-shaji/differential-drive-robot-using-ros2-and-esp32-aae289

#include <Arduino.h>
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
#include <M5Unified.h>
#endif

#include <micro_ros_platformio.h>
#include <cmath>
#include <cstdint>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/string.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/twist.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/empty.h>

#ifdef CUB_TARGET_CUB4
#include <DDT_Motor_M15M06.h>
#elif defined(CUB_TARGET_MCUB)
#include <Dynamixel2Arduino.h>
#elif defined(CUB_TARGET_MCUB2)
#include <ddsm_ctrl.h>
#endif

// for control LED
#include <FastLED.h>
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
#define LED_DATA_PIN 27
#define NUM_LEDS 25
#define LANE_LED_DATA_PIN 26
#define NUM_LANE_LEDS 24

#define EMERGENCY_MONITOR (GPIO_NUM_19)
#define DISPLAY_SWITCH (GPIO_NUM_39)
#endif

#define DEBUG

// micro-ros valiable
rcl_publisher_t imu_publisher;
rcl_publisher_t wh_pos_publisher;
rcl_publisher_t debug_publisher;
rcl_publisher_t proceed_publisher;
rcl_subscription_t subscriber;
std_msgs__msg__String debug_msg;
sensor_msgs__msg__Imu imu_msg;
geometry_msgs__msg__Twist send_twist_msg;
geometry_msgs__msg__Twist remote_twist_msg;
geometry_msgs__msg__Twist subscribe_twist_msg;
std_msgs__msg__Int32MultiArray wheel_positions_msg;
std_msgs__msg__Empty empty_msg;
unsigned long prev_msg_time = 0;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t imu_timer;
rcl_init_options_t init_options; // Humble

#ifdef CUB_TARGET_CUB4
size_t domain_id = 0;


// for cub motor valiable
int16_t Speed[4];   // Speed of motor {Right,Left}
uint8_t Brake_Disable = 0; // Brake position of motor
uint8_t Brake_Enable = 0xFF;
uint8_t Acce = 2;    // Acceleration of motor
uint8_t Brake_P = 0; // Brake position of motor
uint8_t ID = 1;      // ID of Motor (default:1)
uint8_t brake = Brake_Disable;
const int16_t POS_MAX = 32767; //車輪のエンコーダーの最大値
Receiver Receiv[4]; // 0:rear left, 1:front right, 2:front left, 3:rear right
// M5Stackのモジュールによって対応するRX,TXのピン番号が違うためM5製品とRS485モジュールに対応させてください
auto motor_handler = MotorHandler(33, 23); // Cub4 ATOM(33, 23) Cub1 RX,TX ATOM(32, 26) DDSM210 ATOM S3(2,1)

volatile uint16_t front_right_wheel_position = 0;
volatile uint16_t rear_right_wheel_position = 0;
volatile uint16_t front_left_wheel_position = 0;
volatile uint16_t rear_left_wheel_position = 0;

int last_num_sign[2] = {0,0};
const int16_t SPEED_MAX = 115;  //DDSM115 115rpm = max11
const int16_t SPEED_MIN = -115;

#elif defined(CUB_TARGET_MCUB) || defined(CUB_TARGET_MCUB2)

#ifdef CUB_TARGET_MCUB
size_t domain_id = 1; // ros Domain ID
// for dynamixel valiable
/* DRIVE_MODE*/
const uint8_t ADDR_DRIVE_MODE = 10;
const uint8_t NORMAL_MODE = 0;
const uint8_t REVERSE_MODE = 1;
HardwareSerial& DXL_SERIAL  = Serial2; // 使うシリアル系統
Dynamixel2Arduino dxl;
const uint8_t RX_SERVO = 23;
const uint8_t TX_SERVO = 33;
const float DXL_PROTOCOL_VERSION = 2.0; //プロトコルのバージョン
const uint8_t DXL1_ID = 1;
const uint8_t DXL2_ID = 2;

#elif defined(CUB_TARGET_MCUB2)
size_t domain_id = 0; // ros Domain ID
constexpr uint8_t DDSM_LEFT_ID = 1; // 左モータのDDSM210 ID
constexpr uint8_t DDSM_RIGHT_ID = 2;  // 右モータのDDSM210 ID
constexpr uint8_t DDSM_RX_PIN = 18; // DDSM210のRXピン番号
constexpr uint8_t DDSM_TX_PIN = 19; // DDSM210のTXピン番号
constexpr int DDSM_LEFT_FORWARD_SIGN = 1; // 左モータの前進方向の符号
constexpr int DDSM_RIGHT_FORWARD_SIGN = -1; // 右モータの前進方向の符号
constexpr int16_t DDSM_MAX_COMMAND = 1000;  // DDSM210の最大速度指令値
constexpr uint8_t DDSM_VELOCITY_ACCELERATION = 5;  // DDSM210の速度指令時の加速度設定値
constexpr uint8_t DDSM_VELOCITY_MODE = 0x02;  // DDSM210の速度モードの値
constexpr uint8_t DDSM_ERROR_MASK = 0x12; // DDSM210のエラーコードのマスク値
constexpr uint8_t DDSM_MODE_SWITCH_RETRIES = 3; // モード切替のリトライ回数
constexpr uint16_t DDSM_MODE_SWITCH_VERIFY_DELAY_MS = 20; // モード切替後のモード確認までの待機時間(ms)
constexpr uint8_t DDSM_FEEDBACK_FAILURE_LIMIT = 5;  // control_motor 30ms周期で約150ms
HardwareSerial& DDSM_SERIAL = Serial1;  // DDSM210用のシリアルポート
DDSM_CTRL ddsm; // DDSM210用の制御クラスのインスタンス
bool send_ddsm_velocity_command(uint8_t motor_id, int16_t command); // DDSM210に速度指令を送信する関数の宣言

struct DdsmWheelPosition {
  int64_t previous_native_count = 0;
  int64_t accumulated_count = 0;
  uint32_t previous_time_ms = 0;
  uint32_t rejected_count = 0;  // 診断用: 物理的に不可能と判定して捨てた差分の回数
  uint32_t corrected_count = 0;  // 診断用: 1周分(32768)を補正して採用した回数
  bool initialized = false;
};

DdsmWheelPosition left_ddsm_position;
DdsmWheelPosition right_ddsm_position;
bool ddsm_initialized = false;
bool ddsm_mode_verified = false;
bool ddsm_mode_warning_reported = false;
uint8_t ddsm_feedback_failure_count = 0;
bool ddsm_command_feedback_error = false;
bool ddsm_command_error_reported = false;
bool ddsm_position_feedback_error = false;
bool ddsm_position_error_reported = false;
#endif
#endif

// Mutexの宣言
volatile SemaphoreHandle_t mutex;
volatile SemaphoreHandle_t uros_mutex;
// タイマーのハンドル
TimerHandle_t motorControlTimer;

unsigned long lastCallTime = 0; // 前回の呼び出し時刻を保存する変数

enum uros_states {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} uros_state;

volatile enum robo_modes{
  EMERGENCY,
  IDLE,
  REMOTE_CTRL,
  AUTONOMOUS
} robo_mode;


#define EXECUTE_EVERY_N_MS(MS, X)      \
  do {                                 \
    static volatile int64_t init = -1; \
    if (init == -1) {                  \
      init = uxr_millis();             \
    }                                  \
    if (uxr_millis() - init > MS) {    \
      X;                               \
      init = uxr_millis();             \
    }                                  \
  } while (0)

// for LED valiable
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
CRGB leds[NUM_LEDS];
CRGB lane_led[NUM_LANE_LEDS];
#endif

// for PS5 valiable
#include <ps5Controller.h>
// #include <EspEasyTask.h>

void connect_dualsense(){
// ps5.begin("4C:B9:9B:98:1E:9B"); //replace with your MAC address
// ps5.begin("4C:B9:9B:64:76:1A"); //replace with your MAC address
  ps5.begin("50:EE:32:33:DB:18"); //replace with your MAC address
}

void debug_message(const char* format, ...);

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop(temp_rc);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// Error handle loop
void error_loop(rcl_ret_t temp_rc) {
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  leds[24] = CRGB::Red;
  FastLED.show();
#endif
  vTaskDelay(1000 / portTICK_PERIOD_MS);

  rcl_reset_error();
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  leds[24] = CRGB::Black;
  FastLED.show();
#endif
}

void IRAM_ATTR set_emergency(){
  robo_mode = EMERGENCY;
}

volatile bool dsp_sw_pushed = false;
void IRAM_ATTR set_pushed(){
    // 現在時刻を取得
  unsigned long currentTime = millis();
  unsigned long elapsedTime = currentTime - lastCallTime;
  if (elapsedTime > 50) {
    dsp_sw_pushed = true;
    lastCallTime = currentTime;
  }
}

// デバッグメッセージを出力する関数
char message_buffer[255];
void debug_message(const char* format, ...) {
  #ifdef DEBUG
  va_list args;
  va_start(args, format);
  vsnprintf(message_buffer, sizeof(message_buffer), format, args);
  va_end(args);

  // ROSトピックにパブリッシュ
  debug_msg.data.data = message_buffer;
  debug_msg.data.size = strlen(message_buffer);
  debug_msg.data.capacity = sizeof(message_buffer);
  RCSOFTCHECK(rcl_publish(&debug_publisher, &debug_msg, NULL));
  #endif
}

#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
void imu_timer_callback(rcl_timer_t * imu_timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);

  if (imu_timer != NULL) {
    float linear_acceleration_x = 0.0;
    float linear_acceleration_y = 0.0;
    float linear_acceleration_z = 0.0;
    float angular_velocity_x = 0.0;
    float angular_velocity_y = 0.0;
    float angular_velocity_z = 0.0;

    M5.Imu.getGyroData(&angular_velocity_x, &angular_velocity_y, &angular_velocity_z);
    M5.Imu.getAccelData(&linear_acceleration_x, &linear_acceleration_y, &linear_acceleration_z);

    imu_msg.linear_acceleration.x = linear_acceleration_x;
    imu_msg.linear_acceleration.y = linear_acceleration_y;
    imu_msg.linear_acceleration.z = linear_acceleration_z;
    imu_msg.angular_velocity.x = angular_velocity_x;
    imu_msg.angular_velocity.y = angular_velocity_y;
    imu_msg.angular_velocity.z = angular_velocity_z;

    RCSOFTCHECK(rcl_publish(&imu_publisher, &imu_msg, NULL));
  }
}
#endif

#ifdef CUB_TARGET_CUB4
// RS485半二重通信で1台分のモーター制御コマンドを送信し、CRC8とIDを検証して応答を受信する
bool control_motor_verified(int16_t speed, uint8_t motor_id, uint8_t acce, uint8_t brake_p, Receiver* receiver) {
  uint8_t tx[10];
  uint16_t raw_speed = static_cast<uint16_t>(speed);
  tx[0] = motor_id;
  tx[1] = 0x64;
  tx[2] = raw_speed >> 8;
  tx[3] = raw_speed & 0x00FF;
  tx[4] = 0;
  tx[5] = 0;
  tx[6] = acce;
  tx[7] = brake_p;
  tx[8] = 0;
  tx[9] = motor_handler.CRC8_Table(tx, 9);

  for (int attempt = 0; attempt < 2; ++attempt) {
    // 送信前に残留ゴミバイトをクリアしてフレームずれを防ぐ
    while (Serial2.available() > 0) {
      Serial2.read();
    }

    Serial2.write(tx, sizeof(tx));
    Serial2.flush();

    uint8_t rx[10];
    size_t idx = 0;
    const unsigned long start_us = micros();
    // 115200bpsで10バイト応答は通常2~3ms程度で完了するため、最大6ms待機
    while (idx < sizeof(rx) && (micros() - start_us) < 6000) {
      if (Serial2.available() > 0) {
        rx[idx++] = static_cast<uint8_t>(Serial2.read());
      } else {
        delayMicroseconds(100);
      }
    }

    if (idx == sizeof(rx)) {
      const uint8_t expected_crc = motor_handler.CRC8_Table(rx, 9);
      const uint16_t pos = (static_cast<uint16_t>(rx[6]) << 8) | rx[7];
      if (rx[0] == motor_id && rx[9] == expected_crc && pos <= static_cast<uint16_t>(POS_MAX)) {
        receiver->ID = rx[0];
        receiver->BMode = rx[1];
        receiver->ECurru = (static_cast<uint16_t>(rx[2]) << 8) | rx[3];
        receiver->BSpeed = static_cast<int16_t>((static_cast<uint16_t>(rx[4]) << 8) | rx[5]);
        receiver->Position = pos;
        receiver->ErrCode = rx[8];
        return true;
      }
    }
    // リトライ前にバスが落ち着くのを少し待つ
    delayMicroseconds(500);
  }
  return false;
}

void motor_exec(){
  if (xSemaphoreTake(mutex, pdMS_TO_TICKS(100))) {
    for(int i=0;i<4;i++){
      const uint8_t motor_id = i + 1;
      if (control_motor_verified(Speed[i], motor_id, Acce, brake, &Receiv[i])) {
        // Speed[0]:right_front(ID1), Speed[1]:left_front(ID2), Speed[2]:right_rear(ID3), Speed[3]:left_rear(ID4)
        switch (motor_id)
        {
        case 1:
          front_right_wheel_position = Receiv[i].Position;
          break;
        case 2:
          front_left_wheel_position = Receiv[i].Position;
          break;
        case 3:
          rear_right_wheel_position = Receiv[i].Position;
          break;
        case 4:
          rear_left_wheel_position = Receiv[i].Position;
          break;
        default:
          break;
        }
      }
      // RS485半二重のバス切替マージン
      delayMicroseconds(500);
    }
    xSemaphoreGive(mutex);
  }
}

void motor_stop(){
  Speed[0]=Speed[2]=0;
  Speed[1]=Speed[3]=0;
  brake = Brake_Disable;
  motor_exec();
}

void motor_brake(){
  Speed[0]=Speed[2]=0;
  Speed[1]=Speed[3]=0;
  brake = Brake_Enable;
  motor_exec();
}

unsigned int vehicle_stop_exe_count = 0;
void vehicle_run(int right, int left){
  Speed[0]=Speed[2]=-right;
  Speed[1]=Speed[3]=left;
  if(vehicle_stop_exe_count > 10) {
    brake = Brake_Enable;
  } else {
    brake = Brake_Disable;
  }
  motor_exec();
  // if((right == 0) && (left == 0)) {
  //   ++vehicle_stop_exe_count;
  // } else {
  //   vehicle_stop_exe_count = 0;
  // }
} 

void vehicle_run(int left_rear, int right_front, int left_front, int right_rear){
  // Speed[0]=left_rear;
  // Speed[1]=-right_front;
  // Speed[2]=left_front;
  // Speed[3]=-right_rear;

  Speed[0]=-right_front;
  Speed[1]=left_front;
  Speed[2]=-right_rear;
  Speed[3]=left_rear;

  if(vehicle_stop_exe_count > 10) {
    brake = Brake_Enable;
  } else {
    brake = Brake_Disable;
  }
  motor_exec();
  // if((right == 0) && (left == 0)) {
  //   ++vehicle_stop_exe_count;
  // } else {
  //   vehicle_stop_exe_count = 0;
  // }
} 

int16_t get_max_motor_speed()
{
  int16_t max_speed = 0;
  for(int i=0;i<4;i++){
    if (max_speed < abs(Receiv[i].BSpeed)) max_speed = abs(Receiv[i].BSpeed);
  }
  return max_speed;
}

void emergency_stop() {
  robo_mode = EMERGENCY;
  leds[4] = CRGB::Red;
  fill_solid(lane_led, NUM_LANE_LEDS, CRGB::Red);
  FastLED.show();
  // モータ回転状態でbrakeを入れると、大電流が流れるため安全に停止する
  while (get_max_motor_speed() > 10) {
    vehicle_run(0, 0);  
  }
  motor_brake();
}

#elif defined(CUB_TARGET_MCUB)
void initialize_dynamixel() {
    // initialize dynamixel
  DXL_SERIAL.begin(57600, SERIAL_8N1, RX_SERVO, TX_SERVO);
  dxl = Dynamixel2Arduino(DXL_SERIAL); //Dynamixel用ライブラリのインスタンス化
  dxl.begin(57600); // デフォルトのbaudrate. 必要に応じてサーボの設定にあわせる.
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);
  leds[5] = CRGB::White;
  FastLED.show();
  
  if (dxl.ping(DXL1_ID) &&  dxl.ping(DXL2_ID)) {
    leds[5] = CRGB::Green;
  } else {
    leds[5] = CRGB::Red;
  }
  delay(5);


  if (dxl.torqueOff(DXL1_ID)){
    leds[5] = CRGB::Red;
  } else {
    leds[5] = CRGB::Green;
  }
  FastLED.show();
  delay(5);
  
  if (!dxl.write(DXL1_ID, ADDR_DRIVE_MODE, (uint8_t*)&REVERSE_MODE, 1)){
    leds[6] = CRGB::Red;
  } else {
    leds[6] = CRGB::Green;
  }
  delay(5);

  if (!dxl.setOperatingMode(DXL1_ID, OP_VELOCITY)){
    leds[7] = CRGB::Red;
  } else {
    leds[7] = CRGB::Green;
  }
  FastLED.show();
  delay(5);
  
  if (!dxl.torqueOn(DXL1_ID)) {
    leds[8] = CRGB::Red;
  } else {
    leds[8] = CRGB::Green;
  }
  FastLED.show();
  delay(5);

  if (!dxl.torqueOff(DXL2_ID)){
    leds[10] = CRGB::Red;
  } else {
    leds[10] = CRGB::Green;
  }
  FastLED.show();
  delay(5);
  
  if (!dxl.write(DXL2_ID, ADDR_DRIVE_MODE, (uint8_t*)&NORMAL_MODE, 1)){
    leds[11] = CRGB::Red;
  } else {
    leds[11] = CRGB::Green;
  }
  delay(5);

  if (!dxl.setOperatingMode(DXL2_ID, OP_VELOCITY)) {
    leds[12] = CRGB::Red;
  } else {
    leds[12] = CRGB::Green;
  }
  FastLED.show();
  delay(5);

  if (!dxl.torqueOn(DXL2_ID)) {
    leds[13] = CRGB::Red;
  } else {
    leds[13] = CRGB::Green;
  }
  delay(5);
}
#elif defined(CUB_TARGET_MCUB2)
bool set_ddsm_velocity_mode(uint8_t motor_id) {
  for (uint8_t attempt = 0; attempt < DDSM_MODE_SWITCH_RETRIES; ++attempt) {
    ddsm.ddsm_change_mode(motor_id, DDSM_VELOCITY_MODE);
    delay(DDSM_MODE_SWITCH_VERIFY_DELAY_MS);
    ddsm.ddsm_get_mode(motor_id);
    if (ddsm.last_feedback_ok == 1 && ddsm.ddsm_mode == DDSM_VELOCITY_MODE) {
      return true;
    }
    delay(TIME_BETWEEN_CMD);
  }
  return false;
}

bool set_ddsm_velocity_modes() {
  const bool left_ready = set_ddsm_velocity_mode(DDSM_LEFT_ID);
  delay(TIME_BETWEEN_CMD);
  const bool right_ready = set_ddsm_velocity_mode(DDSM_RIGHT_ID);
  return left_ready && right_ready;
}

void initialize_ddsm210() {
  DDSM_SERIAL.begin(DDSM_BAUDRATE, SERIAL_8N1, DDSM_RX_PIN, DDSM_TX_PIN);
  ddsm.pSerial = &DDSM_SERIAL;
  ddsm.set_ddsm_type(TYPE_DDSM210);
  ddsm.clear_ddsm_buffer();

  // DDSM_DDSM210と同様に、モード確認に失敗しても速度0指令の周期送信を続ける。
  ddsm_initialized = true;
  ddsm_mode_verified = set_ddsm_velocity_modes();
  delay(TIME_BETWEEN_CMD);
  send_ddsm_velocity_command(DDSM_LEFT_ID, 0);
  delay(TIME_BETWEEN_CMD);
  send_ddsm_velocity_command(DDSM_RIGHT_ID, 0);
  // MCUB2にはオンボードLEDがないため、DDSM状態のLED表示は行わない。
  // if (!left_stopped || !right_stopped) {
  //   leds[5] = CRGB::Red;
  // } else {
  //   leds[5] = ddsm_mode_verified ? CRGB::Green : CRGB::Yellow;
  // }
  // FastLED.show();
}

bool update_ddsm_wheel_position(uint8_t motor_id, int forward_sign,
                                DdsmWheelPosition& tracker, int32_t& output) {
  ddsm.ddsm_get_info(motor_id);
  if (ddsm.last_feedback_ok != 1) {
    return false;
  }

  const int64_t native_count = static_cast<int64_t>(ddsm.mileage) * 32768LL + ddsm.ddsm_pos;
  const uint32_t now = millis();
  if (!tracker.initialized) {
    tracker.previous_native_count = native_count;
    tracker.previous_time_ms = now;
    tracker.initialized = true;
  } else {
    const uint32_t elapsed_ms = now - tracker.previous_time_ms;
    const int64_t delta = native_count - tracker.previous_native_count;
    tracker.previous_native_count = native_count;
    tracker.previous_time_ms = now;

    const double physically_possible_delta =
        (DDSM_MAX_COMMAND / 10.0) * 32768.0 * elapsed_ms / 60000.0 * 1.5 + 1024.0;
    const auto within_limit = [&](int64_t d) {
      return d <= physically_possible_delta && d >= -physically_possible_delta;
    };

    // 実機で、mileage と ddsm_pos の更新タイミングのずれにより、1周(32768)ずれた値が返ることを確認した
    // (周回の境目で差分が +約36000 → -約29000 と対で出る)。
    // 差分が上限を超え、かつ1周分を引く/足すと上限内に収まる場合だけ、1周分を補正して採用する。
    int64_t used_delta = delta;
    bool accepted = elapsed_ms <= 1000 && within_limit(delta);
    if (!accepted && elapsed_ms <= 1000) {
      const int64_t revs = (delta > 0) ? 1 : -1;
      const int64_t corrected = delta - revs * 32768LL;
      if (within_limit(corrected)) {
        used_delta = corrected;
        accepted = true;
        tracker.corrected_count++;
      }
    }

    if (accepted) {
      tracker.accumulated_count += used_delta * forward_sign;
    } else {
      // 診断用: 捨てた差分を mros_debug_topic に出す(動作は変えない)。
      tracker.rejected_count++;
      debug_message("DDSM id=%u rejected delta=%lld elapsed=%lums limit=%.0f total=%lu",
                    static_cast<unsigned>(motor_id), static_cast<long long>(delta),
                    static_cast<unsigned long>(elapsed_ms), physically_possible_delta,
                    static_cast<unsigned long>(tracker.rejected_count));
    }
  }

  const uint32_t wrapped_count = static_cast<uint32_t>(tracker.accumulated_count);
  output = wrapped_count <= INT32_MAX
               ? static_cast<int32_t>(wrapped_count)
               : static_cast<int32_t>(static_cast<int64_t>(wrapped_count) - 4294967296LL);
  return true;
}

bool send_ddsm_velocity_command(uint8_t motor_id, int16_t command) {
  ddsm.ddsm_ctrl(motor_id, command, DDSM_VELOCITY_ACCELERATION, 0);
  return ddsm.last_feedback_ok == 1 &&
         (ddsm.fault_code & DDSM_ERROR_MASK) == 0;
}

// ID1とID2への指令が交互に続くと、ID1が応答しなくなる現象への対処(実機の切り分け試験で確認)。
// 実在しないID宛のフレームを応答待ちなしで1つ挟むと、ID1が正常に応答する。
constexpr uint8_t DDSM_DUMMY_ID = 5;
void send_ddsm_dummy_frame() {
  uint8_t pkt[10] = {DDSM_DUMMY_ID, 0x64, 0, 0, 0x01, 0x02, DDSM_VELOCITY_ACCELERATION, 0, 0, 0};
  uint8_t crc = 0;
  for (int i = 0; i < 9; i++) {
    crc ^= pkt[i];
    for (int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0x8C : crc >> 1;
  }
  pkt[9] = crc;
  DDSM_SERIAL.write(pkt, sizeof(pkt));
  DDSM_SERIAL.flush();
  delay(2);
  while (DDSM_SERIAL.available() > 0) DDSM_SERIAL.read();
}

void set_ddsm_position_fault(const char* message) {
  if (!ddsm_position_feedback_error) {
    // MCUB2にはオンボードLEDがないため、LED表示は行わない。
    ddsm_position_feedback_error = true;
  }
  if (uros_state == AGENT_CONNECTED && !ddsm_position_error_reported) {
    debug_message(message);
    ddsm_position_error_reported = true;
  }
}

void clear_ddsm_position_fault() {
  if (!ddsm_position_feedback_error) {
    return;
  }
  // MCUB2にはオンボードLEDがないため、LED表示は行わない。
  ddsm_position_feedback_error = false;
  if (uros_state == AGENT_CONNECTED && ddsm_position_error_reported) {
    debug_message("DDSM210 position feedback recovered");
  }
  ddsm_position_error_reported = false;
}
#endif

// caluclate velocity for each dinamixel from twist value
#ifdef CUB_TARGET_CUB4
const float cub_d = 110;  // [mm] distance between center and wheel
const float wheel_base = 180; // [mm] distance between front and rear wheel
float motor_vel_unit = 1;  //[rpm]
const float diameter = 150; // [mm] diameter of wheel
uint16_t l_motor_pos = 0;
uint16_t r_motor_pos = 0;
#elif defined(CUB_TARGET_MCUB)
const float cub_d = 62.5;  // [mm] distance between center and wheel
const float motor_vel_unit = 0.229;  //[rpm]
const float diameter = 40; // [mm] diameter of wheel
const float ang_res = 0.088; // [deg/pluse] motor pluse resolution
int32_t l_motor_pos = 0;
int32_t r_motor_pos = 0;
#elif defined(CUB_TARGET_MCUB2)
const float cub_d = 76.0;  // [mm] distance between center and wheel
const float motor_vel_unit = 0.1;  //[rpm/count]
const float diameter = 72.6; // [mm] diameter of wheel
const float ang_res = 360.0 / 32768.0; // [deg/count] DDSM210 position resolution
int32_t l_motor_pos = 0;
int32_t r_motor_pos = 0;
#endif

geometry_msgs__msg__Twist vehicle_stop_msg() {
  geometry_msgs__msg__Twist twist_msg;
  twist_msg.linear.x = 0;
  twist_msg.linear.y = 0;
  twist_msg.linear.z = 0;
  twist_msg.angular.x = 0;
  twist_msg.angular.y = 0;
  twist_msg.angular.z = 0;
  return twist_msg;
}

void wh_pos_timer_callback() {
  
    // メッセージデータの設定
#ifdef CUB_TARGET_CUB4
  // if (xSemaphoreTake(mutex, pdMS_TO_TICKS(100))) {
    wheel_positions_msg.data.data[0] = static_cast<int32_t>(rear_left_wheel_position);
    wheel_positions_msg.data.data[1] = static_cast<int32_t>(rear_right_wheel_position);
    wheel_positions_msg.data.data[2] = static_cast<int32_t>(front_left_wheel_position);
    wheel_positions_msg.data.data[3] = static_cast<int32_t>(front_right_wheel_position);
  //   xSemaphoreGive(mutex);
  // }
  
#elif defined(CUB_TARGET_MCUB)
  int32_t right_wheel_position;
  int32_t left_wheel_position;
  if (xSemaphoreTake(mutex, pdMS_TO_TICKS(10))) {
    while(DXL_SERIAL.available() > 0){
      DXL_SERIAL.read();
    }
    right_wheel_position = dxl.getPresentPosition(DXL1_ID);
    vTaskDelay(5 / portTICK_PERIOD_MS);
    left_wheel_position = dxl.getPresentPosition(DXL2_ID);
    vTaskDelay(5 / portTICK_PERIOD_MS);
    xSemaphoreGive(mutex);
  } else {
    return;
  }
  wheel_positions_msg.data.data[0] = left_wheel_position;
  wheel_positions_msg.data.data[1] = right_wheel_position;

#elif defined(CUB_TARGET_MCUB2)
  if (!ddsm_initialized) {
    return;
  }
  if (!xSemaphoreTake(mutex, pdMS_TO_TICKS(100))) {
    set_ddsm_position_fault("DDSM210 position mutex timeout");
    return;
  }
  send_ddsm_dummy_frame();
  delay(TIME_BETWEEN_CMD);
  const bool left_valid = update_ddsm_wheel_position(
      DDSM_LEFT_ID, DDSM_LEFT_FORWARD_SIGN, left_ddsm_position, l_motor_pos);
  delay(TIME_BETWEEN_CMD);
  const bool right_valid = update_ddsm_wheel_position(
      DDSM_RIGHT_ID, DDSM_RIGHT_FORWARD_SIGN, right_ddsm_position, r_motor_pos);
  xSemaphoreGive(mutex);
  if (!left_valid || !right_valid) {
    set_ddsm_position_fault("DDSM210 position feedback failed");
    return;
  }
  clear_ddsm_position_fault();
  wheel_positions_msg.data.data[0] = l_motor_pos;
  wheel_positions_msg.data.data[1] = r_motor_pos;
#endif

  // メッセージのパブリッシュ
  // 失敗しても待たない（モータータスクを止めないため）。失敗中は LED 24 を赤にし、loop() の定期 show で表示する
  rcl_ret_t wheel_positions_publish_result = RCL_RET_ERROR;
  if (xSemaphoreTake(uros_mutex, pdMS_TO_TICKS(20))) {
    if (uros_state == AGENT_CONNECTED) {
      wheel_positions_publish_result = rcl_publish(&wh_pos_publisher, &wheel_positions_msg, NULL);
    }
    xSemaphoreGive(uros_mutex);
  }
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  leds[24] = (wheel_positions_publish_result == RCL_RET_OK) ? CRGB::Black : CRGB::Red;
#else
  (void)wheel_positions_publish_result;
#endif
}

void control_motor(const geometry_msgs__msg__Twist* arg_twist) {
  double r_vel_m = arg_twist->linear.x + cub_d * arg_twist->angular.z / 1000.0; // [m/s]
  double l_vel_m = arg_twist->linear.x - cub_d * arg_twist->angular.z / 1000.0; // [m/s]
  double r_vel_r = r_vel_m / (diameter / 1000.0 / 2.0); // [rad/s]
  double l_vel_r = l_vel_m / (diameter / 1000.0 / 2.0); // [rad/s]

  #ifdef CUB_TARGET_CUB4
  int r_goal_vel = (int)(r_vel_r / (2 * M_PI) * 60.0 / motor_vel_unit); // right goal velocity[rpm] # TODO: check whether need to add dvidid by motor_velocity_unit
  int l_goal_vel = (int)(l_vel_r / (2 * M_PI) * 60.0 / motor_vel_unit); // left goal velocity[rpm]

  double rf_goal_vel_m_s = arg_twist->linear.x + (cub_d+wheel_base)/1000.0 * arg_twist->angular.z; // [m/s]
  double lf_goal_vel_m_s = arg_twist->linear.x - (cub_d+wheel_base)/1000.0 * arg_twist->angular.z; // [m/s]
  double rf_goal_vel_r = rf_goal_vel_m_s / (diameter / 1000.0 / 2.0); // [rad/s]
  double lf_goal_vel_r = lf_goal_vel_m_s / (diameter / 1000.0 / 2.0); // [rad/s]

  int rf_goal_vel = (int)(rf_goal_vel_r / (2 * M_PI) * 60.0 / motor_vel_unit);
  int lf_goal_vel = (int)(lf_goal_vel_r / (2 * M_PI) * 60.0 / motor_vel_unit);
  
  vehicle_run(l_goal_vel, rf_goal_vel, lf_goal_vel, r_goal_vel);
 
  #elif defined(CUB_TARGET_MCUB)
  int32_t r_goal_vel = (int32_t)(r_vel_r / (2 * M_PI) * 60.0 / motor_vel_unit); // right goal velocity
  int32_t l_goal_vel = (int32_t)(l_vel_r / (2 * M_PI) * 60.0 / motor_vel_unit); // left goal velocity

  if (xSemaphoreTake(mutex, pdMS_TO_TICKS(10))) {
    dxl.setGoalVelocity(DXL1_ID, r_goal_vel);
    delay(5);
    dxl.setGoalVelocity(DXL2_ID, l_goal_vel);
    delay(5);
    xSemaphoreGive(mutex);
  #ifdef DEBUG
    if (arg_twist->linear.x > 0) {
      leds[7] = CRGB::Blue;
      leds[17] = CRGB::Black;
    } else if (arg_twist->linear.x < 0) {
      leds[7] = CRGB::Black;
      leds[17] = CRGB::Blue;
    } else {
      leds[7] = CRGB::Black;
      leds[17] = CRGB::Black;
    }

    if (arg_twist->angular.z > 0) {
      leds[11] = CRGB::Blue;
      leds[13] = CRGB::Black;
    } else if (arg_twist->angular.z < 0) {
      leds[11] = CRGB::Black;
      leds[13] = CRGB::Blue;
    } else {
      leds[11] = CRGB::Black;
      leds[13] = CRGB::Black;
    }
    FastLED.show();
  #endif // DEBUG
  }
  #elif defined(CUB_TARGET_MCUB2)
  if (uros_state == AGENT_CONNECTED && !ddsm_mode_verified && !ddsm_mode_warning_reported) {
    debug_message("DDSM210 velocity mode not verified; commands continue");
    ddsm_mode_warning_reported = true;
  }
  if (ddsm_initialized && xSemaphoreTake(mutex, pdMS_TO_TICKS(10))) {
    double l_goal_vel_rpm = l_vel_r / (2.0 * M_PI) * 60.0;
    double r_goal_vel_rpm = r_vel_r / (2.0 * M_PI) * 60.0;
    if (!std::isfinite(l_goal_vel_rpm) || !std::isfinite(r_goal_vel_rpm)) {
      l_goal_vel_rpm = 0.0;
      r_goal_vel_rpm = 0.0;
    }

    const double peak_rpm = std::fmax(std::fabs(l_goal_vel_rpm), std::fabs(r_goal_vel_rpm));
    if (peak_rpm > DDSM_MAX_COMMAND * motor_vel_unit) {
      const double scale = (DDSM_MAX_COMMAND * motor_vel_unit) / peak_rpm;
      l_goal_vel_rpm *= scale;
      r_goal_vel_rpm *= scale;
    }

    const int16_t l_goal_vel = static_cast<int16_t>(
        std::lround(l_goal_vel_rpm / motor_vel_unit * DDSM_LEFT_FORWARD_SIGN)); // DDSM210 command [0.1 rpm/count]
    const int16_t r_goal_vel = static_cast<int16_t>(
        std::lround(r_goal_vel_rpm / motor_vel_unit * DDSM_RIGHT_FORWARD_SIGN)); // DDSM210 command [0.1 rpm/count]
    if (ddsm_command_feedback_error) {
      send_ddsm_dummy_frame();
      delay(TIME_BETWEEN_CMD);
      const bool left_stop_ok = send_ddsm_velocity_command(DDSM_LEFT_ID, 0);
      delay(TIME_BETWEEN_CMD);
      const bool right_stop_ok = send_ddsm_velocity_command(DDSM_RIGHT_ID, 0);
      if (l_goal_vel == 0 && r_goal_vel == 0 && left_stop_ok && right_stop_ok) {
        // モーター電源再投入などでモードが戻っている可能性があるため再設定する。
        delay(TIME_BETWEEN_CMD);
        ddsm_mode_verified = set_ddsm_velocity_modes();
        ddsm_mode_warning_reported = false;
        ddsm_command_feedback_error = false;
        ddsm_feedback_failure_count = 0;
        if (uros_state == AGENT_CONNECTED && ddsm_command_error_reported) {
          debug_message("DDSM210 velocity feedback recovered");
        }
        ddsm_command_error_reported = false;
      }
    } else {
      send_ddsm_dummy_frame();
      delay(TIME_BETWEEN_CMD);
      const bool left_ok = send_ddsm_velocity_command(DDSM_LEFT_ID, l_goal_vel);
      delay(TIME_BETWEEN_CMD);
      const bool right_ok = send_ddsm_velocity_command(DDSM_RIGHT_ID, r_goal_vel);
      if (left_ok && right_ok) {
        ddsm_feedback_failure_count = 0;
      } else if (++ddsm_feedback_failure_count >= DDSM_FEEDBACK_FAILURE_LIMIT) {
        send_ddsm_velocity_command(DDSM_LEFT_ID, 0);
        delay(TIME_BETWEEN_CMD);
        send_ddsm_velocity_command(DDSM_RIGHT_ID, 0);
        ddsm_command_feedback_error = true;
        if (uros_state == AGENT_CONNECTED && !ddsm_command_error_reported) {
          debug_message("DDSM210 velocity feedback failed; zero commands sent");
          ddsm_command_error_reported = true;
        }
      }
    }
    xSemaphoreGive(mutex);
  }
  #endif // CUB_TARGET
  if (uros_state == AGENT_CONNECTED) {
    wh_pos_timer_callback();
  }
}

void twist_callback(const void * msgin)
{
  if (msgin == NULL) return;
  prev_msg_time = millis();
}

void motor_control_loop(void *pvParameters = nullptr) 
{
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  attachInterrupt(EMERGENCY_MONITOR, set_emergency, RISING);
#endif
  // attachInterrupt(DISPLAY_SWITCH, set_pushed, FALLING);
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(50);  // 20Hz固定周期
  while(1) {
    switch (robo_mode)
    {
    case IDLE:
      send_twist_msg = vehicle_stop_msg();
      break;
    case REMOTE_CTRL:
      send_twist_msg = remote_twist_msg;
      break;
    case AUTONOMOUS:
      if (millis() - prev_msg_time > 3000) {
        robo_mode = IDLE;
        subscribe_twist_msg = vehicle_stop_msg();
      }
      send_twist_msg = subscribe_twist_msg;
      break;
    case EMERGENCY:
  #ifdef CUB_TARGET_CUB4
      emergency_stop();
  #endif
      remote_twist_msg = vehicle_stop_msg();
      subscribe_twist_msg = vehicle_stop_msg();
      send_twist_msg = vehicle_stop_msg();
      break;
    default:
      send_twist_msg = vehicle_stop_msg();
      break;
    }
    
    control_motor(&send_twist_msg);
    
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void remote_control_loop(void *pvParameters){
  // initialize PS5
  connect_dualsense();
  
  while(1) {
    if (robo_mode == EMERGENCY) {
      delay(100);
      continue;
    }
  #ifdef CUB_TARGET_CUB4
    float default_linear = 1.2;
    float default_angular = 2.0;
  #elif defined(CUB_TARGET_MCUB)
    float default_linear = 0.3;
    float default_angular = 2.0;
  #elif defined(CUB_TARGET_MCUB2)
    float default_linear = 0.3;
    float default_angular = 2.0;
  #endif
    if (ps5.isConnected()) {
      if (robo_mode == IDLE) robo_mode = REMOTE_CTRL;
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
      leds[2] = CRGB::Green;
#endif

      ps5.setLed(0, 255, 0);
      ps5.setFlashRate(100, 100);
      ps5.sendToController();
      if (ps5.Cross()) {
        remote_twist_msg = vehicle_stop_msg();
        robo_mode = EMERGENCY;
      } else if (ps5.L2()) {
        int val_LStickX = ps5.LStickX();
        int val_LStickY = ps5.LStickY();
        if (abs(val_LStickX) < 16) val_LStickX = 0;
        if (abs(val_LStickY) < 16) val_LStickY = 0;
        remote_twist_msg.linear.x = default_linear * (val_LStickY) / 127.0;
        remote_twist_msg.angular.z = - default_angular * (val_LStickX) / 127.0;
      } else if (ps5.Share() && ps5.Options()) {
        ESP.restart();
      } else if (ps5.Options()){ //自律走行モード
          robo_mode = AUTONOMOUS;
      } else if (ps5.Share()){
          robo_mode = REMOTE_CTRL; //遠隔操作モード
      } else {
        remote_twist_msg = vehicle_stop_msg();
      }
    } else {
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
      leds[2] = CRGB::Red;
#endif
    
      if (uros_state == AGENT_CONNECTED) robo_mode = AUTONOMOUS;
      else robo_mode = IDLE;
    }
    delay(100);
  }
}

bool create_entities() {
  // initialize micro-ros
  allocator = rcl_get_default_allocator();

  /* Humble */
  // create init_options
  init_options = rcl_get_zero_initialized_init_options();
  RCCHECK(rcl_init_options_init(&init_options, allocator)); 
  // Set ROS domain id
  RCCHECK(rcl_init_options_set_domain_id(&init_options, domain_id));
  // Setup support structure.
  RCCHECK(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));


  // create node
  RCCHECK(rclc_node_init_default(&node, "micro_ros_platformio_node", "", &support));

  // create debug_publisher
  RCCHECK(rclc_publisher_init_best_effort(
    &debug_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
    "mros_debug_topic"));
    
#ifdef CUB_TARGET_MCUB
  // create imu_publisher
  RCCHECK(rclc_publisher_init_best_effort(
    &imu_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "pub_imu"));
#endif

  // create wh_pos_publisher
  RCCHECK(rclc_publisher_init_best_effort(
    &wh_pos_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    "wheel_positions"));

  // create proceed_publisher
  RCCHECK(rclc_publisher_init_default(
    &proceed_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty),
    "/proceed_to_next_group"
  ));

  // create subscliber
  rmw_qos_profile_t minimum_qos = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false
  };
  RCCHECK(rclc_subscription_init(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel_atom", &minimum_qos));

#ifdef CUB_TARGET_MCUB
  // create imu_timer,
  const unsigned int timer_timeout = 1000;
  RCCHECK(rclc_timer_init_default(
    &imu_timer,
    &support,
    RCL_MS_TO_NS(timer_timeout),
    imu_timer_callback));
#endif
  
  // create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &subscribe_twist_msg, &twist_callback, ON_NEW_DATA));
#ifdef CUB_TARGET_MCUB
  // RCCHECK(rclc_executor_add_timer(&executor, &imu_timer));
#endif
 
  // select semantics
  RCCHECK(rclc_executor_set_semantics(&executor, RCLCPP_EXECUTOR));

  return true;
}

void destroy_entities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  RCSOFTCHECK(rcl_publisher_fini(&debug_publisher, &node));
#ifdef CUB_TARGET_MCUB
  RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node));
#endif
  RCSOFTCHECK(rcl_publisher_fini(&wh_pos_publisher, &node));
  RCSOFTCHECK(rcl_publisher_fini(&proceed_publisher, &node));
  RCSOFTCHECK(rcl_subscription_fini(&subscriber, &node));
#ifdef CUB_TARGET_MCUB
  RCSOFTCHECK(rcl_timer_fini(&imu_timer));
#endif
  RCSOFTCHECK(rclc_executor_fini(&executor));
  RCSOFTCHECK(rcl_node_fini(&node));
  RCSOFTCHECK(rclc_support_fini(&support));
  RCSOFTCHECK(rcl_init_options_fini(&init_options));
}

void setup() {
  robo_mode = IDLE;
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  pinMode(EMERGENCY_MONITOR, INPUT);
  // pinMode(DISPLAY_SWITCH, INPUT_PULLUP);
  gpio_pulldown_dis(EMERGENCY_MONITOR);
  // gpio_pulldown_dis(DISPLAY_SWITCH);
#endif
  
#ifdef CUB_TARGET_MCUB
  auto cfg = M5.config();
  M5.begin(cfg);
#endif

  mutex = xSemaphoreCreateMutex();
  uros_mutex = xSemaphoreCreateMutex();

  // Configure serial transport
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
  delay(2000);

  // initialize LED (MCUB2 has no onboard LED)
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  FastLED.addLeds<WS2812, LED_DATA_PIN, GRB>(leds, NUM_LEDS);
#ifdef CUB_TARGET_CUB4
  FastLED.addLeds<NEOPIXEL, LANE_LED_DATA_PIN>(lane_led, NUM_LANE_LEDS);
  FastLED.setBrightness(200);
  fill_solid(lane_led, NUM_LANE_LEDS, CRGB( 255, 255, 255));
#elif defined(CUB_TARGET_MCUB)
  FastLED.setBrightness(20);
#endif
  leds[0] = CRGB::White;
  FastLED.show();
  delay(10);
#endif

#ifdef CUB_TARGET_CUB4
  for(int i=0;i<4;i++){
    motor_handler.Control_Motor(0, i+1, Acce, Brake_P, &Receiv[i]); //4つのモーター
  }
#elif defined(CUB_TARGET_MCUB)
  initialize_dynamixel();
#elif defined(CUB_TARGET_MCUB2)
  initialize_ddsm210();
#endif

  // メッセージの初期化
  std_msgs__msg__Int32MultiArray__init(&wheel_positions_msg);
#ifdef CUB_TARGET_CUB4
  wheel_positions_msg.data.capacity = 4;
  wheel_positions_msg.data.size = 4;
  wheel_positions_msg.data.data = (int32_t*) malloc(4 * sizeof(int32_t));
#elif defined(CUB_TARGET_MCUB)
  wheel_positions_msg.data.capacity = 2;
  wheel_positions_msg.data.size = 2;
  wheel_positions_msg.data.data = (int32_t*) malloc(2 * sizeof(int32_t));
#elif defined(CUB_TARGET_MCUB2)
  wheel_positions_msg.data.capacity = 2;
  wheel_positions_msg.data.size = 2;
  wheel_positions_msg.data.data = (int32_t*) malloc(2 * sizeof(int32_t));
#endif

  xTaskCreatePinnedToCore(motor_control_loop, "motor_control_loop", 4048, NULL, 3, NULL, PRO_CPU_NUM);
  xTaskCreatePinnedToCore(remote_control_loop, "remote_control_loop", 4048, NULL, 2, NULL, APP_CPU_NUM);
}

void loop() {
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  if (digitalRead(EMERGENCY_MONITOR) == HIGH) {
  // if (false) {  // for temporary disable emergency stop
    debug_message("Emergency stop triggered");
    robo_mode = EMERGENCY;
    leds[4] = CRGB::Red;
#ifdef CUB_TARGET_CUB4
    emergency_stop();
    fill_solid(lane_led, NUM_LANE_LEDS, CRGB::Red);
#endif
    robo_mode = EMERGENCY;
    leds[4] = CRGB::Red;
    FastLED.show();
  } else {
    if ((robo_mode == EMERGENCY) && (!ps5.Cross())) robo_mode = IDLE;
  }
#else
  // mcub2は物理非常停止GPIOが未定のため、PS5のCross解放でのみ復帰する。
  if ((robo_mode == EMERGENCY) && (!ps5.Cross())) robo_mode = IDLE;
#endif

  if (robo_mode == EMERGENCY){
    delay(100);
    return;
  }

  if (robo_mode == REMOTE_CTRL) {
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
    leds[4] = CRGB::Yellow;
#endif
#ifdef CUB_TARGET_CUB4
    fill_solid(lane_led, NUM_LANE_LEDS, CRGB::Yellow);
#endif
  } else if (robo_mode == AUTONOMOUS) {
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
    if(subscribe_twist_msg.angular.y == 0.0) leds[4] = CRGB::Green;
    else leds[4] = CRGB::Yellow;
#endif
#ifdef CUB_TARGET_CUB4
    // 使ってないangularのyについて、速度指令の出所が自律なら0、手動なら0以外にする。
    if(subscribe_twist_msg.angular.y == 0.0) fill_solid(lane_led, NUM_LANE_LEDS, CRGB::Green);
    else fill_solid(lane_led, NUM_LANE_LEDS, CRGB::Yellow);
#endif
  } else if (robo_mode == IDLE) {
#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
    leds[4] = CRGB::Blue;
#endif
#ifdef CUB_TARGET_CUB4
    fill_solid(lane_led, NUM_LANE_LEDS, CRGB::Blue);
#endif
  }

  switch (uros_state) {
    case WAITING_AGENT:
      EXECUTE_EVERY_N_MS(500,
                         if (xSemaphoreTake(uros_mutex, pdMS_TO_TICKS(100))) {
                           uros_state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1))
                                       ? AGENT_AVAILABLE
                                       : WAITING_AGENT;
                           xSemaphoreGive(uros_mutex);
                         });
      break;
    case AGENT_AVAILABLE:
      if (xSemaphoreTake(uros_mutex, pdMS_TO_TICKS(500))) {
        uros_state = (true == create_entities()) ? AGENT_CONNECTED : WAITING_AGENT;
        if (uros_state == WAITING_AGENT) {
          destroy_entities();
        }
        xSemaphoreGive(uros_mutex);
      }
      break;
    case AGENT_CONNECTED:
      EXECUTE_EVERY_N_MS(1000,
                         if (xSemaphoreTake(uros_mutex, pdMS_TO_TICKS(50))) {
                           uros_state = (RMW_RET_OK == rmw_uros_ping_agent(50, 2))
                                       ? AGENT_CONNECTED
                                       : AGENT_DISCONNECTED;
                           xSemaphoreGive(uros_mutex);
                         });
      if (uros_state == AGENT_CONNECTED && xSemaphoreTake(uros_mutex, pdMS_TO_TICKS(20))) {
        RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5)));
        xSemaphoreGive(uros_mutex);
      }
      break;
    case AGENT_DISCONNECTED:
      if (xSemaphoreTake(uros_mutex, pdMS_TO_TICKS(500))) {
        destroy_entities();
        uros_state = WAITING_AGENT;
        xSemaphoreGive(uros_mutex);
      }
      break;
    default:
      break;
  }

#if defined(CUB_TARGET_CUB4) || defined(CUB_TARGET_MCUB)
  EVERY_N_MILLISECONDS(200) {
    if (uros_state == AGENT_CONNECTED) {
      leds[0] = CRGB::Green;
    } else {
      leds[0] = CRGB::Red;
    }
    FastLED.show();
  }
#endif
  // if (dsp_sw_pushed && digitalRead(DISPLAY_SWITCH == LOW)) {
  //   RCSOFTCHECK(rcl_publish(&proceed_publisher, &empty_msg, NULL))
  //   dsp_sw_pushed = false;
  // }

  delay(50);
}
