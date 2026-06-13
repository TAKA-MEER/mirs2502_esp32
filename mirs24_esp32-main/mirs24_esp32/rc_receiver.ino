#include "config.h"

// RC各チャンネルのパルス幅（マイクロ秒）
volatile unsigned long rc_ch1_pulse_width = RC_CENTER;
volatile unsigned long rc_ch2_pulse_width = RC_CENTER;

// 割り込み用のタイムスタンプ
volatile unsigned long ch1_start_time = 0;
volatile unsigned long ch2_start_time = 0;

// 割り込みハンドラ (CH1: Steering)
void IRAM_ATTR rc_ch1_interrupt() {
  if (digitalRead(PIN_RC_CH1) == HIGH) {
    ch1_start_time = micros();
  } else {
    if (ch1_start_time > 0) {
      rc_ch1_pulse_width = micros() - ch1_start_time;
      ch1_start_time = 0;
    }
  }
}

// 割り込みハンドラ (CH2: Throttle)
void IRAM_ATTR rc_ch2_interrupt() {
  if (digitalRead(PIN_RC_CH2) == HIGH) {
    ch2_start_time = micros();
  } else {
    if (ch2_start_time > 0) {
      rc_ch2_pulse_width = micros() - ch2_start_time;
      ch2_start_time = 0;
    }
  }
}

void rc_receiver_setup() {
  pinMode(PIN_RC_CH1, INPUT);
  pinMode(PIN_RC_CH2, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_CH1), rc_ch1_interrupt, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RC_CH2), rc_ch2_interrupt, CHANGE);
}

/**
 * @brief プロポの値とROSの値を統合した速度指令を取得
 * 
 * @param lin_x [in/out] 直進速度。RC入力があれば上書きされます。
 * @param ang_z [in/out] 旋回速度。RC入力があれば上書きされます。
 */
void get_combined_vel(float &lin_x, float &ang_z) {
  // パルス幅を -1.0 〜 1.0 の範囲に正規化
  float rc_steering = (float)((int)rc_ch1_pulse_width - RC_CENTER) / 500.0;
  float rc_throttle = (float)((int)rc_ch2_pulse_width - RC_CENTER) / 500.0;

  // 範囲制限
  if (rc_steering > 1.0) rc_steering = 1.0;
  if (rc_steering < -1.0) rc_steering = -1.0;
  if (rc_throttle > 1.0) rc_throttle = 1.0;
  if (rc_throttle < -1.0) rc_throttle = -1.0;

  // 不感帯の処理
  bool rc_active = false;
  if (abs((int)rc_ch1_pulse_width - RC_CENTER) < RC_DEADBAND) {
    rc_steering = 0.0;
  } else {
    rc_active = true;
  }
  if (abs((int)rc_ch2_pulse_width - RC_CENTER) < RC_DEADBAND) {
    rc_throttle = 0.0;
  } else {
    rc_active = true;
  }

  // RC操作が有効な場合、またはROSの指令が非常に小さい場合はRCを優先（または加算/上書き）
  // ここでは「RCが動いていればRC優先」とする
  if (rc_active) {
    // 最大速度設定（例）
    const float MAX_LIN_X = 0.6; // m/s
    const float MAX_ANG_Z = 1.5; // rad/s

    lin_x = rc_throttle * MAX_LIN_X;
    ang_z = -rc_steering * MAX_ANG_Z; // 方向は実機で調整
  }
}
