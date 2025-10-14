#include <Servo.h>

// 핀 설정 (사용자 하드웨어에 맞게 조정됨)
const uint8_t PIN_TRIG  = 12;   // 초음파 센서 Trig
const uint8_t PIN_ECHO  = 13;   // 초음파 센서 Echo
const uint8_t PIN_SERVO = 10;   // 서보 모터 신호
const uint8_t PIN_LED   = 9;    // 범위 안(18~36cm)일 때 LED 켜짐

// 거리 범위 및 필터 설정
const float DIST_MIN = 18.0f;    // 18cm 이하 → 0도
const float DIST_MAX = 36.0f;    // 36cm 이상 → 180도
const float EMA_ALPHA = 0.25f;   // EMA 필터 강도 (0~1, 작을수록 부드럽게)

// 서보 펄스 보정 (MG90S 기준)
const int DUTY_MIN = 600;    // 0도에 해당하는 펄스 폭
const int DUTY_NEU = 1500;   // 90도 기준
const int DUTY_MAX = 2400;   // 180도에 해당하는 펄스 폭

Servo myservo;

float dist_raw = 0.0f;
float dist_ema = NAN;
int angle_deg = 90;

// 초음파 센서 거리 측정 함수 (단위: cm)
float readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 30000UL); // 타임아웃 30ms
  if (duration == 0) return -1.0f;  // 실패 시 -1 반환
  return (float)duration / 58.0f;   // 거리(cm)
}

// 범위 제한 함수 (18~36cm로 클램프)
bool clampRange(float& d) {
  if (d < 0) return false;
  bool inRange = (d >= DIST_MIN && d <= DIST_MAX);
  if (d < DIST_MIN) d = DIST_MIN;
  if (d > DIST_MAX) d = DIST_MAX;
  return inRange;
}

// 거리 → 각도 변환 (0~180도)
int distToAngle(float d) {
  float t = (d - DIST_MIN) / (DIST_MAX - DIST_MIN);
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return (int)lroundf(t * 180.0f);
}

// 각도 → 마이크로초 단위 서보 펄스 변환
int angleToMicros(int deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  return map(deg, 0, 180, DUTY_MIN, DUTY_MAX);
}

void setup() {
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED, OUTPUT);

  myservo.attach(PIN_SERVO);
  myservo.writeMicroseconds(DUTY_NEU);

  Serial.begin(115200);

  float d0 = readDistanceCm();
  dist_ema = (d0 > 0) ? d0 : (DIST_MIN + DIST_MAX) / 2.0f;
}

void loop() {
  // 거리 측정
  dist_raw = readDistanceCm();

  // EMA 필터 적용
  if (!isnan(dist_ema) && dist_raw > 0)
    dist_ema = EMA_ALPHA * dist_raw + (1.0f - EMA_ALPHA) * dist_ema;
  else if (dist_raw > 0)
    dist_ema = dist_raw;

  // 범위 제한 및 LED 표시
  float d_for_map = dist_ema;
  bool inRange = clampRange(d_for_map);
  digitalWrite(PIN_LED, inRange ? HIGH : LOW);

  // 거리 → 각도 → 펄스 변환 후 서보 제어
  angle_deg = distToAngle(d_for_map);
  myservo.writeMicroseconds(angleToMicros(angle_deg));

  // 시리얼 플로터용 데이터 출력
  Serial.print("Min:");   Serial.print(DIST_MIN);
  Serial.print(",dist:"); Serial.print(dist_raw);
  Serial.print(",ema:");  Serial.print(dist_ema);
  Serial.print(",Servo:");Serial.print(angle_deg);
  Serial.print(",Max:");  Serial.print(DIST_MAX);
  Serial.println();

  delay(20); // 약 50Hz 갱신
}
