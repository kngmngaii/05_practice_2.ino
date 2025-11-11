// 17_example_3_based.ino
#include <Servo.h>

// Arduino pin assignment
#define PIN_IR    0          // A0
#define PIN_LED   9
#define PIN_SERVO 10
#define PIN_POT   3          // A3 (미사용: 가변저항 연결된 핀)

// 서보 펄스 폭(μs)
#define _DUTY_MIN 1000       // 0도
#define _DUTY_NEU 1500       // 90도
#define _DUTY_MAX 2000       // 180도

// 거리 범위(mm)
#define _DIST_MIN 100.0      // 100 mm
#define _DIST_MAX 250.0      // 250 mm

// 필터 파라미터
#define EMA_ALPHA  0.20      // 0.0~1.0 (최근 값 가중치)

// 루프 주기(ms)
#define LOOP_INTERVAL 20

Servo myservo;
unsigned long last_loop_time;   // ms

float dist_prev = _DIST_MIN;    // 범위 필터 적용 후 값
float dist_ema  = _DIST_MIN;    // EMA 결과

void setup() {
  pinMode(PIN_LED, OUTPUT);

  myservo.attach(PIN_SERVO);
  myservo.writeMicroseconds(_DUTY_NEU);

  Serial.begin(1000000);        // 1,000,000 bps (시리얼 플로터용)
}

void loop() {
  unsigned long time_curr = millis();
  int duty;
  float a_value, dist_raw, dist_used;

  // 다음 주기까지 대기
  if (time_curr < (last_loop_time + LOOP_INTERVAL)) return;
  last_loop_time += LOOP_INTERVAL;

  // 센서 → 거리(mm) 변환 (GY-2Y0A21 공식)
  a_value = analogRead(PIN_IR);
  dist_raw = ((6762.0 / (a_value - 9.0)) - 4.0) * 10.0;

  // 범위 필터 + LED (10cm~25cm만 유효)
  if (dist_raw >= _DIST_MIN && dist_raw <= _DIST_MAX) {
    dist_prev = dist_raw;           // 유효 구간이면 갱신
    digitalWrite(PIN_LED, HIGH);    // LED ON
  } else {
    // 유효 구간이 아니면 이전 값 유지
    digitalWrite(PIN_LED, LOW);     // LED OFF
  }
  dist_used = dist_prev;

  // EMA 필터
  dist_ema = (EMA_ALPHA * dist_used) + ((1.0 - EMA_ALPHA) * dist_ema);

  // map() 직접 구현: dist_ema[MIN,MAX] → duty[MIN,MAX]
  float t = (dist_ema - _DIST_MIN) / (_DIST_MAX - _DIST_MIN); // 0~1
  if (t < 0.0) t = 0.0;
  if (t > 1.0) t = 1.0;
  duty = (int)(_DUTY_MIN + t * (_DUTY_MAX - _DUTY_MIN));

  // 서보 구동
  myservo.writeMicroseconds(duty);

  // 시리얼 플로터용 출력(예시 형식)
  Serial.print("_DUTY_MIN:");  Serial.print(_DUTY_MIN);
  Serial.print(",_DIST_MIN:"); Serial.print(_DIST_MIN);
  Serial.print(",IR:");        Serial.print(a_value);
  Serial.print(",dist_raw:");  Serial.print(dist_raw);
  Serial.print(",ema:");       Serial.print(dist_ema);
  Serial.print(",servo:");     Serial.print(duty);
  Serial.print(",_DIST_MAX:"); Serial.print(_DIST_MAX);
  Serial.print(",_DUTY_MAX:"); Serial.print(_DUTY_MAX);
  Serial.println();
}
