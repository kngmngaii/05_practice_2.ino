// Parking Gate with robust hold logic
// Pins: TRIG=12, ECHO=13, SERVO=10, LED=9 (UNO)

#include <Servo.h>
#include <math.h>

// --- Pins ---
const uint8_t PIN_TRIG  = 12;
const uint8_t PIN_ECHO  = 13;
const uint8_t PIN_SERVO = 10;
const uint8_t PIN_LED   = 9;

// --- Servo calibration (μs) ---
const int DUTY_MIN = 600;    // ~0°
const int DUTY_NEU = 1500;   // ~90°
const int DUTY_MAX = 2400;   // ~180°
const int BAR_DOWN_DEG = 0;
const int BAR_UP_DEG   = 100;

// --- Sensing thresholds (cm) with hysteresis ---
const float ENTER_CM = 45.0;   // closer than this -> candidate "present"
const float EXIT_CM  = 70.0;   // farther than this -> candidate "cleared"

// --- Time guards (ms) ---
const unsigned long ENTER_CONFIRM_MS = 200;   // must stay closer than ENTER_CM
const unsigned long EXIT_CONFIRM_MS  = 700;   // must stay farther than EXIT_CM
const unsigned long MIN_OPEN_MS      = 1500;  // minimum time to keep gate open
const unsigned long RAISE_TIME_MS    = 1300;  // opening duration
const unsigned long LOWER_TIME_MS    = 1300;  // closing duration

// --- Filtering ---
const float EMA_ALPHA = 0.25f;

// --- Profile (0 smoothstep, 1 sigmoid) ---
const int PROFILE_MODE = 1;

// --- State machine ---
enum State { CLOSED, OPENING, OPEN, CLOSING };
State state = CLOSED;

Servo gate;

float dist_raw = -1.0f;
float dist_ema = NAN;

unsigned long phase_start_ms = 0;   // state phase start
unsigned long near_since_ms  = 0;   // how long it's been "near"
unsigned long far_since_ms   = 0;   // how long it's been "far"
unsigned long opened_at_ms   = 0;   // when gate first reached OPEN

// ----------------- Utility -----------------
static inline float clamp01(float x){ if(x<0) return 0; if(x>1) return 1; return x; }

static inline float smoothstep01(float x){
  x = clamp01(x);
  return x*x*(3.0f - 2.0f*x);
}

static inline float sigmoid01(float x, float k=10.0f){
  x = clamp01(x);
  float t = (x - 0.5f) * k;
  float y = 1.0f / (1.0f + expf(-t));
  float y0 = 1.0f / (1.0f + expf( 0.5f*k));
  float y1 = 1.0f / (1.0f + expf(-0.5f*k));
  return clamp01((y - y0) / (y1 - y0));
}

static inline float eased01(float x){
  return (PROFILE_MODE==1) ? sigmoid01(x,10.0f) : smoothstep01(x);
}

static inline int degToMicros(int deg){
  if(deg<0) deg=0; if(deg>180) deg=180;
  return map(deg,0,180,DUTY_MIN,DUTY_MAX);
}

static inline void setBarDeg(int deg){
  gate.writeMicroseconds(degToMicros(deg));
}

// HC-SR04 distance (cm); negative on failure
float readDistanceCm(){
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 30000UL);
  if(dur==0) return -1.0f;
  return (float)dur/58.0f;
}

static inline float phaseProgress(unsigned long dur_ms){
  unsigned long dt = millis() - phase_start_ms;
  if (dt >= dur_ms) return 1.0f;
  return (float)dt / (float)dur_ms;
}

static inline void enter(State s){
  state = s;
  phase_start_ms = millis();
}

// ------------- Setup / Loop -------------
void setup(){
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  gate.attach(PIN_SERVO);
  setBarDeg(BAR_DOWN_DEG);

  Serial.begin(115200);

  float d0 = readDistanceCm();
  dist_ema = (d0>0) ? d0 : EXIT_CM + 10.0f;

  enter(CLOSED);
}

void loop(){
  // 1) Read and filter distance
  dist_raw = readDistanceCm();
  if(!isnan(dist_ema) && dist_raw>0)
    dist_ema = EMA_ALPHA*dist_raw + (1.0f-EMA_ALPHA)*dist_ema;
  else if(dist_raw>0)
    dist_ema = dist_raw;

  unsigned long now = millis();

  // 2) Presence confirmation timers (debounce with hysteresis)
  bool near = (dist_ema>0) && (dist_ema <= ENTER_CM);
  bool far  = (dist_ema<0) || (dist_ema >= EXIT_CM);

  if(near){
    if(near_since_ms==0) near_since_ms = now;
  } else {
    near_since_ms = 0;
  }

  if(far){
    if(far_since_ms==0) far_since_ms = now;
  } else {
    far_since_ms = 0;
  }

  bool confirmed_near = (near_since_ms>0) && (now - near_since_ms >= ENTER_CONFIRM_MS);
  bool confirmed_far  = (far_since_ms>0)  && (now - far_since_ms  >= EXIT_CONFIRM_MS);

  // 3) State machine with robust hold
  switch(state){
    case CLOSED: {
      setBarDeg(BAR_DOWN_DEG);
      digitalWrite(PIN_LED, LOW);
      if(confirmed_near){
        enter(OPENING);
      }
    } break;

    case OPENING: {
      float x = phaseProgress(RAISE_TIME_MS);
      float y = eased01(x);
      int ang = BAR_DOWN_DEG + (int)roundf((BAR_UP_DEG - BAR_DOWN_DEG)*y);
      setBarDeg(ang);
      digitalWrite(PIN_LED, HIGH);
      if(x>=1.0f){
        opened_at_ms = now;
        enter(OPEN);
      }
    } break;

    case OPEN: {
      setBarDeg(BAR_UP_DEG);
      digitalWrite(PIN_LED, HIGH);

      // 조건 1: 최소 개방 시간 충족
      bool minTimeOk = (now - opened_at_ms >= MIN_OPEN_MS);
      // 조건 2: 차량이 충분히 멀어진 상태가 일정 시간 유지됨
      if(minTimeOk && confirmed_far){
        enter(CLOSING);
      }
      // 차량이 다시 가까우면 타이머 리셋하여 계속 유지
      if(confirmed_near){
        opened_at_ms = now;
      }
    } break;

    case CLOSING: {
      float x = phaseProgress(LOWER_TIME_MS);
      float y = eased01(x);
      int ang = BAR_UP_DEG - (int)roundf((BAR_UP_DEG - BAR_DOWN_DEG)*y);
      setBarDeg(ang);

      // 닫히는 중 다시 차량 접근 확정되면 즉시 재개방
      if(confirmed_near){
        enter(OPENING);
      } else if(x>=1.0f){
        digitalWrite(PIN_LED, LOW);
        enter(CLOSED);
      }
    } break;
  }

  // 4) Optional serial plot
  Serial.print("dist:");  Serial.print(dist_raw);
  Serial.print(",ema:");  Serial.print(dist_ema);
  Serial.print(",state:");Serial.print((int)state);
  Serial.println();

  delay(20);
}
