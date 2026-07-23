// ============================================================
//  NodeMCU — Motor Control + Encoder
//  Serial @ 115200 baud via USB → RPi /dev/ttyUSB0
//  Receives:  "v,w\n"        (linear, angular)
//  Sends:     "E:<count>\n"  (left encoder pulse count)
// ============================================================

// ================= ENCODER =================
#define ENC_L D5

volatile long countL = 0;
volatile unsigned long lastPulse = 0;

void IRAM_ATTR leftPulse() {
  unsigned long now = micros();
  if (now - lastPulse > 1000) {
    countL++;
    lastPulse = now;
  }
}

// ================= MOTOR PINS =================
#define IN1 D1
#define IN2 D2
#define IN3 D3
#define IN4 D4
#define ENA D6
#define ENB D7

// ================= SPEED =================
float targetL  = 0, targetR  = 0;
float currentL = 0, currentR = 0;

const float ACCEL   = 8.0;
const float MAX_PWM = 255.0;

// ================= SERIAL =================
String inputBuf = "";
unsigned long lastSendTime = 0;
const unsigned long SEND_INTERVAL = 50;

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

  pinMode(ENC_L, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L), leftPulse, FALLING);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);

  driveMotor(IN1, IN2, ENA, 0);
  driveMotor(IN3, IN4, ENB, 0);
}

// ================= LOOP =================
void loop() {

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      parseCommand(inputBuf);
      inputBuf = "";
    } else {
      inputBuf += c;
    }
  }

  currentL = smooth(currentL, targetL, ACCEL);
  currentR = smooth(currentR, targetR, ACCEL);

  driveMotor(IN1, IN2, ENA, currentL);
  driveMotor(IN3, IN4, ENB, currentR);

  unsigned long now = millis();
  if (now - lastSendTime >= SEND_INTERVAL) {
    lastSendTime = now;
    long snap;
    noInterrupts();
    snap = countL;
    interrupts();
    Serial.print("E:");
    Serial.println(snap);
  }

  delay(10);
}

// ================= PARSE "v,w\n" =================
void parseCommand(String s) {
  s.trim();
  if (s.length() == 0) return;

  int comma = s.indexOf(',');
  if (comma < 0) return;

  float v = s.substring(0, comma).toFloat();
  float w = s.substring(comma + 1).toFloat();

  // Independent scaling — turning works without forward speed
  // Increase 0.5 → 1.0 for sharper turns
  float leftSpeed  = (v * MAX_PWM) - (w * MAX_PWM * 0.5);
  float rightSpeed = (v * MAX_PWM) + (w * MAX_PWM * 0.5);

  targetL = constrain(leftSpeed,  -MAX_PWM, MAX_PWM);
  targetR = constrain(rightSpeed, -MAX_PWM, MAX_PWM);
}

// ================= SMOOTH =================
float smooth(float cur, float tgt, float step) {
  if (cur < tgt) { cur += step; if (cur > tgt) cur = tgt; }
  else if (cur > tgt) { cur -= step; if (cur < tgt) cur = tgt; }
  return cur;
}

// ================= MOTOR DRIVER =================
void driveMotor(int in1, int in2, int pwmPin, float speed) {
  int pwm = constrain((int)abs(speed), 0, 255);
  if      (speed > 5)  { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (speed < -5) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                 { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }
  analogWrite(pwmPin, pwm);
}