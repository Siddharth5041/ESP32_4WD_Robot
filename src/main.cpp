#include <Arduino.h>

// ================= RC INPUT PINS =================
#define CH1_PIN 32   // Steering stick (AIL / ROLL)
#define CH3_PIN 33   // Throttle stick (speed only now)
#define CH5_PIN 34   // SWA
#define CH6_PIN 35   // SWD

// ================= CYTRON MDD20A PINS =================
// ---- MDD20A #1 (Rear Motors) ----
// Rear Left Motor
#define PWM_RL 25     // to PWM1 of driver #1
#define DIR_RL 26     // to DIR1 of driver #1

// Rear Right Motor
#define PWM_RR 27     // to PWM2 of driver #1
#define DIR_RR 14     // to DIR2 of driver #1

// ---- MDD20A #2 (Front Motors) ----
// Front Left Motor
#define PWM_FL 18     // to PWM1 of driver #2
#define DIR_FL 19     // to DIR1 of driver #2

// Front Right Motor
#define PWM_FR 22     // to PWM2 of driver #2
#define DIR_FR 21     // to DIR2 of driver #2

// ================= INTERRUPT SIGNAL STORAGE =================
// Index: 0 = CH1 (steer), 1 = CH3 (throttle), 2 = CH5, 3 = CH6
volatile unsigned long chRise[4]  = {0, 0, 0, 0};
volatile int           chPulse[4] = {1500, 1500, 1000, 1000};


// ================= INTERRUPT FUNCTIONS =================
void IRAM_ATTR isrCH1() {
  if (digitalRead(CH1_PIN)) chRise[0] = micros();
  else chPulse[0] = micros() - chRise[0];
}

void IRAM_ATTR isrCH3() {
  if (digitalRead(CH3_PIN)) chRise[1] = micros();
  else chPulse[1] = micros() - chRise[1];
}

void IRAM_ATTR isrCH5() {
  if (digitalRead(CH5_PIN)) chRise[2] = micros();
  else chPulse[2] = micros() - chRise[2];
}

void IRAM_ATTR isrCH6() {
  if (digitalRead(CH6_PIN)) chRise[3] = micros();
  else chPulse[3] = micros() - chRise[3];
}


// ================= UTILITY FUNCTIONS =================

// Convert RC 1000–2000µs → -100…+100 range  (used for steering)
int toPercent(int pulse) {
  pulse = constrain(pulse, 1000, 2000);
  return map(pulse, 1000, 2000, -100, 100);
}

// Set a single motor (Cytron MDD20A: DIR + PWM)
void setMotor(int value, int dirPin, int pwmChannel) {
  value = constrain(value, -100, 100);

  // Deadband: stop motor
  if (abs(value) < 5) {
    ledcWrite(pwmChannel, 0);   // Brake/stop
    return;
  }

  // Map -100…100 → 70…255 (min speed to full speed)
  int speed = map(abs(value), 5, 100, 70, 255);

  // Direction according to sign
  if (value > 0) {
    digitalWrite(dirPin, LOW);    // choose LOW = forward (depends on wiring)
  } else {
    digitalWrite(dirPin, HIGH);   // HIGH = reverse
  }

  ledcWrite(pwmChannel, speed);
}


// ================= SETUP =================
void setup() {
  Serial.begin(9600);

  // RC Input Pins
  pinMode(CH1_PIN, INPUT);
  pinMode(CH3_PIN, INPUT);
  pinMode(CH5_PIN, INPUT);
  pinMode(CH6_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(CH1_PIN), isrCH1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH3_PIN), isrCH3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH5_PIN), isrCH5, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH6_PIN), isrCH6, CHANGE);

  // Motor DIR pins
  pinMode(DIR_RL, OUTPUT);
  pinMode(DIR_RR, OUTPUT);
  pinMode(DIR_FL, OUTPUT);
  pinMode(DIR_FR, OUTPUT);

  // ---------------- PWM CONFIG FOR ALL 4 MOTORS ----------------
  // Rear Left
  ledcSetup(0, 20000, 8);   // channel 0, 20 kHz, 8-bit
  ledcAttachPin(PWM_RL, 0);

  // Rear Right
  ledcSetup(1, 20000, 8);   // channel 1
  ledcAttachPin(PWM_RR, 1);

  // Front Left
  ledcSetup(2, 20000, 8);   // channel 2
  ledcAttachPin(PWM_FL, 2);

  // Front Right
  ledcSetup(3, 20000, 8);   // channel 3
  ledcAttachPin(PWM_FR, 3);

  Serial.println("\n=== ESP32 + 2x Cytron MDD20A | 4 Motors ===");
  Serial.println("CH1=Steer, CH3=Speed(0–100), CH5+CH6 BOTH ON => REVERSE MODE");
}


// ================= MAIN LOOP =================
void loop() {

  int pulseCH1, pulseCH3, pulseCH5, pulseCH6;

  // Safely read interrupt values
  noInterrupts();
  pulseCH1 = chPulse[0];   // Steering
  pulseCH3 = chPulse[1];   // Throttle (speed only)
  pulseCH5 = chPulse[2];   // SWA
  pulseCH6 = chPulse[3];   // SWD
  interrupts();

  // ---- Steering: -100 … +100 (unchanged) ----
  int steer = toPercent(pulseCH1);
  if (abs(steer) < 5) steer = 0;

  // ---- Throttle as speed only: 0 … 100 ----
  // 1000 -> 0%, 1500 -> 50%, 2000 -> 100%
  pulseCH3 = constrain(pulseCH3, 1000, 2000);
  int speedPercent = map(pulseCH3, 1000, 2000, 0, 100);  // 0…100
  if (speedPercent < 3) speedPercent = 0;                // tiny deadzone at bottom

  // ---- Reverse mode: ONLY if CH5 and CH6 both HIGH ----
  bool sw5 = (pulseCH5 > 1500);
  bool sw6 = (pulseCH6 > 1500);
  bool reverseMode = (sw5 && sw6);

  // Signed throttle for mixing: direction from reverseMode
  int throttle = speedPercent;            // 0…100 magnitude
  if (reverseMode) throttle = -throttle;  // flip direction if in reverse

  // Display mode
  Serial.print("Mode: ");
  if (reverseMode) Serial.print("REVERSE");
  else             Serial.print("FORWARD");
  Serial.print(" | SW5=");
  Serial.print(sw5);
  Serial.print(" SW6=");
  Serial.print(sw6);
  Serial.println();

  // === Differential mixing ===
  int leftCmd  = throttle + steer;
  int rightCmd = throttle - steer;

  leftCmd  = constrain(leftCmd, -100, 100);
  rightCmd = constrain(rightCmd, -100, 100);

  // Apply commands (LEFT/RIGHT SWAPPED HERE)
  // Left side: Rear Left + Front Left  <-- now get rightCmd
  setMotor(rightCmd, DIR_RL, 0);   // RL on driver #1 (M1)
  setMotor(rightCmd, DIR_FL, 2);   // FL on driver #2 (M1)

  // Right side: Rear Right + Front Right  <-- now get leftCmd
  setMotor(leftCmd,  DIR_RR, 1);   // RR on driver #1 (M2)
  setMotor(leftCmd,  DIR_FR, 3);   // FR on driver #2 (M2)

  Serial.printf("Spd=%3d | Steer=%4d | Lcmd=%4d | Rcmd=%4d\n",
                speedPercent, steer, leftCmd, rightCmd);

  delay(20);   // ~50 Hz loop
}
