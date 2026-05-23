// =====================================================
// REAL BOT PID VERSION 2
// Tuned for built chassis
// Stable + softer recovery + motor trim
// TB6612 + Waveshare 5 IR
// =====================================================

// ================= MOTOR PINS =================
#define PWMA 5
#define AIN1 7
#define AIN2 8

#define PWMB 6
#define BIN1 9
#define BIN2 10

// ================= SENSOR PINS =================
#define S0 A4   // leftmost
#define S1 A3
#define S2 A2
#define S3 A1
#define S4 A0   // rightmost

// ================= SETTINGS =================
int threshold = 500;

// Real chassis tuned PID
float Kp = 26;
float Kd = 41;

int baseSpeed = 110;
int maxSpeed  = 140;

// motor trim (adjust if one side weaker)
int leftTrim  = 0;
int rightTrim = 0;

int lastError = 0;

// =====================================================
// MOTOR CONTROL
// =====================================================
void setMotor(int left, int right) {

  left  += leftTrim;
  right += rightTrim;

  left  = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  // Left motor
  digitalWrite(AIN1, left >= 0);
  digitalWrite(AIN2, left < 0);
  analogWrite(PWMA, abs(left));

  // Right motor
  digitalWrite(BIN1, right >= 0);
  digitalWrite(BIN2, right < 0);
  analogWrite(PWMB, abs(right));
}

// =====================================================
// SETUP
// =====================================================
void setup() {

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);

  Serial.begin(9600);
}

// =====================================================
// LOOP
// =====================================================
void loop() {

  // If black line gives LOW, keep <
  bool s0 = analogRead(S0) < threshold;
  bool s1 = analogRead(S1) < threshold;
  bool s2 = analogRead(S2) < threshold;
  bool s3 = analogRead(S3) < threshold;
  bool s4 = analogRead(S4) < threshold;

  // Weighted error
  int error =
    (-2 * s0) +
    (-1 * s1) +
    ( 0 * s2) +
    ( 1 * s3) +
    ( 2 * s4);

  // =================================================
  // LINE LOST RECOVERY (SOFT + CONTROLLED)
  // =================================================
  if (!(s0 || s1 || s2 || s3 || s4)) {

    if (lastError > 0) {
      // line was right side -> search right
      setMotor(75, -35);
    }
    else {
      // line was left side -> search left
      setMotor(-35, 75);
    }

    delay(15);
    return;
  }

  // =================================================
  // PID
  // =================================================
  int derivative = error - lastError;

  int correction =
    (Kp * error) +
    (Kd * derivative);

  int leftSpeed  = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;

  leftSpeed  = constrain(leftSpeed, 0, maxSpeed);
  rightSpeed = constrain(rightSpeed, 0, maxSpeed);

  setMotor(leftSpeed, rightSpeed);

  lastError = error;

  delay(5);
}