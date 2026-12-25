/*
  Week 3 - Task 2 drive up a ramp, stops at the top, waits 4 s, spins 360 degrees, stops
  no line sensors or encoders, only the MPU-6050 gyro tells the car what to do
*/

#include <LiquidCrystal.h>
#include <math.h>

// settings - change these to tune the car

// driving
#define FLIP_DIRECTION 0       // set 1 if the car drives BACKWARDS when it should go forward
#define SWAP_SIDES 0           // set 1 if the car turns the WRONG way
const int RAMP_SPEED = 255;    // 0-255, motor power
const int SPEED_UP_MS = 250;   // time to speed up from 0 to full (smooth start)

// staying straight (the gyro steers the car)
const float HEADING_KP = 6.0;           // how hard it corrects when it drifts (bigger = stronger)
const int HEADING_MAX = 60;             // the strongest correction allowed
const float HEADING_DEADBAND_DEG = 1.0; // ignore drifts smaller than this

// finding the ramp and the top
const float RAMP_UP_DEG = 7.0;               // tilt above this = on the ramp
const unsigned long RAMP_CONFIRM_MS = 60;    // must stay tilted this long
const float TOP_DROP_DEG = 6.0;              // top = tilt dropped this much below the highest value
const float TOP_LEVEL_DEG = 3.0;             // ...or tilt is below this (flat again)
const unsigned long TOP_MIN_CLIMB_MS = 300;  // don't look for the top right at the start of the climb
const unsigned long TOP_CONFIRM_MS = 500;    // must see the top this long before stopping
                                             // (car keeps driving meanwhile, so bigger = stops later)

// stopping at the top
const int BRAKE_SPEED = 200;                 // reverse power to stop (0 = no brake)
const unsigned long BRAKE_MS = 100;          // how long to reverse
const unsigned long TOP_HOLD_MS = 4000;      // wait at the top (4000 = 4 seconds)

// spinning
const float SPIN_DEGREES = 360.0;            // how far to turn
const float SPIN_LEAD_DEG = 15.0;            // stop this many degrees early (car rolls a bit)
const int SPIN_SPEED = 255;                  // spin power
#define SPIN_LEFT 1                          // 1 = spin left, 0 = spin right
const unsigned long SPIN_MAX_MS = 5000;      // give up spinning after this long

// safety timeouts
const unsigned long WAIT_MAX_MS = 8000;      // stop if the ramp is never felt
const unsigned long CLIMB_MAX_MS = 8000;     // stop if the top is never found

// gyro board
#define FORWARD_AXIS_Y 1     // 1 = +Y arrow on the board points to the FRONT, 0 = +X does
#define PITCH_SIGN -1        // -1 or 1: pick the one where P: is positive when nose goes UP

//  PINS
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // DFR0009 LCD pins
const uint8_t PIN_ENA = 2;             // L298N enable A
const uint8_t PIN_ENB = 3;             // L298N enable B
const uint8_t PIN_KEYS = A0;           // shield buttons
const uint8_t PIN_SDA = 11;            // gyro data wire
const uint8_t PIN_SCL = 12;            // gyro clock wire
// L298N inputs are on A1-A4

//  VARIABLES AND FUNCTIONS
// what the gyro tells us (updated by imuUpdate)
float tilt = 0;   // degrees, positive = nose UP
float yaw = 0;    // degrees turned since start, positive = LEFT
bool gyroOk = false;

// these functions are written further down
void setDrive(int left, int right);   // left/right: -255 (full reverse) to 255 (full forward)
void stopMotors();
bool imuStart();
void imuCalibrate();
void imuUpdate();
bool selectPressed();
void lcdLine(uint8_t row, const char *text);

//  MAIN PROGRAM - read this part to see what the car does
enum Screen { SETUP, RUNNING, DONE };
enum Step { WAIT_FOR_RAMP, CLIMBING, BRAKING, PAUSED, SPINNING };
const char *STEP_NAME[] = { "GO", "CLIMB", "BRAKE", "HOLD", "SPIN" };

Screen screen = SETUP;
Step step = WAIT_FOR_RAMP;

unsigned long runStartMs = 0;        // when SELECT was pressed
unsigned long stepStartMs = 0;       // when the current step began
unsigned long confirmStartMs = 0;    // when ramp/top first looked true (0 = not now)
unsigned long lastControlMs = 0, lastGyroMs = 0, lastScreenMs = 0;

float highestTilt = 0;     // steepest tilt seen on the ramp
float straightYaw = 0;     // the direction we want to drive
float spinStartYaw = 0;    // yaw when the spin began
float spinResult = 0;      // how far we turned (for result screen)
int power = 0;             // current driving speed
const char *endMessage = "";

// move a number towards a target by at most stepSize
int moveToward(int value, int target, int stepSize) {
  if (value < target) return min(value + stepSize, target);
  if (value > target) return max(value - stepSize, target);
  return value;
}

// go to the next step
void changeStep(Step next, unsigned long now) {
  step = next;
  stepStartMs = now;
  confirmStartMs = 0;
}

// stop everything and show the result
void finishRun(const char *message) {
  stopMotors();
  endMessage = message;
  spinResult = yaw - spinStartYaw;
  screen = DONE;
  lcd.clear();
}

// SELECT pressed on the start screen
void startRun() {
  lcd.clear();
  lcdLine(0, "Hold still...");
  delay(600);          // let the car settle after the button press
  imuCalibrate();      // gyro measures its zero point (keep the car still)

  straightYaw = yaw;   // the way it points now = straight ahead
  spinStartYaw = yaw;
  highestTilt = 0;
  power = 0;
  runStartMs = millis();
  lastControlMs = lastGyroMs = runStartMs;
  changeStep(WAIT_FOR_RAMP, runStartMs);
  screen = RUNNING;
  lcd.clear();
}

// drive straight, slow one side a little if it drifts
void driveStraight() {
  float drift = yaw - straightYaw;                 // positive = drifted left
  if (fabsf(drift) < HEADING_DEADBAND_DEG) drift = 0;
  int correction = constrain((int)(-drift * HEADING_KP), -HEADING_MAX, HEADING_MAX);

  int speedUpPerStep = max(1, (int)(255L * 5 / SPEED_UP_MS));   // this runs every 5 ms
  power = moveToward(power, RAMP_SPEED, speedUpPerStep);

  int left = constrain(power - correction, 0, 255);
  int right = constrain(power + correction, 0, 255);
  setDrive(left, right);
}

// spin on the spot: +1 = left, -1 = right
void spinOnSpot(int direction, int spinPower) {
  if (direction > 0) setDrive(-spinPower, spinPower);   // left wheels back, right wheels forward
  else setDrive(spinPower, -spinPower);
}

// the brain of the car, runs every 5 ms while RUNNING
void controlStep(unsigned long now) {
  switch (step) {

    // drive towards the ramp
    case WAIT_FOR_RAMP:
      driveStraight();

      if (tilt > RAMP_UP_DEG) {                           // nose is tilted up...
        if (confirmStartMs == 0) confirmStartMs = now;
        if (now - confirmStartMs >= RAMP_CONFIRM_MS) {    // ...long enough = on the ramp
          highestTilt = tilt;
          changeStep(CLIMBING, now);
        }
      } else {
        confirmStartMs = 0;
      }

      if (now - runStartMs > WAIT_MAX_MS) finishRun("NO RAMP FELT");
      break;

    // go up the ramp
    case CLIMBING:
      driveStraight();
      if (tilt > highestTilt) highestTilt = tilt;

      {
        // top = tilt dropped well below its highest, or almost flat
        bool pastStart = (now - stepStartMs >= TOP_MIN_CLIMB_MS);
        bool tiltDropped = (tilt < highestTilt - TOP_DROP_DEG);
        bool nearlyFlat = (tilt < TOP_LEVEL_DEG);

        if (pastStart && (tiltDropped || nearlyFlat)) {
          if (confirmStartMs == 0) confirmStartMs = now;
          if (now - confirmStartMs >= TOP_CONFIRM_MS) {   // seen long enough = at the top
            if (BRAKE_MS > 0 && BRAKE_SPEED > 0) {
              changeStep(BRAKING, now);
            } else {
              stopMotors();
              changeStep(PAUSED, now);
            }
          }
        } else {
          confirmStartMs = 0;
        }
      }

      if (step == CLIMBING && now - stepStartMs > CLIMB_MAX_MS) finishRun("NO TOP FOUND");
      break;

    // short reverse to stop quickly
    case BRAKING:
      setDrive(-BRAKE_SPEED, -BRAKE_SPEED);
      if (now - stepStartMs >= BRAKE_MS) {
        stopMotors();
        changeStep(PAUSED, now);
      }
      break;

    // wait at the top
    case PAUSED:
      stopMotors();
      if (now - stepStartMs >= TOP_HOLD_MS) {
        spinStartYaw = yaw;                 // remember where the spin starts
        changeStep(SPINNING, now);
      }
      break;

    // spin on the spot
    case SPINNING:
      spinOnSpot(SPIN_LEFT ? 1 : -1, SPIN_SPEED);

      {
        float turned = fabsf(yaw - spinStartYaw);            // degrees turned so far
        bool turnedEnough = (turned >= SPIN_DEGREES - SPIN_LEAD_DEG);
        bool tookTooLong = (now - stepStartMs >= SPIN_MAX_MS);
        if (turnedEnough || tookTooLong) finishRun("DONE");   // this line stops the car after the spin
      }
      break;
  }
}

//  SCREENS
void showSetup() {
  char line[17];
  if (gyroOk) {
    lcdLine(0, "RAMP TEST SEL=Go");
    snprintf(line, sizeof(line), "P:%+d Yaw:%+d", (int)lround(tilt), (int)lround(yaw));   // tilt and yaw
    lcdLine(1, line);
  } else {
    lcdLine(0, "NO GYRO");
    lcdLine(1, "SEL=try again");
  }
}

void showRunning(unsigned long now) {
  char line[17];
  if (step == PAUSED) {
    long left = (long)TOP_HOLD_MS - (long)(now - stepStartMs);   // time left in the pause
    if (left < 0) left = 0;
    snprintf(line, sizeof(line), "HOLD %ld.%lds", left / 1000, (left % 1000) / 100);
  } else {
    snprintf(line, sizeof(line), "%s", STEP_NAME[step]);
  }
  lcdLine(0, line);
  snprintf(line, sizeof(line), "P:%+d Yaw:%+d", (int)lround(tilt), (int)lround(yaw - spinStartYaw));
  lcdLine(1, line);
}

void showResult() {
  char line[17];
  lcdLine(0, endMessage);
  snprintf(line, sizeof(line), "Peak:%d Yaw:%+d", (int)lround(highestTilt), (int)lround(spinResult));
  lcdLine(1, line);
}

//  SETUP / LOOP
void setup() {
  lcd.begin(16, 2);

  // motor driver pins
  pinMode(PIN_ENA, OUTPUT);
  digitalWrite(PIN_ENA, HIGH);
  pinMode(PIN_ENB, OUTPUT);
  digitalWrite(PIN_ENB, HIGH);
  for (uint8_t pin = A1; pin <= A4; pin++) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  // Timer2 ticks 10,000 times a second for the motor speed control
  noInterrupts();         // pause interrupts while setting up
  TCCR2A = _BV(WGM21);    // Timer2 counts up then restarts (CTC mode)
  TCCR2B = _BV(CS21);     // it counts once every 8 clock ticks
  OCR2A = 199;            // 200 counts = 10,000 times a second
  TCNT2 = 0;              // start from zero
  TIMSK2 = _BV(OCIE2A);   // run the motor interrupt each time
  interrupts();           // setup done, allow interrupts again

  stopMotors();
  delay(100);              // let the gyro power up
  gyroOk = imuStart();
  delay(1000);             // gyro needs about a second to settle
  if (gyroOk) imuCalibrate();
  showSetup();
}

void loop() {
  unsigned long now = millis();
  bool select = selectPressed();

  switch (screen) {

    case SETUP:
      if (gyroOk && now - lastGyroMs >= 20) {       // keep tilt on screen up to date
        lastGyroMs = now;
        imuUpdate();
      }
      if (select) {
        if (!gyroOk) gyroOk = imuStart();           // try again in case a wire was loose
        if (gyroOk) startRun();
        else lcdLine(0, "NO GYRO!");
        break;
      }
      if (now - lastScreenMs >= 250) {
        lastScreenMs = now;
        showSetup();
      }
      break;

    case RUNNING:
      if (select) {                                 // emergency stop
        finishRun("STOPPED");
        break;
      }
      if (now - lastGyroMs >= 10) {                 // read the gyro every 10 ms
        lastGyroMs = now;
        imuUpdate();
      }
      if (now - lastControlMs >= 5) {               // decide what to do every 5 ms
        lastControlMs = now;
        controlStep(now);
        if (screen != RUNNING) break;
      }
      // no LCD writing while climbing or braking (slow, could delay the stop)
      if (now - lastScreenMs >= 250 && step != CLIMBING && step != BRAKING) {
        lastScreenMs = now;
        showRunning(now);
      }
      break;

    case DONE:
      stopMotors();
      if (now - lastScreenMs >= 250) {
        lastScreenMs = now;
        showResult();
      }
      if (select) {                                 // back to the start screen
        screen = SETUP;
        lcd.clear();
        imuCalibrate();
        showSetup();
      }
      break;
  }
}

//  MOTOR DRIVER = software PWM (no need to change anything below here)
/*
  A1-A4 have no PWM, so a timer interrupt switches them on and off to control speed.
  with this wiring only six patterns move whole sides cleanly:
  all forward, all back, left side forward/back, right side forward/back.
  each 100 tick cycle plays at most two of them, one after the other.
*/
#define PAT(in1, in2, in3, in4) (uint8_t)(((in1) << 2) | ((in2) << 1) | ((in4) << 3) | ((in3) << 4))
const uint8_t IN_MASK = PAT(1, 1, 1, 1);
const uint8_t P_FWD = PAT(0, 1, 0, 1);   // all wheels forward
const uint8_t P_BACK = PAT(1, 0, 1, 0);  // all wheels back
const uint8_t P_LF = PAT(0, 0, 0, 1);    // left side forward only
const uint8_t P_LB = PAT(1, 1, 1, 0);    // left side back only
const uint8_t P_RF = PAT(0, 1, 0, 0);    // right side forward only
const uint8_t P_RB = PAT(1, 0, 1, 1);    // right side back only

const uint8_t PWM_STEPS = 100;
volatile uint8_t firstPattern = 0, firstTicks = 0, secondPattern = 0, secondTicks = 0;

// runs 10,000 times a second and sets the motor pins
ISR(TIMER2_COMPA_vect) {
  static uint8_t tick = 0;
  uint8_t out = 0;
  if (tick < firstTicks) out = firstPattern;
  else if (tick < (uint8_t)(firstTicks + secondTicks)) out = secondPattern;
  PORTC = (PORTC & (uint8_t)~IN_MASK) | out;   // only touches A1-A4
  if (++tick >= PWM_STEPS) tick = 0;
}

uint8_t pattern(uint8_t p) {
  return FLIP_DIRECTION ? (p ^ IN_MASK) : p;
}

uint8_t toTicks(int power255) {   // 0-255 power -> 0-100 ticks
  long t = ((long)power255 * PWM_STEPS + 127) / 255;
  return t > PWM_STEPS ? PWM_STEPS : (uint8_t)t;
}

// left/right: -255 (full reverse) to 255 (full forward)
void setDrive(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
#if SWAP_SIDES
  int tmp = left;
  left = right;
  right = tmp;
#endif
  uint8_t m1 = 0, t1 = 0, m2 = 0, t2 = 0;

  if (left >= 0 && right >= 0) {            // forward (or stopped)
    m1 = pattern(P_FWD);
    t1 = toTicks(min(left, right));
    if (left > right) { m2 = pattern(P_LF); t2 = toTicks(left - right); }
    else if (right > left) { m2 = pattern(P_RF); t2 = toTicks(right - left); }

  } else if (left <= 0 && right <= 0) {     // reverse
    int a = -left, b = -right;
    m1 = pattern(P_BACK);
    t1 = toTicks(min(a, b));
    if (a > b) { m2 = pattern(P_LB); t2 = toTicks(a - b); }
    else if (b > a) { m2 = pattern(P_RB); t2 = toTicks(b - a); }

  } else {                                  // one side forward, other back = spin
    int a = abs(left), b = abs(right);
    if (a + b > 255) {                      // both sides share the cycle
      a = (long)a * 255 / (a + b);
      b = 255 - a;
    }
    m1 = (left > 0) ? pattern(P_LF) : pattern(P_LB);
    t1 = toTicks(a);
    m2 = (right > 0) ? pattern(P_RF) : pattern(P_RB);
    t2 = toTicks(b);
  }
  if (t1 + t2 > PWM_STEPS) t2 = PWM_STEPS - t1;

  noInterrupts();        // change all four values together, without the interrupt cutting in
  firstPattern = m1;
  firstTicks = t1;
  secondPattern = m2;
  secondTicks = t2;
  interrupts();
}

void stopMotors() {
  setDrive(0, 0);
}

//  GYRO (MPU-6050)
/*
  the Uno's normal I2C pins are already used, so we do I2C ourselves ("bit-banging")
  on D11 (data) and D12 (clock). wires are only pulled LOW or let go,
  the module's own resistors pull them HIGH.
*/
const uint8_t MPU_ADDR = 0x68;

void sdaHigh() { pinMode(PIN_SDA, INPUT); }
void sdaLow() { digitalWrite(PIN_SDA, LOW); pinMode(PIN_SDA, OUTPUT); }
void sclHigh() { pinMode(PIN_SCL, INPUT); }
void sclLow() { digitalWrite(PIN_SCL, LOW); pinMode(PIN_SCL, OUTPUT); }
void i2cDelay() { delayMicroseconds(4); }

void i2cStart() {
  sdaHigh(); sclHigh(); i2cDelay();
  sdaLow(); i2cDelay();
  sclLow();
}

void i2cStop() {
  sdaLow(); i2cDelay();
  sclHigh(); i2cDelay();
  sdaHigh(); i2cDelay();
}

bool i2cWrite(uint8_t b) {          // send one byte, true if the gyro answered
  for (uint8_t i = 0; i < 8; i++) {
    if (b & 0x80) sdaHigh(); else sdaLow();
    i2cDelay();
    sclHigh(); i2cDelay();
    sclLow();
    b <<= 1;
  }
  sdaHigh(); i2cDelay();            // let go of the wire so the gyro can answer
  sclHigh(); i2cDelay();
  bool answered = (digitalRead(PIN_SDA) == LOW);
  sclLow();
  return answered;
}

uint8_t i2cRead(bool moreToCome) {  // read one byte
  uint8_t b = 0;
  sdaHigh();
  for (uint8_t i = 0; i < 8; i++) {
    sclHigh(); i2cDelay();
    b = (b << 1) | (digitalRead(PIN_SDA) ? 1 : 0);
    sclLow(); i2cDelay();
  }
  if (moreToCome) sdaLow(); else sdaHigh();
  i2cDelay();
  sclHigh(); i2cDelay();
  sclLow();
  sdaHigh();
  return b;
}

bool mpuWrite(uint8_t reg, uint8_t value) {
  i2cStart();
  bool ok = i2cWrite(MPU_ADDR << 1);
  ok = i2cWrite(reg) && ok;
  ok = i2cWrite(value) && ok;
  i2cStop();
  return ok;
}

bool mpuReadBytes(uint8_t reg, uint8_t *buffer, uint8_t count) {
  i2cStart();
  bool ok = i2cWrite(MPU_ADDR << 1);
  ok = i2cWrite(reg) && ok;
  i2cStart();
  ok = i2cWrite((MPU_ADDR << 1) | 1) && ok;
  for (uint8_t i = 0; i < count; i++) buffer[i] = i2cRead(i < count - 1);
  i2cStop();
  return ok;
}

// gyro maths
float gyroZeroX = 0, gyroZeroY = 0, gyroZeroZ = 0;  // gyro reading when not moving (measured at start)
float gravityRef = 1.0;      // accelerometer size when still (this board reads about 0.7, not 1)
float startTilt = 0;         // tilt when the run started
unsigned long lastGyroUs = 0;

bool imuStart() {            // wake up the gyro and choose settings
  bool ok = mpuWrite(0x6B, 0x01);        // wake up
  ok = mpuWrite(0x1A, 0x03) && ok;       // smooth out vibration
  ok = mpuWrite(0x1B, 0x08) && ok;       // gyro range +-500 deg/s (65.5 counts per deg/s)
  ok = mpuWrite(0x1C, 0x00) && ok;       // accelerometer range +-2 g (16384 counts per g)
  return ok;
}

// read 7 numbers: v[0..2] = accel X,Y,Z  v[3] = temperature  v[4..6] = gyro X,Y,Z
bool imuRead(int16_t *v) {
  uint8_t b[14];
  if (!mpuReadBytes(0x3B, b, 14)) return false;
  for (uint8_t i = 0; i < 7; i++) v[i] = (int16_t)(((uint16_t)b[2 * i] << 8) | b[2 * i + 1]);
  return true;
}

// tilt from gravity only (positive = nose up)
float accelTilt(int16_t ax, int16_t ay, int16_t az) {
  float forward = FORWARD_AXIS_Y ? ay : ax;
  return atan2f(forward, (float)az) * 57.29578f * PITCH_SIGN;
}

// car must be still: measure zero points, then set tilt and yaw to 0
void imuCalibrate() {
  float sumX = 0, sumY = 0, sumZ = 0, sumTilt = 0, sumGravity = 0;
  int count = 0;
  for (int i = 0; i < 50; i++) {
    int16_t v[7];
    if (imuRead(v)) {
      sumX += v[4];
      sumY += v[5];
      sumZ += v[6];
      sumTilt += accelTilt(v[0], v[1], v[2]);
      float ax = v[0] / 16384.0f, ay = v[1] / 16384.0f, az = v[2] / 16384.0f;
      sumGravity += ax * ax + ay * ay + az * az;
      count++;
    }
    delay(8);
  }
  if (count > 0) {
    gyroZeroX = sumX / count;
    gyroZeroY = sumY / count;
    gyroZeroZ = sumZ / count;
    startTilt = sumTilt / count;
    if (sumGravity / count > 0.2f) gravityRef = sumGravity / count;
  }
  tilt = 0;
  yaw = 0;
  lastGyroUs = micros();
}

// called every 10-20 ms, adds up the turning to get yaw and tilt
void imuUpdate() {
  int16_t v[7];
  if (!imuRead(v)) return;

  unsigned long nowUs = micros();
  float seconds = (nowUs - lastGyroUs) * 1e-6f;   // time since last reading
  lastGyroUs = nowUs;
  if (seconds > 0.2f) seconds = 0;                // ignore a long gap

  // turning speed in deg/s (zero point removed)
  float turnX = (v[4] - gyroZeroX) / 65.5f;
  float turnY = (v[5] - gyroZeroY) / 65.5f;
  float turnZ = (v[6] - gyroZeroZ) / 65.5f;

  // yaw = turning left/right, ignore tiny speeds (noise)
  if (fabsf(turnZ) < 0.8f) turnZ = 0;
  yaw += turnZ * seconds;

  // tilt = nose up/down, from the gyro...
  float noseUpSpeed = (FORWARD_AXIS_Y ? turnX : -turnY) * PITCH_SIGN;
  tilt += noseUpSpeed * seconds;

  // ...gently corrected by the accelerometer, only when not speeding up or braking
  // (otherwise gravity and acceleration get mixed up)
  float ax = v[0] / 16384.0f, ay = v[1] / 16384.0f, az = v[2] / 16384.0f;
  float size = ax * ax + ay * ay + az * az;
  if (size > 0.81f * gravityRef && size < 1.21f * gravityRef) {
    float gravityTilt = accelTilt(v[0], v[1], v[2]) - startTilt;
    tilt += 0.01f * (gravityTilt - tilt);
  }
}

//  BUTTON AND LCD HELPERS
// true ONCE each time SELECT is pressed
bool selectPressed() {
  static bool lastReading = false, stable = false;
  static unsigned long changedAtMs = 0;
  int v = analogRead(PIN_KEYS);
  bool reading = (v >= 600 && v < 800);          // SELECT reads in this range
  if (reading != lastReading) {
    lastReading = reading;
    changedAtMs = millis();
  }
  if (millis() - changedAtMs >= 30 && reading != stable) {   // steady for 30 ms = real press
    stable = reading;
    if (stable) return true;
  }
  return false;
}

// print one line on the LCD (padded to wipe old letters)
void lcdLine(uint8_t row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}