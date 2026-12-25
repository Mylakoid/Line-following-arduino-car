/*
  Week 3 - Task 3: drives straight, stops when it sees an obstacle, 
           curves round it in a semi-circle
*/

#include <LiquidCrystal.h>

// settings - change these to tune the car
const int DRIVE_SPEED = 170;            // 0-255, straight-line speed
const int OBSTACLE_CM = 20;             // react to anything closer than this (cm)

const unsigned long STOP_TIME_MS = 500;    // how long to stop (500 = half a second)
const unsigned long CURVE_TIME_MS = 1500;  // how long to curve (tune for a semi-circle)
const int OUTER_SPEED = 255;            // wheels on the outside of the curve
const int INNER_SPEED = 50;             // wheels on the inside (smaller = tighter curve)
#define CURVE_LEFT 1                    // 1 = curve left, 0 = curve right

#define FLIP_DIRECTION 0                // set 1 if the car drives BACKWARDS when it should go forward
#define SWAP_SIDES 0                    // set 1 if the car turns the WRONG way

//  PINS
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);    // DFR0009 LCD pins (never put sensor wires on D4-D9)
const uint8_t PIN_ENA = 2;              // L298N enable A
const uint8_t PIN_ENB = 3;              // L298N enable B
const uint8_t PIN_KEYS = A0;            // shield buttons
const uint8_t PIN_TRIG = 12;            // ultrasonic TRIG (sends the ping), VCC=5V GND=GND
const uint8_t PIN_ECHO = A5;            // ultrasonic ECHO (hears it come back)
// L298N inputs are on A1-A4

//  VARIABLES
// the three things the car can be doing
enum Mode { DRIVING, STOPPING, CURVING };

Mode mode = DRIVING;                    // what the car is doing now
bool running = false;                   // false = waiting for SELECT
float distanceCm = 999;                 // distance to obstacle (999 = nothing seen)
int closeCount = 0;                     // pings in a row that saw something close
unsigned long modeStartMs = 0;          // when the current mode started
unsigned long lastPingMs = 0;           // time of the last ping
unsigned long lastScreenMs = 0;         // time of the last screen update

// these functions are written further down
void setDrive(int left, int right);     // wheel power: -255 (backwards) to 255 (forwards)
void stopMotors();
bool selectPressed();
void lcdLine(uint8_t row, const char *text);

//  MAIN PROGRAM

// ping the sensor and work out the distance in cm
void readDistance() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);                      // short pulse tells the sensor to ping
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  long echoTime = pulseIn(PIN_ECHO, HIGH, 6000);    // how long the echo took (0 = no echo)

  if (echoTime == 0) distanceCm = 999;               // no echo = nothing in front
  else distanceCm = 0.0343 * echoTime / 2;           // 0.0343 = speed of sound in cm per microsecond

  Serial.print(distanceCm);                          // also show it in the Serial Monitor
  Serial.println(" cm");
}

// show text on the LCD
void showScreen() {
  char line[17];
  if (!running) {
    lcdLine(0, "TASK3  SEL=Go");
  } else if (mode == DRIVING) {
    lcdLine(0, "STRAIGHT");
  } else if (mode == STOPPING) {
    lcdLine(0, "STOP");
  } else {
    lcdLine(0, "CURVING");
  }
  snprintf(line, sizeof(line), "Dist: %d cm", (int)distanceCm);
  lcdLine(1, line);
}

// switch mode and remember when it started
void changeMode(Mode newMode) {
  mode = newMode;
  modeStartMs = millis();
}

// step 1: SELECT starts and stops the car
void checkButton() {
  if (!selectPressed()) return;       // not pressed, nothing to do

  if (running) {                      // running -> stop
    running = false;
    stopMotors();
  } else {                            // waiting -> start
    running = true;
    closeCount = 0;
    changeMode(DRIVING);
  }
  lcd.clear();
  showScreen();
}

// step 2: look ahead with the ultrasonic sensor
void lookAhead() {
  unsigned long now = millis();
  unsigned long waitBetweenPings = running ? 30 : 250;   // ping more often while running
  if (now - lastPingMs < waitBetweenPings) return;       // too soon, wait
  lastPingMs = now;

  readDistance();

  // count pings in a row that saw something close
  if (distanceCm <= OBSTACLE_CM) closeCount++;
  else closeCount = 0;

  // react as soon as one ping sees it while driving straight
  if (running && mode == DRIVING && closeCount >= 1) {
    changeMode(STOPPING);             // obstacle found, go to STOP
  }

  if (!running) showScreen();         // keep the start screen distance updated
}

// step 3: move the motors depending on the mode
void moveCar() {
  if (!running) return;
  unsigned long timeInMode = millis() - modeStartMs;     // time spent in this mode

  if (mode == DRIVING) {
    setDrive(DRIVE_SPEED, DRIVE_SPEED);                  // both sides forward = straight

  } else if (mode == STOPPING) {
    stopMotors();
    if (timeInMode >= STOP_TIME_MS) changeMode(CURVING); // stopped long enough, start curving

  } else {   // CURVING
    if (CURVE_LEFT) setDrive(INNER_SPEED, OUTER_SPEED);  // left wheels slow = turn left
    else setDrive(OUTER_SPEED, INNER_SPEED);             // right wheels slow = turn right

    if (timeInMode >= CURVE_TIME_MS) {                   // curved long enough, go straight again
      closeCount = 0;
      changeMode(DRIVING);
    }
  }
}

//  SETUP / LOOP
void setup() {
  Serial.begin(9600);
  lcd.begin(16, 2);

  // ultrasonic pins
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);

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
  showScreen();
}

// runs over and over, doing the 3 steps
void loop() {
  checkButton();      // 1. was SELECT pressed?
  lookAhead();        // 2. is there an obstacle?
  moveCar();          // 3. straight / stop / curve

  // update the screen 4 times a second while running
  if (running && millis() - lastScreenMs >= 250) {
    lastScreenMs = millis();
    showScreen();
  }
}

//  MOTOR DRIVER = software PWM (pulse width modulation)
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

void lcdLine(uint8_t row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}