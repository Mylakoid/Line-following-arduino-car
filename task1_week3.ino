/*
  LINE-FOLLOWING CAR  -  black line on white
  week 3 - Task 1 pause for 3 secs when it reaches 180 cm and continue the obstacle course
  same code as week 2 but i codes so that it pauses at 180cm
*/

#include <LiquidCrystal.h>

// Types used by functions must be declared before any function
enum Key { K_NONE,
           K_RIGHT,
           K_UP,
           K_DOWN,
           K_LEFT,
           K_SELECT };
enum Mode { SETUP,
            RUNNING,
            FINISHED,
            TIMEUP,
            STOPPED };
enum Drive { FOLLOW,
             CORNER,
             SEARCH,
             REVERSE,
             HOLD };


// settings - change these to tune the car

// motors
#define FLIP_DIRECTION 0       // set 1 if the car drives BACKWARDS when it should go forward
#define SWAP_SIDES 0           // set 1 if the car steers/pivots the WRONG way
const int CRUISE_SPEED = 170;  // 0-255, straight-line speed
const int STEER_MAX = 110;     // how much the wheel speeds differ when one sensor sees black
const int TURN_SLOWDOWN = 50;  // base speed drop while steering (helps on curves)
const int STEER_RAMP_MS = 60;  // time to go from straight to full steer (bigger = smoother)
const int ACCEL_MS = 200;      // time to speed up from 0 to 255 (no sudden jerks)
const int RESUME_SPEED = 150;  // speed to restart from after a pivot
const int PIVOT_SPEED = 255;   // 90 deg corner pivot power (wiring limits each side to about half)
const int SEARCH_SPEED = 255;  // pivot power when searching for a lost line

// pause part way through the course
const float STOP_AT_CM = 180.0;           // pause once after this distance
const float BRAKE_CM = 4.0;               // car rolls a bit after power is cut (tune so it stops at 180)
const unsigned long STOP_HOLD_MS = 3000;  // how long to stay stopped (countdown keeps running)

// 90 degree corners
const unsigned long CORNER_CONFIRM_MS = 200;  // one sensor must stay black this long before pivoting
const unsigned long CORNER_MIN_MS = 150;      // pivot at least this long
const unsigned long CORNER_MAX_MS = 1000;     // give up pivoting after this long

// gaps in the line (just in case)
const float GAP_CM = 5.0;                    // longest gap between two pieces of line on your track
const float GAP_MARGIN_CM = 6.0;             // a bit extra before we say the line is lost
const unsigned long LOST_MIN_MS = 250;       // gap delay is never shorter than this
const unsigned long LOST_MAX_MS = 2000;      // ...or longer than this
const unsigned long LOST_FALLBACK_MS = 600;  // used while the wheel speed is still unknown
#define SEARCH_DEFAULT_LEFT 1                // search direction if the line was never seen

// back up if the car goes off the line
#define REVERSE_WHEN_LOST 1                // 1 = back up before searching, 0 = search straight away
const int REVERSE_SPEED = 150;             // 0-255 reverse power (all 4 wheels, full power allowed)
const float REVERSE_EXTRA_CM = 0.2;        // back up this far PAST where black was last seen
const unsigned long REVERSE_MAX_MS = 80;  // never reverse longer than this



// Finish line 
const unsigned long FINISH_CONFIRM_MS = 40;  // both sensors black this long = finish

// distance
const int ENC_SLOTS = 20;             // slots in the black encoder disc (count yours!)
const float WHEEL_DIAMETER_CM = 6;  // measured wheel
const unsigned long ENC_DEBOUNCE_US = 1500; // shortest time allowed between two counted pulses

// IR sensors
#define IR_BLACK HIGH  // module LED off = DO HIGH = over black. Change to LOW if yours is opposite.

#define DEBUG 0  // 1 = print sensor/state data to Serial Monitor (115200)


//  PINS 
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);  // DFR0009 LCD pins (D10 backlight left alone)
const uint8_t PIN_ENA = 2;
const uint8_t PIN_ENB = 3;
const uint8_t PIN_IR_LEFT = A5;    // IR sensor A (left)
const uint8_t PIN_IR_RIGHT = 13;   // IR sensor B (right), header "7"
const uint8_t PIN_KEYS = A0;       // shield buttons
const uint8_t PIN_ENC_LEFT = 12;   // encoder A (left),  header "6" = PB4
const uint8_t PIN_ENC_RIGHT = 11;  // encoder B (right), header "5" = PB3
// L298N inputs are on A1-A4 = port C bits:  IN1=A2(PC2) IN2=A1(PC1) IN3=A4(PC4) IN4=A3(PC3)


//  MOTOR DRIVER = software PWM that works with the crossed front-motor wiring
/*
  With the current wiring each motor sees (red minus black):
     A1 (left front)  = OUT4 - OUT1      A2 (left rear)  = OUT4 - OUT3
     B1 (right front) = OUT3 - OUT2      B2 (right rear) = OUT1 - OUT2
*/
#define PAT(in1, in2, in3, in4) (uint8_t)(((in1) << 2) | ((in2) << 1) | ((in4) << 3) | ((in3) << 4))
const uint8_t IN_MASK = PAT(1, 1, 1, 1);  // PAT = pattern
const uint8_t P_FWD = PAT(0, 1, 0, 1);    // mask = which input pins are switched on
const uint8_t P_BACK = PAT(1, 0, 1, 0);
const uint8_t P_LF = PAT(0, 0, 0, 1);  // left side forward only
const uint8_t P_LB = PAT(1, 1, 1, 0);  // left side back only
const uint8_t P_RF = PAT(0, 1, 0, 0);  // right side forward only
const uint8_t P_RB = PAT(1, 0, 1, 1);  // right side back only

const uint8_t PWM_STEPS = 100;
volatile uint8_t ph1Mask = 0, ph1Ticks = 0, ph2Mask = 0, ph2Ticks = 0;
volatile int8_t encDirL = 1, encDirR = 1;  // which way each side is being driven (for distance)

ISR(TIMER2_COMPA_vect) {
  static uint8_t tick = 0;
  uint8_t out = 0;
  if (tick < ph1Ticks) out = ph1Mask;
  else if (tick < (uint8_t)(ph1Ticks + ph2Ticks)) out = ph2Mask;
  PORTC = (PORTC & (uint8_t)~IN_MASK) | out;  // leaves A0 (buttons) and A5 (IR) untouched
  if (++tick >= PWM_STEPS) tick = 0;
}

static inline uint8_t pat(uint8_t p) {
  return FLIP_DIRECTION ? (p ^ IN_MASK) : p;
}

static uint8_t toTicks(int v) {
  long t = ((long)v * PWM_STEPS + 127) / 255;
  return t > PWM_STEPS ? PWM_STEPS : (uint8_t)t;
}

// left/right: -255 (full reverse) --- 255 (full forward)
void setDrive(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
#if SWAP_SIDES
  int tmp = left;
  left = right;
  right = tmp;
#endif
  uint8_t m1 = 0, t1 = 0, m2 = 0, t2 = 0;
  if (left >= 0 && right >= 0) {  // forward (or stopped)
    m1 = pat(P_FWD);
    t1 = toTicks(min(left, right));
    if (left > right) {
      m2 = pat(P_LF);
      t2 = toTicks(left - right);
    } else if (right > left) {
      m2 = pat(P_RF);
      t2 = toTicks(right - left);
    }
  } else if (left <= 0 && right <= 0) {  // reverse
    int a = -left, b = -right;
    m1 = pat(P_BACK);
    t1 = toTicks(min(a, b));
    if (a > b) {
      m2 = pat(P_LB);
      t2 = toTicks(a - b);
    } else if (b > a) {
      m2 = pat(P_RB);
      t2 = toTicks(b - a);
    }
  } else {  // pivot: sides share the period
    int a = abs(left), b = abs(right);
    if (a + b > 255) {
      a = (long)a * 255 / (a + b);
      b = 255 - a;
    }
    m1 = (left > 0) ? pat(P_LF) : pat(P_LB);
    t1 = toTicks(a);
    m2 = (right > 0) ? pat(P_RF) : pat(P_RB);
    t2 = toTicks(b);
  }
  if (t1 + t2 > PWM_STEPS) t2 = PWM_STEPS - t1;

  noInterrupts();
  ph1Mask = m1;  // ph1 = first part of each cycle
  ph1Ticks = t1; // ticks = how long it stays on
  ph2Mask = m2;  // ph2 = second part of each cycle
  ph2Ticks = t2; 
  if (left > 0) encDirL = 1;
  else if (left < 0) encDirL = -1;
  if (right > 0) encDirR = 1;
  else if (right < 0) encDirR = -1;
  interrupts();
}

void stopMotors() {
  setDrive(0, 0);
}


//  ENCODERS 
volatile long encL = 0, encR = 0;
volatile uint8_t lastPB = 0;
volatile unsigned long lastEdgeL = 0, lastEdgeR = 0;

ISR(PCINT0_vect) {  // D11 / D12 changed
  uint8_t pb = PINB; // read once, reading PINB twice could miss a pulse
  uint8_t rising = pb & ~lastPB;
  lastPB = pb;
  unsigned long now = micros();
  if ((rising & _BV(PB4)) && (now - lastEdgeL >= ENC_DEBOUNCE_US)) {
    encL += encDirL;
    lastEdgeL = now;
  }
  if ((rising & _BV(PB3)) && (now - lastEdgeR >= ENC_DEBOUNCE_US)) {
    encR += encDirR;
    lastEdgeR = now;
  }
}

float cmPerPulse;
float speedCms = 0;  // forward speed of the car, smoothed
long prevEncL = 0, prevEncR = 0;
unsigned long lastSpeedMs = 0;

void readEncoders(long &l, long &r) {
  noInterrupts();
  l = encL;
  r = encR;
  interrupts();
}

void resetEncoders() {
  noInterrupts();
  encL = 0;
  encR = 0;
  interrupts();
  prevEncL = prevEncR = 0;
  speedCms = 0;
}

float distanceCm() {
  long l, r;
  readEncoders(l, r);
  return (l + r) * 0.5f * cmPerPulse;
}

void updateSpeed(unsigned long now) {
  if (now - lastSpeedMs < 200) return;
  long l, r;
  readEncoders(l, r);
  float dt = (now - lastSpeedMs) / 1000.0f;
  float v = ((l - prevEncL) + (r - prevEncR)) * 0.5f * cmPerPulse / dt;
  speedCms = 0.5f * speedCms + 0.5f * v;
  prevEncL = l;
  prevEncR = r;
  lastSpeedMs = now;
}

// Gap delay: time to drive across the longest gap (+ margin) at the current speed
unsigned long gapDelayMs() {
  if (speedCms < 3.0f) return LOST_FALLBACK_MS;
  unsigned long d = (unsigned long)((GAP_CM + GAP_MARGIN_CM) / speedCms * 1000.0f);
  return constrain(d, LOST_MIN_MS, LOST_MAX_MS);
}


//  IR SENSORS
bool irLeftBlack() {
  return digitalRead(PIN_IR_LEFT) == IR_BLACK;
}
bool irRightBlack() {
  return digitalRead(PIN_IR_RIGHT) == IR_BLACK;
}


//  KEYPAD 
Key readKeyRaw() {
  int v = analogRead(PIN_KEYS);
  if (v < 60) return K_RIGHT;
  if (v < 200) return K_UP;
  if (v < 400) return K_DOWN;
  if (v < 600) return K_LEFT;
  if (v < 800) return K_SELECT;
  return K_NONE;
}

// UP/DOWN repeat while held
Key keyEvent() {
  static Key cand = K_NONE, stable = K_NONE;
  static unsigned long candSince = 0, pressSince = 0, lastRepeat = 0;
  unsigned long now = millis();
  Key raw = readKeyRaw();
  if (raw != cand) {
    cand = raw;
    candSince = now;
  }
  if (now - candSince < 30) return K_NONE;  // debounce
  if (cand != stable) {
    stable = cand;
    pressSince = lastRepeat = now;
    return stable;
  }
  if ((stable == K_UP || stable == K_DOWN) && now - pressSince > 500 && now - lastRepeat >= 100) {
    lastRepeat = now;
    return stable;
  }
  return K_NONE;
}


//  LCD HELPERS
void lcdLine(uint8_t row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void fmtTime(char *b, long ms) {  // mm:ss.t
  if (ms < 0) ms = 0;
  long t = ms / 100;
  snprintf(b, 10, "%02ld:%02ld.%ld", (t / 10) / 60, (t / 10) % 60, t % 10);}

void fmtCm(char *b, float cm) {  // one decimal, no float printf on AVR
  long t = lround(cm * 10);
  snprintf(b, 12, "%s%ld.%ld", t < 0 ? "-" : "", labs(t) / 10, labs(t) % 10);
}


//  PROGRAM STATE
const char *DRIVE_NAME[] = { "FOLLOW", "CORNER", "SEARCH", "BACKUP", "HOLD" };

Mode mode = SETUP;
Drive drive = FOLLOW;

// timer
const unsigned int STEP_SEC[] = { 1, 10, 60, 600 };
const char *STEP_NAME[] = { "1s", "10s", "1m", "10m" };
long setSeconds = 60;
uint8_t stepIdx = 1;
unsigned long givenMs, startMs, usedMs;
float finalDistance;

// driving
const unsigned long CONTROL_MS = 5;
unsigned long lastControl = 0, lastLcd = 0;
int steer = 0, base = 0;
int8_t lastSide = SEARCH_DEFAULT_LEFT ? 1 : -1;  // +1 = left, -1 = right
int8_t oneSide = 0;
unsigned long oneSideSince = 0;
unsigned long lastBlackMs = 0;
float lastBlackDist = 0;  // distance reading when black was last seen
unsigned long reverseStart = 0;
bool finishArmed = false, bothBlack = false;
unsigned long bothSince = 0;
int8_t cornerSide = 0;
unsigned long cornerStart = 0;
bool stopDone = false;  // so the pause only happens once
unsigned long holdStart = 0;

int approach(int cur, int target, int step) {
  if (cur < target) return min(cur + step, target);
  if (cur > target) return max(cur - step, target);
  return cur;
}


//  STATE CHANGES
void startRun() {
  givenMs = (unsigned long)setSeconds * 1000UL;
  resetEncoders();
  startMs = lastSpeedMs = lastControl = lastBlackMs = oneSideSince = millis();
  drive = FOLLOW;
  steer = 0;
  base = 0;
  oneSide = 0;
  lastSide = SEARCH_DEFAULT_LEFT ? 1 : -1;
  finishArmed = false;
  bothBlack = false;
  stopDone = false;
  mode = RUNNING;
  lcd.clear();
}

void endRun(Mode m) {
  stopMotors();
  unsigned long now = millis();
  long timeLeft = (long)givenMs - (long)(now - startMs);
  if (timeLeft < 0) timeLeft = 0;
  usedMs = givenMs - timeLeft;  // time used = time given - time left
  finalDistance = distanceCm();
  mode = m;
  lcd.clear();
}

void resumeFollow(unsigned long now) {
  drive = FOLLOW;
  steer = 0;
  base = RESUME_SPEED;
  oneSide = 0;
  oneSideSince = now;
  lastBlackMs = now;
}

void startCorner(int8_t side, unsigned long now) {
  drive = CORNER;
  cornerSide = side;
  cornerStart = now;
}

void startSearch() {
  drive = SEARCH;
}

void startHold(unsigned long now) {
  drive = HOLD;
  holdStart = now;
  stopDone = true;
  steer = 0;
  base = 0;
  stopMotors();
}

void startReverse(unsigned long now) {
  drive = REVERSE;
  reverseStart = now;
}

// pivot: side +1 = turn left, -1 = turn right
void pivot(int8_t side, int power) {
  if (side > 0) setDrive(-power, power);
  else setDrive(power, -power);
}


//  DRIVING
void controlStep(unsigned long now) {
  bool L = irLeftBlack();
  bool R = irRightBlack();

  // Finish line: both black, but only after both were white once (so the start line doesn't count)
  if (!L && !R) finishArmed = true;
  if (L && R) {
    if (!bothBlack) {
      bothBlack = true;
      bothSince = now;
    }
    if (finishArmed && now - bothSince >= FINISH_CONFIRM_MS) {
      endRun(FINISHED);
      return;
    }
  } else bothBlack = false;

  // Remember where the line was last seen
  if (L != R) lastSide = L ? 1 : -1;
  if (L || R) {
    lastBlackMs = now;
    lastBlackDist = distanceCm();
  }

  switch (drive) {
    case FOLLOW:
      {
        int8_t side = (L && !R) ? 1 : (R && !L) ? -1
                                                : 0;

        // one time pause (only from FOLLOW, so never in the middle of a pivot)
        if (!stopDone && distanceCm() >= STOP_AT_CM - BRAKE_CM) {
          startHold(now);
          break;
        }

        // 90 deg corner = same sensor black continuously for CORNER_CONFIRM_MS
        if (side != 0 && side == oneSide) {
          if (now - oneSideSince >= CORNER_CONFIRM_MS) {
            startCorner(side, now);
            break;
          }
        } else {
          oneSide = side;
          oneSideSince = now;
        }

        // line lost for longer than the gap delay = search
        if (now - lastBlackMs > gapDelayMs()) {
          if (REVERSE_WHEN_LOST) startReverse(now);
          else startSearch();
          break;
        }

        // smooth steering 
        int target = side * STEER_MAX;
        int steerStep = max(1, (int)(STEER_MAX * CONTROL_MS / STEER_RAMP_MS));
        steer = approach(steer, target, steerStep);

        // speed = slow a little while steering, speed up gently, slow down faster
        int baseTarget = CRUISE_SPEED - (long)abs(steer) * TURN_SLOWDOWN / STEER_MAX;
        int up = max(1, (int)(255L * CONTROL_MS / ACCEL_MS));
        base = approach(base, baseTarget, baseTarget > base ? up : up * 3);

        setDrive(constrain(base - steer, 0, 255), constrain(base + steer, 0, 255));
        break;
      }

    case CORNER:
      {
        pivot(cornerSide, PIVOT_SPEED);
        bool turnSide = (cornerSide > 0) ? L : R;
        bool other = (cornerSide > 0) ? R : L;
        unsigned long t = now - cornerStart;
        if (other && !turnSide) resumeFollow(now);                              // line swung past centre
        else if (t >= CORNER_MIN_MS && !turnSide && !other) resumeFollow(now);  // line now between sensors
        else if (t >= CORNER_MAX_MS) resumeFollow(now);
        break;
      }

    case REVERSE:
      {
        setDrive(-REVERSE_SPEED, -REVERSE_SPEED);                                                                          // straight back along the path it came
        if (L || R) resumeFollow(now);                                                                                     // found the line again -> follow it
        else if (distanceCm() <= lastBlackDist - REVERSE_EXTRA_CM || now - reverseStart >= REVERSE_MAX_MS) startSearch();  // back where it was, still nothing -> turn
        break;
      }

    case SEARCH:
      {
        pivot(lastSide, SEARCH_SPEED);  // keep turning until any sensor finds a line
        if (L || R) resumeFollow(now);
        break;
      }

    case HOLD:
      {
        stopMotors();
        if (now - holdStart >= STOP_HOLD_MS) {
          resumeFollow(now);
          base = 0;  // start from standstill, then speed up normally
        }
        break;
      }
  }
}


//  SCREENS
void showSetup() {
  char t[10], d[12], line[17];
  snprintf(t, sizeof(t), "%02ld:%02ld", setSeconds / 60, setSeconds % 60);  
  snprintf(line, sizeof(line), "Set %s  %s", t, STEP_NAME[stepIdx]);        
  lcdLine(0, line);
  fmtCm(d, distanceCm());
  snprintf(line, sizeof(line), "D: %scm SEL=Go", d); 
  lcdLine(1, line);
}

void showRunning(unsigned long now) {
  char t[10], d[12], line[17];
  fmtTime(t, (long)givenMs - (long)(now - startMs));
  snprintf(line, sizeof(line), "%s   %s", t, DRIVE_NAME[drive]);
  lcdLine(0, line);
  fmtCm(d, distanceCm());
  snprintf(line, sizeof(line), "D%scm %dcm/s", d, (int)lround(speedCms));
  lcdLine(1, line);
}

void showResult() {
  char t[10], d[12], line[17];
  fmtTime(t, usedMs);
  if (mode == FINISHED) snprintf(line, sizeof(line), "Time: %s", t); 
  else if (mode == TIMEUP) snprintf(line, sizeof(line), "TIME UP %s", t);
  else snprintf(line, sizeof(line), "STOP %s", t);
  lcdLine(0, line);
  fmtCm(d, finalDistance);
  snprintf(line, sizeof(line), "Dist: %scm", d); 
  lcdLine(1, line);
}


//  SETUP / LOOP
void setup() {
  lcd.begin(16, 2);

  pinMode(PIN_ENA, OUTPUT);
  digitalWrite(PIN_ENA, HIGH);  // enables always on
  pinMode(PIN_ENB, OUTPUT);
  digitalWrite(PIN_ENB, HIGH);
  pinMode(A1, OUTPUT);
  pinMode(A2, OUTPUT);
  pinMode(A3, OUTPUT);
  pinMode(A4, OUTPUT);
  digitalWrite(A1, LOW);
  digitalWrite(A2, LOW);
  digitalWrite(A3, LOW);
  digitalWrite(A4, LOW);

  pinMode(PIN_IR_LEFT, INPUT);
  pinMode(PIN_IR_RIGHT, INPUT);
  pinMode(PIN_ENC_LEFT, INPUT);
  pinMode(PIN_ENC_RIGHT, INPUT);

  cmPerPulse = PI * WHEEL_DIAMETER_CM / ENC_SLOTS;


// only starts the Serial Monitor when DEBUG is 1

#if DEBUG
  Serial.begin(115200);
#endif                  

  noInterrupts();                         // pause interrupts while setting up

  TCCR2A = _BV(WGM21);    // Timer2 counts up then restarts (CTC mode)
  TCCR2B = _BV(CS21);     // it counts once every 8 clock ticks
  OCR2A = 199;            // 200 counts = 10,000 times a second
  TCNT2 = 0;              // start from zero
  TIMSK2 = _BV(OCIE2A);   // run the motor interrupt each time

  // D11 = right encoder (PCINT3)
  // D12 = left encoder (PCINT4)
  lastPB = PINB;                          // save how the pins are now
  PCMSK0 = _BV(PCINT3) | _BV(PCINT4);     // watch D11 and D12
  PCICR |= _BV(PCIE0);                    // turn on pin change interrupts

  interrupts();                           // setup done, allow interrupts again

  stopMotors();    // car shouldn't move yet
  showSetup();     // show the time setting screen
}

void loop() {
  unsigned long now = millis();
  Key k = keyEvent();

  switch (mode) {
    case SETUP:
      if (k == K_UP) setSeconds = min(setSeconds + (long)STEP_SEC[stepIdx], 3600L);
      if (k == K_DOWN) setSeconds = max(setSeconds - (long)STEP_SEC[stepIdx], 1L);
      if (k == K_RIGHT && stepIdx < 3) stepIdx++;
      if (k == K_LEFT && stepIdx > 0) stepIdx--;
      if (k == K_SELECT) {
        startRun();
        break;
      }
      if (k != K_NONE || now - lastLcd >= 250) {
        lastLcd = now;
        showSetup();
      }  // live distance
      break;

    case RUNNING:
      if (k == K_SELECT) {
        endRun(STOPPED);
        break;
      }
      if ((long)(now - startMs) >= (long)givenMs) {
        endRun(TIMEUP);
        break;
      }
      updateSpeed(now);
      if (now - lastControl >= CONTROL_MS) {
        lastControl = now;
        controlStep(now);
        if (mode != RUNNING) break;
      }
      if (now - lastLcd >= 250) {
        lastLcd = now;
        showRunning(now);
      }
#if DEBUG
      static unsigned long lastDbg = 0;
      if (now - lastDbg >= 200) {
        lastDbg = now;
        Serial.print(irLeftBlack());
        Serial.print(' ');
        Serial.print(irRightBlack());
        Serial.print(' ');
        Serial.print(DRIVE_NAME[drive]);
        Serial.print(" v=");
        Serial.print(speedCms);
        Serial.print(" gap=");
        Serial.println(gapDelayMs());
      }
#endif
      break;

    default:  // FINISHED, TIMEUP, STOPPED
      if (now - lastLcd >= 500) {
        lastLcd = now;
        showResult();
      }
      if (k == K_SELECT) {
        mode = SETUP;
        lcd.clear();
        showSetup();
      }
      break;
  }
}