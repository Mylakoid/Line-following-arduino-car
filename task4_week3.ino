/*
  Week 3 - Task 4: Bluetooth remote control car (HC-05)
  uses the code from the Bluetooth phone app, with my own pins
  F = forward, B = backward, L = spin left, R = spin right

  wiring: HC-05 VCC -> 5V, GND -> GND, TXD -> A5
          HC-05 RXD -> D12 through a voltage divider (RXD needs about 3.3V)
*/

#include <LiquidCrystal.h>
#include <SoftwareSerial.h>

// settings - change these to tune the car
const long BLUETOOTH_BAUD = 9600;       // the HC-05's normal speed (some use 38400)

#define RENAME_MODULE 0                 // 1 = rename the HC-05 at start, 0 = normal driving
const char *NEW_NAME = "monkeyE18";     // the new Bluetooth name (doesn't work rip)

const int SPEED_1 = 65;                 // power when the app sends '1'
const int SPEED_2 = 130;                // '2'
const int SPEED_3 = 195;                // '3'
const int SPEED_4 = 255;                // '4' (the car starts at this speed)
const int CURVE_DIVIDER = 4;            // G H I J: slow side runs at speed / CURVE_DIVIDER
const int MIN_MOVING_SPEED = 90;        // slow side never goes below this (or the wheel stalls)

// 0 = keep doing the last command until S is sent
// 1000 = stop if nothing arrives for 1 second (like phone disconnects)
const unsigned long SAFETY_STOP_MS = 0;

#define FLIP_DIRECTION 0                // set 1 if the car drives BACKWARDS when it should go forward
#define SWAP_SIDES 0                    // set 1 if the car turns the WRONG way

//  PINS
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);    
const uint8_t PIN_ENA = 2;              // L298N A
const uint8_t PIN_ENB = 3;              // L298N B
const uint8_t PIN_KEYS = A0;            // shield buttons
const uint8_t PIN_BT_RX = A5;          
const uint8_t PIN_BT_TX = 12;           
const uint8_t PIN_LED = 13;           
// L298N inputs are on A1-A4

SoftwareSerial bluetooth(PIN_BT_RX, PIN_BT_TX);   // a second serial port made in software

//  VARIABLES
char lastCommand = 'S';                 // last command received (starts as stop)
int driveSpeed = SPEED_4;               // motor power now (0-255)
unsigned long lastCommandMs = 0;        // when the last command arrived
unsigned long lastScreenMs = 0;         // when the screen was last updated
int commandCount = 0;                   // how many commands received

// these functions are written further down
void setDrive(int left, int right);     // wheel power: -255 (backwards) to 255 (forwards)
void stopMotors();
bool selectPressed();
void lcdLine(uint8_t row, const char *text);

//  MAIN PROGRAM
// move the motors to match the last command
void applyCommand() {
  int slow = max(driveSpeed / CURVE_DIVIDER, MIN_MOVING_SPEED);   // slow side of a curve
  if (slow > driveSpeed) slow = driveSpeed;

  if (lastCommand == 'F') setDrive(driveSpeed, driveSpeed);          // both sides forward
  else if (lastCommand == 'B') setDrive(-driveSpeed, -driveSpeed);   // both sides backward
  else if (lastCommand == 'L') setDrive(-driveSpeed, driveSpeed);    // spin left
  else if (lastCommand == 'R') setDrive(driveSpeed, -driveSpeed);    // spin right
  else if (lastCommand == 'G') setDrive(slow, driveSpeed);           // forward + left (left side slower)
  else if (lastCommand == 'H') setDrive(driveSpeed, slow);           // forward + right (right side slower)
  else if (lastCommand == 'I') setDrive(-slow, -driveSpeed);         // backward + left
  else if (lastCommand == 'J') setDrive(-driveSpeed, -slow);         // backward + right
  else stopMotors();                                                 // 'S' or anything else = stop
}

// show the last command and speed on the LCD
void showScreen() {
  char line[17];
  lcdLine(0, "BLUETOOTH CAR");
  snprintf(line, sizeof(line), "Cmd:%c Spd:%d", lastCommand, driveSpeed);
  lcdLine(1, line);
}


// send a command to the HC-05 (AT mode) and collect the reply
void atCommand(const char *command, char *reply, int replySize, unsigned long waitMs) {
  int n = 0;
  while (bluetooth.available() > 0) bluetooth.read();      // throw away old letters
  bluetooth.print(command);
  bluetooth.print("\r\n");                                  // AT commands end with Enter
  unsigned long start = millis();
  while (millis() - start < waitMs && n < replySize - 1) {
    if (bluetooth.available() > 0) reply[n++] = bluetooth.read();
  }
  reply[n] = 0;                                            // end of text
}

void renameModule() {
  char reply[40];
  char command[40];

  bluetooth.begin(38400);                                  // AT mode always uses 38400
  lcdLine(0, "Renaming HC-05..");
  lcdLine(1, NEW_NAME);
  delay(500);

  // keep sending "AT" until it answers OK. it only answers in AT mode, so if the screen
  // says "Need AT mode", hold the HC-05 button and switch its power off and on
  while (true) {
    atCommand("AT", reply, sizeof(reply), 800);
    if (strstr(reply, "OK") != NULL) break;                // answered, so we are in AT mode
    lcdLine(0, "Need AT mode:");
    lcdLine(1, "hold btn+repower");
  }
  lcdLine(0, "AT mode OK!");
  delay(500);

  snprintf(command, sizeof(command), "AT+NAME=%s", NEW_NAME);
  atCommand(command, reply, sizeof(reply), 1500);          // set the new name
  bool done = (strstr(reply, "OK") != NULL);

  lcdLine(0, done ? "Name set! Now:" : "Rename FAILED");
  lcdLine(1, done ? "RENAME_MODULE 0" : "try again");
  while (true) { }                                         // stop here: set RENAME_MODULE to 0 and upload again
}

// step 1: read letters from the phone
void readBluetooth() {
  while (bluetooth.available() > 0) {              // while letters are waiting
    char c = bluetooth.read();                     // take one letter

    if (c == 'F' || c == 'B' || c == 'L' || c == 'R' || c == 'G' || c == 'H' ||
        c == 'I' || c == 'J' || c == 'S') {
      lastCommandMs = millis();
      if (c != lastCommand) {                      // only act when the command changes
        lastCommand = c;                           // (apps repeat the letter while a button is held)
        commandCount++;
        applyCommand();
        bluetooth.print("OK ");                    // tell the phone we got it
        bluetooth.println(c);
      }
    } else if (c >= '1' && c <= '4') {             // speed buttons
      if (c == '1') driveSpeed = SPEED_1;
      else if (c == '2') driveSpeed = SPEED_2;
      else if (c == '3') driveSpeed = SPEED_3;
      else driveSpeed = SPEED_4;
      lastCommandMs = millis();
      applyCommand();                              // use the new speed straight away
    } else if (c == 'U') {
      digitalWrite(PIN_LED, HIGH);                 // headlight on
    } else if (c == 'u') {
      digitalWrite(PIN_LED, LOW);                  // headlight off
    }
    // anything else (like 'Y' for horn) is ignored
  }
}

// step 2: SELECT button and safety timeout
void checkSafety() {
  if (selectPressed()) {                       // SELECT = emergency stop
    lastCommand = 'S';
    stopMotors();
    showScreen();
  }

  // optional: stop if the phone is quiet too long
  if (SAFETY_STOP_MS > 0 && lastCommand != 'S' && millis() - lastCommandMs > SAFETY_STOP_MS) {
    lastCommand = 'S';
    stopMotors();
  }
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

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  stopMotors();

#if RENAME_MODULE
  renameModule();                    // never returns, stops after renaming
#endif

  bluetooth.begin(BLUETOOTH_BAUD);   // normal driving
  showScreen();
}

// runs over and over
void loop() {
  readBluetooth();    // 1. new letters from the phone?
  checkSafety();      // 2. SELECT pressed? phone quiet?

  // update the screen 4 times a second
  if (millis() - lastScreenMs >= 250) {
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

// print one line on the LCD (padded to wipe old letters)
void lcdLine(uint8_t row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}