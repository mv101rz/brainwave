/*
  BRAINWAVE - colour ball sorter  (Arduino UNO side)          restart_configure
  =============================================================================
  Project pipeline (team notebook):
   1  power reaches the Pi (power bank)
   2  the Pi code starts automatically and sends "START"
   3  the Arduino moves the conveyor at 5 cm/s - it never stops for a ball
   4  a ball put at the start is seen by the IR
   5  the Arduino saves the time (ms), numbers the ball and sends "T,num"
   6  the camera starts detecting the colour straight away
   7  pink -> servo 1 (door 0)   yellow -> servo 2 (door 1)   blue -> servo 3 (door 2)
   8  the Pi answers "C,num,door,name"      e.g. "C,3,0,pink"
   9  time = distance / speed -> that servo turns 45 deg, then turns back
  10  balls and colours are counted and shown on the LCD
  11  undefined colour / not a ball (door -1): no servo turns, undefined + 1
  12  ready for the next ball

  LCD (notebook page "LCD showing")      How it counts
     Balls Count: 12                       every ball the camera decided  -> Balls Count + 1
     Pink:3    Yellow:4                    servo 1 turns -> Pink + 1, servo 2 turns -> Yellow + 1
     Blue: 4                               servo 3 turns -> Blue + 1
     Undefined: 1                          no servo turns -> Undefined + 1

  Pi -> Arduino (115200, one per line):
     START  STOP  RESET  PING  PWM,x  C,num,door,name
     N,num           the camera saw nothing for this number (false IR signal): not counted
     TEST,s          swing servo s (1..3) open for 1 s
     SERVO,s,angle   move servo s to an angle by hand
  Arduino -> Pi:
     VERSION,x  ANGLES,rest x3,open x3  READY  RUNNING  STOPPED[,no Pi]  T,num  ACK,num,name
     NOBALL,num  TOOLATE,num  LATE,num  TIMEOUT,num  COUNT,total,pink,yellow,blue,undefined

  SERVO CALIBRATION (optional, Serial Monitor, only while the belt is stopped):
     s1 s2 s3 choose | 0..180 angle | + - 5 deg | ++ -- 1 deg | c = 90 | t = test
     r = save as closed | o = save as open | p = print all | d = angles below again
  Saved angles stay in the Arduino (EEPROM) - the same place as the previous sketch,
  so angles that were already calibrated are still used.
*/
#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <LiquidCrystal_I2C.h>

// =====================================================================
// 1) MEASUREMENTS (notebook) - the SAME numbers as in pi/ball_sorter.py
// =====================================================================
const float BELT_SPEED_CM_S       = 5.0;
const float CONVEYOR_LENGTH_CM    = 80.0;   // info
const float DIST_IR_TO_CAMERA_CM  = 6.0;    // info (the Pi uses it)
const float SERVO_DIST_CM[3]      = {7.0, 30.0, 52.0};   // IR -> servo 1 / 2 / 3

const float ARM_REACH_ALONG_BELT_CM = 14.0; // open arm: shaft -> tip, measured along the belt
const float BALL_DIAMETER_CM        = 7.0;
const float OPEN_BEFORE_CM          = 5.0;  // open when the ball is this far before the shaft
const float CLOSE_AFTER_CM          = 5.0;  // extra travel after the ball passed the arm tip
// an answer is still useful until the ball reaches the middle of the open arm
const float LATEST_AFTER_SHAFT_CM   = ARM_REACH_ALONG_BELT_CM / 2;

// =====================================================================
// 2) PINS
// =====================================================================
const int  IR_PIN        = 2;
const bool IR_ACTIVE_LOW = true;
const int  MOTOR_ENA     = 5;               // L298N ENA (PWM)
const int  MOTOR_IN1     = 7;
const int  MOTOR_IN2     = 8;
const bool MOTOR_REVERSE = true;
int        MOTOR_PWM     = 255;             // 0..255 - change it until the belt really does 5 cm/s

// servo 1 = pink (left wall), servo 2 = yellow (right wall), servo 3 = blue (left wall)
const int SERVO_PIN[3]    = {9, 10, 11};
const int DEFAULT_REST[3] = {90, 55, 90};   // arm closed, along the wall      (unchanged)
const int DEFAULT_OPEN[3] = {45, 120, 35};  // arm turned across the belt      (unchanged)

// =====================================================================
// 3) OTHER SETTINGS
// =====================================================================
const byte LCD_ADDRESS = 0x27;              // 0x3F if the screen stays empty
const byte LCD_COLS = 20, LCD_ROWS = 4;     // I2C: SDA -> A4, SCL -> A5
const long SERIAL_BAUD = 115200;
const bool SERVO_SELFTEST             = true;   // each servo opens and closes once at power-up
const unsigned long IR_DEBOUNCE_MS    = 40;     // shorter signals are noise, not a ball
const unsigned long IR_REARM_MS       = 200;    // IR must be clear this long before the next ball
const unsigned long PI_TIMEOUT_MS     = 5000;   // nothing from the Pi (it sends PING) -> belt stops
const unsigned long MOTOR_RAMP_MS     = 500;    // soft start: no voltage dip when the belt starts
const unsigned long LCD_REFRESH_MS    = 5000;   // repairs the screen if motor noise garbled it

// =====================================================================
//                        NO NEED TO EDIT BELOW
// =====================================================================
LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLS, LCD_ROWS);
Servo servos[3];
int  restAngle[3], openAngle[3];
bool servoIsOpen[3] = {false, false, false};
int  calServo = -1;                         // servo being calibrated
int  testServo = -1;
unsigned long testUntil = 0;

struct Ball {
  bool active, decided, counted;
  unsigned int num;
  int8_t door;                              // 0, 1, 2
  unsigned long tDetect, tOpen, tClose;
};
const byte MAX_BALLS = 10;
Ball balls[MAX_BALLS];

unsigned int nextBallNum = 1;
unsigned int countTotal = 0, countDoor[3] = {0, 0, 0}, countUndef = 0;
bool countsChanged = false;

bool running = false;
unsigned long motorStarted = 0, lastPiMsg = 0;

bool irArmed = true, irBlocked = false;
unsigned long irBlockedSince = 0, irLastBlocked = 0;

char lineBuf[40];
byte lineLen = 0;

unsigned long cmToMs(float cm) {            // step 9: time = distance / speed
  return cm <= 0 ? 0 : (unsigned long)(cm / BELT_SPEED_CM_S * 1000.0);
}

void say(const __FlashStringHelper* what, unsigned int num) {
  Serial.print(what);
  Serial.println(num);
}

// ------------------------------- LCD (step 10) -----------------------
// lcdWant = what must be on the screen, lcdShown = what was sent. One character is sent
// per loop(), so the screen never holds up the IR, the servos or the serial port.
char lcdWant[LCD_ROWS][LCD_COLS + 1], lcdShown[LCD_ROWS][LCD_COLS];
byte lcdPos = 0, lcdCursor = 255;           // 0..79; where the LCD writes next (255 = unknown)
unsigned long lcdRefreshed = 0;

void lcdRow(byte row, const char* text) {
  byte i = 0;
  for (; i < LCD_COLS && text[i]; i++) lcdWant[row][i] = text[i];
  for (; i < LCD_COLS; i++) lcdWant[row][i] = ' ';
}

void lcdCounters() {                        // exactly the notebook page
  char t[32];
  snprintf(t, sizeof(t), "Balls Count: %u", countTotal);                   lcdRow(0, t);
  snprintf(t, sizeof(t), "Pink:%-4u Yellow:%u", countDoor[0], countDoor[1]); lcdRow(1, t);
  snprintf(t, sizeof(t), "Blue: %u", countDoor[2]);                        lcdRow(2, t);
  snprintf(t, sizeof(t), "Undefined: %u", countUndef);                     lcdRow(3, t);
}

void lcdMessage(const char* a, const char* b) {
  lcdRow(0, "BRAINWAVE");
  lcdRow(1, "Ball Sorter");
  lcdRow(2, a);
  lcdRow(3, b);
}

void lcdNibble(byte n) {                    // raw half byte to the LCD's I2C chip
  const byte LIGHT = 8, EN = 4;
  Wire.beginTransmission(LCD_ADDRESS);
  Wire.write(n | LIGHT);
  Wire.write(n | LIGHT | EN);
  Wire.write(n | LIGHT);
  Wire.endTransmission();
  delayMicroseconds(50);
}

void lcdRepair() {                          // back in step after electrical noise, no flicker
  const byte seq[] = {0x30, 0x30, 0x30, 0x20,  0x20, 0x80,  0x00, 0xC0,  0x00, 0x60};
  for (byte i = 0; i < sizeof(seq); i++) {  // 4 bit, 4 lines, on, left to right
    lcdNibble(seq[i]);
    if (i < 3) delayMicroseconds(2000);
  }
  memset(lcdShown, 0, sizeof(lcdShown));    // send everything again
  lcdCursor = 255;
}

void updateLcd() {
  if (millis() - lcdRefreshed >= LCD_REFRESH_MS) { lcdRefreshed = millis(); lcdRepair(); }
  for (byte n = 0; n < LCD_ROWS * LCD_COLS; n++) {
    byte row = lcdPos / LCD_COLS, col = lcdPos % LCD_COLS;
    if (lcdWant[row][col] != lcdShown[row][col]) {
      if (lcdCursor != lcdPos) lcd.setCursor(col, row);
      lcd.write((uint8_t)lcdWant[row][col]);
      lcdShown[row][col] = lcdWant[row][col];
      lcdPos = (lcdPos + 1) % (LCD_ROWS * LCD_COLS);
      lcdCursor = col + 1 < LCD_COLS ? lcdPos : 255;          // LCD rows are not in order
      return;
    }
    lcdPos = (lcdPos + 1) % (LCD_ROWS * LCD_COLS);
  }
}

void showCounts() {
  countsChanged = false;
  lcdCounters();
  Serial.print(F("COUNT,"));
  Serial.print(countTotal);
  for (byte d = 0; d < 3; d++) { Serial.print(','); Serial.print(countDoor[d]); }
  Serial.print(',');
  Serial.println(countUndef);
}

// ------------------------------ conveyor (step 3) --------------------
void motorUpdate() {
  if (!running) return;
  unsigned long t = millis() - motorStarted;
  analogWrite(MOTOR_ENA, t >= MOTOR_RAMP_MS ? MOTOR_PWM : (int)(MOTOR_PWM * (float)t / MOTOR_RAMP_MS));
}

void closeAllServos() {
  for (byte s = 0; s < 3; s++) { servos[s].write(restAngle[s]); servoIsOpen[s] = false; }
  testServo = calServo = -1;
}

void startConveyor() {
  lastPiMsg = millis();
  if (!running) {
    closeAllServos();
    digitalWrite(MOTOR_IN1, MOTOR_REVERSE ? LOW : HIGH);
    digitalWrite(MOTOR_IN2, MOTOR_REVERSE ? HIGH : LOW);
    motorStarted = millis();
    running = true;
  }
  Serial.println(F("RUNNING"));
  countsChanged = true;
}

void stopConveyor(const __FlashStringHelper* message) {
  running = false;
  analogWrite(MOTOR_ENA, 0);
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  for (byte i = 0; i < MAX_BALLS; i++) balls[i].active = false;
  closeAllServos();
  Serial.println(message);
}

// ------------------------------- balls -------------------------------
void newBall(unsigned long seenAt) {        // step 5
  byte slot = 0;
  for (byte i = 0; i < MAX_BALLS; i++) {
    if (!balls[i].active) { slot = i; break; }
    if ((long)(balls[i].tDetect - balls[slot].tDetect) < 0) slot = i;   // all full: oldest one
  }
  Ball& b = balls[slot];
  b.active = true;
  b.decided = b.counted = false;
  b.num = nextBallNum++;
  b.tDetect = seenAt;
  b.door = -1;
  say(F("T,"), b.num);
}

Ball* waitingBall(unsigned int num) {       // a ball that has no answer yet
  for (byte i = 0; i < MAX_BALLS; i++)
    if (balls[i].active && !balls[i].decided && balls[i].num == num) return &balls[i];
  return NULL;
}

void countUndefined(Ball* b) {              // step 11
  b->active = false;
  countTotal++;
  countUndef++;
  countsChanged = true;
}

void applyDecision(unsigned int num, int door, const char* name) {   // steps 8 + 9
  Ball* b = waitingBall(num);
  if (b == NULL) { say(F("LATE,"), num); return; }

  if (door < 0 || door > 2) {
    countUndefined(b);
    Serial.print(F("ACK,")); Serial.print(num); Serial.println(F(",undefined"));
    return;
  }
  if (millis() - b->tDetect > cmToMs(SERVO_DIST_CM[door] + LATEST_AFTER_SHAFT_CM)) {
    countUndefined(b);                      // already past its arm
    say(F("TOOLATE,"), num);
    return;
  }
  b->decided = true;
  b->door    = door;
  b->tOpen   = b->tDetect + cmToMs(SERVO_DIST_CM[door] - OPEN_BEFORE_CM);   // may be "now" already
  b->tClose  = b->tDetect + cmToMs(SERVO_DIST_CM[door] + ARM_REACH_ALONG_BELT_CM
                                   + BALL_DIAMETER_CM + CLOSE_AFTER_CM);
  countTotal++;
  countsChanged = true;
  Serial.print(F("ACK,")); Serial.print(num); Serial.print(','); Serial.println(name);
}

void updateBallsAndServos() {               // step 9
  unsigned long now = millis();
  bool want[3] = {false, false, false};
  for (byte i = 0; i < MAX_BALLS; i++) {
    Ball& b = balls[i];
    if (!b.active) continue;
    if (!b.decided) {                       // the Pi never answered
      if (now - b.tDetect > cmToMs(SERVO_DIST_CM[2] + LATEST_AFTER_SHAFT_CM)) {
        countUndefined(&b);
        say(F("TIMEOUT,"), b.num);
      }
      continue;
    }
    if ((long)(now - b.tClose) >= 0) { b.active = false; continue; }
    if ((long)(now - b.tOpen) >= 0) {
      want[b.door] = true;
      if (!b.counted) {                     // the servo turns -> its colour + 1
        b.counted = true;
        countDoor[b.door]++;
        countsChanged = true;
      }
    }
  }
  if (testServo >= 0) {
    if ((long)(now - testUntil) >= 0) testServo = -1;
    else want[testServo] = true;
  }
  for (byte s = 0; s < 3; s++) {
    if (want[s] == servoIsOpen[s]) continue;
    servos[s].write(want[s] ? openAngle[s] : restAngle[s]);
    servoIsOpen[s] = want[s];
  }
}

// ------------------------------- IR (step 4) -------------------------
void checkIR() {
  unsigned long now = millis();
  if (digitalRead(IR_PIN) == (IR_ACTIVE_LOW ? LOW : HIGH)) {
    if (!irBlocked) { irBlocked = true; irBlockedSince = now; }
    irLastBlocked = now;
    if (irArmed && now - irBlockedSince >= IR_DEBOUNCE_MS) {
      irArmed = false;
      if (running) newBall(irBlockedSince); // the moment the front of the ball arrived
    }
  } else {
    irBlocked = false;
    if (!irArmed && now - irLastBlocked >= IR_REARM_MS) irArmed = true;
  }
}

// ------------------------- servo angles / calibration ----------------
const byte CAL_MAGIC = 0xB5;                // EEPROM 0..7: magic, rest x3, open x3, checksum

void useDefaultAngles() {
  for (byte s = 0; s < 3; s++) { restAngle[s] = DEFAULT_REST[s]; openAngle[s] = DEFAULT_OPEN[s]; }
}

void loadAngles() {
  useDefaultAngles();
  byte v[6], sum = CAL_MAGIC;
  bool ok = EEPROM.read(0) == CAL_MAGIC;
  for (byte i = 0; i < 6; i++) { v[i] = EEPROM.read(1 + i); sum += v[i]; if (v[i] > 180) ok = false; }
  if (!ok || EEPROM.read(7) != sum) return; // never calibrated
  for (byte s = 0; s < 3; s++) { restAngle[s] = v[s]; openAngle[s] = v[s + 3]; }
}

void saveAngles() {
  byte sum = CAL_MAGIC;
  EEPROM.update(0, CAL_MAGIC);
  for (byte i = 0; i < 6; i++) {
    byte v = i < 3 ? restAngle[i] : openAngle[i - 3];
    EEPROM.update(1 + i, v);
    sum += v;
  }
  EEPROM.update(7, sum);
}

void printAngles() {
  Serial.print(F("ANGLES"));
  for (byte i = 0; i < 6; i++) { Serial.print(','); Serial.print(i < 3 ? restAngle[i] : openAngle[i - 3]); }
  Serial.println();
}

void calMove(int target) {                  // slow: less current, nothing breaks
  target = constrain(target, 0, 180);
  int a = servos[calServo].read();
  while (a != target) {
    a += target > a ? 1 : -1;
    servos[calServo].write(a);
    delay(12);
  }
}

bool handleCalibration(const char* c) {     // true = it was a calibration command
  bool choose = c[0] == 's' && c[1] >= '1' && c[1] <= '3' && c[2] == 0;
  bool number = c[0] >= '0' && c[0] <= '9';
  bool step   = !strcmp(c, "+") || !strcmp(c, "-") || !strcmp(c, "++") || !strcmp(c, "--");
  bool letter = c[0] != 0 && c[1] == 0 && strchr("crotpd", c[0]) != NULL;
  if (!choose && !number && !step && !letter) return false;

  if (running)     { Serial.println(F("belt is running - send STOP first")); return true; }
  if (c[0] == 'p') { printAngles(); return true; }
  if (c[0] == 'd') { useDefaultAngles(); saveAngles(); closeAllServos(); printAngles(); return true; }
  if (choose)      { calServo = c[1] - '1'; calMove(restAngle[calServo]); }
  if (calServo < 0) { Serial.println(F("choose a servo first: s1, s2 or s3")); return true; }

  int now = servos[calServo].read();
  if (number)           calMove(atoi(c));
  else if (step)        calMove(c[0] == '+' ? now + (c[1] ? 1 : 5) : now - (c[1] ? 1 : 5));
  else if (c[0] == 'c') calMove(90);
  else if (c[0] == 'r') { restAngle[calServo] = now; saveAngles(); Serial.println(F("REST saved")); }
  else if (c[0] == 'o') { openAngle[calServo] = now; saveAngles(); Serial.println(F("OPEN saved")); }
  else if (c[0] == 't') { calMove(openAngle[calServo]); delay(1000); calMove(restAngle[calServo]); }

  Serial.print(F("servo "));   Serial.print(calServo + 1);
  Serial.print(F("  angle ")); Serial.print(servos[calServo].read());
  Serial.print(F("  REST "));  Serial.print(restAngle[calServo]);
  Serial.print(F("  OPEN "));  Serial.println(openAngle[calServo]);
  return true;
}

// ------------------------------- serial ------------------------------
void handleLine(char* line) {
  lastPiMsg = millis();
  if (handleCalibration(line)) return;
  if (!strcmp(line, "PING"))  return;       // "the Pi is alive"
  if (!strcmp(line, "START")) { startConveyor(); return; }
  if (!strcmp(line, "STOP"))  { stopConveyor(F("STOPPED")); return; }
  if (!strcmp(line, "RESET")) {
    countTotal = countUndef = countDoor[0] = countDoor[1] = countDoor[2] = 0;
    countsChanged = true;
    return;
  }

  char* p = strchr(line, ',');              // NAME,value[,value[,text]]
  if (p == NULL) return;
  *p++ = 0;
  int value = atoi(p);
  char* p2 = strchr(p, ',');

  if (!strcmp(line, "C") && p2 != NULL) {
    char* name = strchr(p2 + 1, ',');
    applyDecision(value, atoi(p2 + 1), name ? name + 1 : "?");
  } else if (!strcmp(line, "N")) {          // false IR signal: forget it
    Ball* b = waitingBall(value);
    if (b != NULL) b->active = false;
    say(F("NOBALL,"), value);
  } else if (!strcmp(line, "PWM")) {
    MOTOR_PWM = constrain(value, 0, 255);
    say(F("PWM,"), MOTOR_PWM);
  } else if (!strcmp(line, "TEST") && value >= 1 && value <= 3) {
    testServo = value - 1;
    testUntil = millis() + 1000;
    say(F("TEST,"), value);
  } else if (!strcmp(line, "SERVO") && p2 != NULL && value >= 1 && value <= 3) {
    int a = constrain(atoi(p2 + 1), 0, 180);
    servos[value - 1].write(a);
    servoIsOpen[value - 1] = false;
    Serial.print(F("SERVO,")); Serial.print(value); Serial.print(','); Serial.println(a);
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = 0;
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}

// -------------------------------- main -------------------------------
void setup() {
  pinMode(MOTOR_ENA, OUTPUT);
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  analogWrite(MOTOR_ENA, 0);                // belt stays still until the Pi says START
  pinMode(IR_PIN, INPUT);
  Serial.begin(SERIAL_BAUD);

  loadAngles();
  for (byte s = 0; s < 3; s++) {
    servos[s].write(restAngle[s]);          // angle before attach -> no jump
    servos[s].attach(SERVO_PIN[s]);
  }

  Wire.begin();
  Wire.setWireTimeout(5000, true);          // a loose LCD wire must not freeze the machine
  lcd.init();
  lcd.backlight();
  lcdMessage("Starting...", "");
  for (byte i = 0; i < LCD_ROWS * LCD_COLS; i++) updateLcd();

  if (SERVO_SELFTEST) {                     // you should SEE servo 1, 2, 3 swing in turn
    for (byte s = 0; s < 3; s++) {
      servos[s].write(openAngle[s]);
      delay(400);
      servos[s].write(restAngle[s]);
      delay(500);
    }
  }
  lcdMessage("Waiting for Pi...", "");
  Serial.println(F("VERSION,RC1"));
  printAngles();
  Serial.println(F("READY"));
}

void loop() {
  readSerial();
  if (running && millis() - lastPiMsg > PI_TIMEOUT_MS) {
    stopConveyor(F("STOPPED,no Pi"));
    lcdRow(0, "Waiting for Pi...");
  }
  motorUpdate();
  checkIR();
  updateBallsAndServos();
  if (countsChanged) showCounts();
  updateLcd();
}
