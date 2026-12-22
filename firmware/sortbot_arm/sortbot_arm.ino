/*
  SortBot-4 arm firmware (Arduino Uno).

  Simple sorting logic:
    - The base stays at BASE_HOME while picking: only shoulder, elbow, wrist and
      gripper move to pick the box at the pick spot.
    - USE_BASE = true:  the arm lifts, ONLY THE BASE rotates to the colour's angle
      (DROP_BASE[]), the arm lowers into DROP_AT (same for every colour), opens.
    - USE_BASE = false: the base never moves. The three places are in a line in
      front of the arm; the arm moves to the colour's pose DROP_LINE[] (gripper a
      few cm above its place) and opens there.
    Then everything returns home.

  Protocol: ../../PROTOCOL.md  (115200 baud, one line per message, '\n' ended)
    laptop -> R / G / B   sort the box at the pick spot into that colour's place
    laptop -> H           go home (test)
    uno    -> READY       at home, ready for the next box (after boot and after every DONE)
    uno    -> BUSY        command accepted, moving
    uno    -> DONE        sequence finished, back home
    uno    -> ERR <text>  unknown command, or command received while busy
    uno    -> # ...       debug text (the laptop ignores it)

  Teaching commands (serial monitor only, the laptop never sends them):
    J <joint> <angle>     move one joint smoothly, e.g. "J 1 120"  (0 base .. 4 gripper)
    P                     print all joint angles, to paste into the poses below
    C                     close the gripper to GRIP_CLOSED and keep holding (grip test)
    O                     open the gripper and switch it off

  Wiring: servo signals on pins 3, 5, 6, 9, 10 (pins 0/1 are the USB serial link).
  Servos are powered from the 6 V supply, NOT the Uno 5V pin. Supply GND to Uno GND.

  NOT TAUGHT YET: every arm pose starts at 90/90/90, the position all servos were
  tested at, so the first power-up is safe. Teach the real poses with J and P.
*/
#include <Servo.h>

// ---------------------------------------------------------------- hardware
const uint8_t N_JOINTS = 5;
enum Joint { BASE, SHOULDER, ELBOW, WRIST, GRIPPER };
const char *JOINT_NAMES[N_JOINTS] = {"base", "shoulder", "elbow", "wrist", "gripper"};
const uint8_t PINS[N_JOINTS]      = {3, 5, 6, 9, 10};

// Software limits (degrees). The base stays away from 0/180: driving it into its
// end stop stalled it during testing. The gripper jaws hit a mechanical stop
// (5 mm gap) before ~95 deg, so the gripper is kept below that.
const uint8_t MIN_DEG[N_JOINTS] = {20, 80, 0, 0, 55};  // shoulder horn re-fitted: 90 = link vertical, lower = leans back
const uint8_t MAX_DEG[N_JOINTS] = {160, 165, 180, 180, 92};

// ---------------------------------------------------------------- mode
// false until the base turns freely (friction fix): sort with the arm only.
const bool USE_BASE = false;

// false while the gripper is jammed: it is never powered, the box is put into the
// jaws by hand at the pick pose and taken out by hand at the drop place.
const bool USE_GRIPPER = false;
const uint16_t LOAD_MS   = 6000;  // pause at the pick pose: put the box in the jaws
const uint16_t UNLOAD_MS = 3000;  // pause at the drop place: take the box out

// ---------------------------------------------------------------- base angles
const uint8_t BASE_HOME = 90;            // home AND pick: the pick spot is in front of the base
const uint8_t DROP_BASE[3] = {
  30,    // red
  60,    // green
  150,   // blue
};

// ---------------------------------------------------------------- arm poses
// {shoulder, elbow, wrist}. Base and gripper are set separately.
struct ArmPose { uint8_t s, e, w; };

// HOME: arm folded and raised, out of the camera's view of the pick spot.
const ArmPose HOME       = {90, 90, 90};
const ArmPose PICK_ABOVE = {125, 90, 90}; // RE-TAUGHT 2026-12-22 (shoulder horn re-fitted): ~10 cm above the box
const ArmPose PICK_AT    = {140, 90, 90}; // RE-TAUGHT 2026-12-22: box between the jaws at table level
const ArmPose DROP_AT    = {90, 90, 90};  // USE_BASE: arm lowered at the drop place (same for all colours)

// USE_BASE = false: one pose per colour, gripper a few cm above that place.
const ArmPose DROP_LINE[3] = {
  {120, 100, 90}, // red    RE-TAUGHT 2026-12-22: near end, ~5 cm above the red place
  {140, 70, 90},  // green  RE-TAUGHT 2026-12-22: middle, ~5 cm above the green place
  {155, 50, 90},  // blue   RE-TAUGHT 2026-12-22: far end, ~5 cm above the blue place
};

// The gripper is powered only while it moves or holds a box; otherwise it is
// switched off (detached), so it never hums against its mechanical stop.
const uint8_t GRIP_OPEN   = 60;   // wide: 80 was too narrow to go around the box
const uint8_t GRIP_CLOSED = 90;   // jaws touch a 20-40 mm box at 87; +3 deg squeeze

// ---------------------------------------------------------------- motion settings
const uint16_t STEP_MS   = 15;   // ms per 1-degree step of the longest-moving joint
const uint16_t GRIP_MS   = 400;  // wait after opening/closing the gripper
const uint16_t SETTLE_MS = 200;  // pause after reaching a pose

Servo servos[N_JOINTS];
float cur[N_JOINTS];             // current commanded angle of each joint

// ---------------------------------------------------------------- serial input
char lineBuf[32];
uint8_t lineLen = 0;

// Collects characters; returns true when a full line is in lineBuf (upper case, no \r\n).
bool readLine() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      bool full = lineLen > 0;
      lineLen = 0;
      if (full) return true;
      continue;
    }
    if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = toupper(c);
  }
  return false;
}

// While moving, any command is refused (PROTOCOL rule 2).
void serviceSerialWhileBusy() {
  if (readLine()) {
    Serial.print(F("ERR busy "));
    Serial.println(lineBuf);
  }
}

void wait(uint16_t ms) {
  unsigned long until = millis() + ms;
  while ((long)(until - millis()) > 0) serviceSerialWhileBusy();
}

// ---------------------------------------------------------------- motion
uint8_t clampJoint(uint8_t j, int deg) {
  if (deg < MIN_DEG[j]) return MIN_DEG[j];
  if (deg > MAX_DEG[j]) return MAX_DEG[j];
  return deg;
}

// Moves all joints together so they arrive at the same time, 1 degree per STEP_MS
// for the joint with the longest travel. No jumps.
void moveTo(const uint8_t target[N_JOINTS]) {
  float start[N_JOINTS], goal[N_JOINTS];
  float longest = 0;
  for (uint8_t j = 0; j < N_JOINTS; j++) {
    start[j] = cur[j];
    goal[j] = clampJoint(j, target[j]);
    longest = max(longest, fabs(goal[j] - start[j]));
  }
  uint16_t steps = max(1, (int)ceil(longest));
  for (uint16_t s = 1; s <= steps; s++) {
    float t = (float)s / steps;
    for (uint8_t j = 0; j < N_JOINTS; j++) {
      cur[j] = start[j] + (goal[j] - start[j]) * t;
      servos[j].write((int)round(cur[j]));
    }
    unsigned long until = millis() + STEP_MS;
    while ((long)(until - millis()) > 0) serviceSerialWhileBusy();
  }
}

// Move a single joint, the others stay where they are.
void moveJoint(uint8_t j, uint8_t deg) {
  uint8_t t[N_JOINTS];
  for (uint8_t k = 0; k < N_JOINTS; k++) t[k] = (uint8_t)round(cur[k]);
  t[j] = deg;
  moveTo(t);
}

// Move shoulder, elbow and wrist together; base and gripper stay.
void moveArm(const ArmPose &p) {
  uint8_t t[N_JOINTS] = {(uint8_t)round(cur[BASE]), p.s, p.e, p.w, (uint8_t)round(cur[GRIPPER])};
  moveTo(t);
  wait(SETTLE_MS);
}

void rotateBase(uint8_t deg) { moveJoint(BASE, deg); wait(SETTLE_MS); }

void gripperPower(bool on) {
  if (on && !servos[GRIPPER].attached()) {
    servos[GRIPPER].write((int)round(cur[GRIPPER]));
    servos[GRIPPER].attach(PINS[GRIPPER]);
  } else if (!on && servos[GRIPPER].attached()) {
    servos[GRIPPER].detach();
  }
}

// hold = true keeps the gripper powered afterwards (it is carrying a box).
void setGripper(uint8_t deg, bool hold) {
  if (!USE_GRIPPER) return;     // gripper disabled: never powered
  gripperPower(true);
  moveJoint(GRIPPER, deg);
  wait(GRIP_MS);
  if (!hold) gripperPower(false);
}

// ---------------------------------------------------------------- sequences
void goHome() {
  moveArm(HOME);                // lift/fold first, so the base never turns with the arm low
  rotateBase(BASE_HOME);
  setGripper(GRIP_OPEN, false); // rest open and unpowered: silent
}

void sortBox(uint8_t colour) {  // 0 red, 1 green, 2 blue
  // 1. pick (base stays at BASE_HOME)
  setGripper(GRIP_OPEN, false);
  moveArm(PICK_ABOVE);
  moveArm(PICK_AT);
  setGripper(GRIP_CLOSED, true);  // grasp and keep holding
  if (!USE_GRIPPER) {
    Serial.println(F("# load the box into the jaws now"));
    wait(LOAD_MS);
  }
  moveArm(PICK_ABOVE);          // lift straight up

  if (USE_BASE) {
    // 2. carry: only the base turns, with the box lifted
    rotateBase(DROP_BASE[colour]);
    // 3. drop
    moveArm(DROP_AT);
    setGripper(GRIP_OPEN, false); // release, then gripper unpowered
    moveArm(PICK_ABOVE);          // back off upward before turning
  } else {
    // 2+3. base stays: reach the colour's place in front and release
    moveArm(DROP_LINE[colour]);
    setGripper(GRIP_OPEN, false);
    if (!USE_GRIPPER) {
      Serial.println(F("# take the box out now"));
      wait(UNLOAD_MS);
    }
    moveArm(PICK_ABOVE);
  }

  // 4. home
  goHome();
}

void finish() {
  Serial.println(F("DONE"));
  Serial.println(F("READY"));
}

// ---------------------------------------------------------------- teaching
void printPose() {
  Serial.print(F("# base "));
  Serial.print((int)round(cur[BASE]));
  Serial.print(F("  arm {"));
  Serial.print((int)round(cur[SHOULDER])); Serial.print(F(", "));
  Serial.print((int)round(cur[ELBOW]));    Serial.print(F(", "));
  Serial.print((int)round(cur[WRIST]));
  Serial.print(F("}  gripper "));
  Serial.print((int)round(cur[GRIPPER]));
  Serial.println(servos[GRIPPER].attached() ? F(" (powered)") : F(" (off)"));
}

void jog(const char *args) {    // "J 1 120"
  int j, deg;
  if (sscanf(args, "%d %d", &j, &deg) != 2 || j < 0 || j >= N_JOINTS) {
    Serial.println(F("ERR usage: J <joint 0-4> <angle>"));
    return;
  }
  uint8_t c = clampJoint(j, deg);
  if (c != deg) {
    Serial.print(F("# clamped to limit "));
    Serial.println(c);
  }
  if (j == GRIPPER) gripperPower(true);
  moveJoint(j, c);
  if (j == GRIPPER) { wait(GRIP_MS); gripperPower(false); }  // silent after teaching moves
  Serial.print(F("# "));
  Serial.print(JOINT_NAMES[j]);
  Serial.print('=');
  Serial.println(c);
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  // Write HOME before attach so the first pulse is already the home angle
  // (avoids the servos jumping somewhere else at power-up).
  cur[BASE] = BASE_HOME;
  cur[SHOULDER] = HOME.s;
  cur[ELBOW] = HOME.e;
  cur[WRIST] = HOME.w;
  cur[GRIPPER] = GRIP_OPEN;
  for (uint8_t j = 0; j < GRIPPER; j++) {   // gripper stays unpowered until needed
    servos[j].write((int)cur[j]);
    servos[j].attach(PINS[j]);
  }
  delay(1000);                  // let the servos reach home
  Serial.println(F("# SortBot-4 arm at home"));
  Serial.println(F("READY"));
}

void loop() {
  if (!readLine()) return;
  const char *cmd = lineBuf;

  int colour = -1;
  if (strcmp(cmd, "R") == 0) colour = 0;
  else if (strcmp(cmd, "G") == 0) colour = 1;
  else if (strcmp(cmd, "B") == 0) colour = 2;

  if (colour >= 0) {
    Serial.println(F("BUSY"));
    sortBox(colour);
    finish();
  } else if (strcmp(cmd, "H") == 0) {
    Serial.println(F("BUSY"));
    goHome();
    finish();
  } else if (cmd[0] == 'J' && (cmd[1] == ' ' || cmd[1] == '\0')) {
    jog(cmd + 1);
  } else if (strcmp(cmd, "P") == 0) {
    printPose();
  } else if (strcmp(cmd, "C") == 0) {
    setGripper(GRIP_CLOSED, true);
    Serial.println(F("# gripper closed, holding"));
  } else if (strcmp(cmd, "O") == 0) {
    setGripper(GRIP_OPEN, false);
    Serial.println(F("# gripper open, off"));
  } else {
    Serial.print(F("ERR unknown "));
    Serial.println(cmd);
  }
}
