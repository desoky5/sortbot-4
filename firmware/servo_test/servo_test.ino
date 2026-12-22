/*
  SortBot-4 servo test: drive ONE servo at a time, slowly.

  Serial monitor: 115200 baud, line ending "Newline".
    0..4        select a servo and attach it (0 base, 1 shoulder, 2 elbow, 3 wrist, 4 gripper)
    s           sweep the selected servo: centre -> low -> high -> centre (its safe range)
    w           WIDE sweep 0 -> 180 -> 90 (only with the horn/link NOT mounted!)
    a <angle>   move the selected servo slowly to <angle>, e.g. "a 120"
    d           detach all servos (they go limp)
    ?           help

  Only the selected servo is powered with a signal; the others are detached, so a
  wiring mistake or a bad servo shows up on its own.

  SAFETY: when a servo is attached it jumps to CENTRE (90 deg). If the arm is
  assembled, support it by hand and keep the safe range small. Pins match
  sortbot_arm.ino. Servo power from the 6 V supply, GND shared with the Uno.
*/
#include <Servo.h>

const uint8_t N = 5;
const char *NAMES[N] = {"base", "shoulder", "elbow", "wrist", "gripper"};
const uint8_t PINS[N] = {3, 5, 6, 9, 10};

const uint8_t CENTRE = 90;
// Safe sweep range per servo for an assembled arm. The gripper's is small: a wide
// sweep drives its jaws into their end stops.
const uint8_t SAFE_LOW[N]  = {60, 60, 60, 60, 80};
const uint8_t SAFE_HIGH[N] = {120, 120, 120, 120, 100};
const uint16_t STEP_MS = 20;    // ms per degree: slow and visible

Servo servos[N];
int sel = -1;                   // selected servo, -1 = none
int angle = CENTRE;             // current angle of the selected servo

void help() {
  Serial.println(F("# Servo test. 0-4 select | s safe sweep | w wide sweep 0-180 (no horn!)"));
  Serial.println(F("#   a <angle> move | d detach all | ? help"));
  Serial.println(F("#   0 base, 1 shoulder, 2 elbow, 3 wrist, 4 gripper"));
}

void detachAll() {
  for (uint8_t i = 0; i < N; i++) if (servos[i].attached()) servos[i].detach();
  sel = -1;
}

void select(int i) {
  detachAll();
  sel = i;
  angle = CENTRE;
  servos[i].write(angle);       // set the pulse before attaching
  servos[i].attach(PINS[i]);
  Serial.print(F("# selected "));
  Serial.print(i);
  Serial.print(' ');
  Serial.print(NAMES[i]);
  Serial.print(F(" on pin "));
  Serial.print(PINS[i]);
  Serial.println(F(", at 90"));
}

void slowMove(int target) {
  target = constrain(target, 0, 180);
  while (angle != target) {
    angle += (target > angle) ? 1 : -1;
    servos[sel].write(angle);
    delay(STEP_MS);
  }
  Serial.print(F("# "));
  Serial.print(NAMES[sel]);
  Serial.print(F(" = "));
  Serial.println(angle);
}

bool needSel() {
  if (sel >= 0) return true;
  Serial.println(F("# select a servo first (0-4)"));
  return false;
}

void setup() {
  Serial.begin(115200);
  help();
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;
  char c = line[0];

  if (c >= '0' && c <= '4' && line.length() == 1) {
    select(c - '0');
  } else if (c == 's') {
    if (!needSel()) return;
    slowMove(CENTRE); slowMove(SAFE_LOW[sel]); slowMove(SAFE_HIGH[sel]); slowMove(CENTRE);
  } else if (c == 'w') {
    if (!needSel()) return;
    slowMove(0); slowMove(180); slowMove(CENTRE);
  } else if (c == 'a') {
    if (!needSel()) return;
    slowMove(line.substring(1).toInt());
  } else if (c == 'd') {
    detachAll();
    Serial.println(F("# all servos detached"));
  } else {
    help();
  }
}
