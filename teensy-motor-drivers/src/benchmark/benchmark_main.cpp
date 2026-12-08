// =====================================================================
// Ava motor benchmark - Step 5: read-only ping of the leg and chest motors
//
// Sends only STAT (status) and EEP-read (model number) requests.
// It never switches torque on, never writes a register, never moves a motor.
// (Exceptions you must type on purpose: led / ledrange write the LED in RAM,
//  init writes reply policy + clears errors in RAM, id writes the ID to EEPROM.)
//
//   Left leg  = bus 1 = Teensy Serial1 (RX1 = pin 0,  TX1 = pin 1)
//   Right leg = bus 2 = Teensy Serial2 (RX2 = pin 7,  TX2 = pin 8)
//   Chest     = bus 3 = Teensy Serial3 (RX3 = pin 15, TX3 = pin 14)
//
// Arms (buses 4, 5) and neck are not part of this benchmark. The two shoulders
// sit on the chest bus, so they are pinged there for status only.
// =====================================================================
#include <Arduino.h>
#include <SerialBusManager.h>

// ---------- what we expect to find on each bus ----------
struct ExpectedMotor {
  uint8_t     id;      // servo ID on its bus
  const char* joint;   // joint name (URDF)
  uint16_t    model;   // model register: 0x0601 = DRS-0601, 0x0602 = DRS-0602
};

// The same five motors, in chain order, on each leg
const ExpectedMotor LEG_MOTORS[] = {
  {1, "pelvis-lift",  0x0601},
  {2, "pelvis-twist", 0x0601},
  {3, "thigh",        0x0601},
  {4, "knee",         0x0602},
  {5, "ankle",        0x0601},
};

// Chest bus, in chain order. The two shoulders (DRS-0602) share this bus and are
// included only so their status (bad packets, red-LED errors) can be read.
// ID -> joint follows lib/RPIComs/motorDefs.h:
//   ID 1: DRS-0602                    -> right shoulder
//   ID 2: DRS-0602                    -> left shoulder
//   ID 3: can turn 360 deg            -> chest-yaw   (URDF chestturn)
//   ID 4: +/-45 deg, could do more    -> chest-roll  (URDF waistlean)
//   ID 5: -40..25 deg                 -> chest-pitch (URDF abdominalcrunch)
// If the hardware is wired differently, change only this table.
const ExpectedMotor CHEST_MOTORS[] = {
  {1, "r-shoulder",  0x0602},
  {2, "l-shoulder",  0x0602},
  {3, "chest-yaw",   0x0601},
  {4, "chest-roll",  0x0601},
  {5, "chest-pitch", 0x0601},
};

#define COUNT_OF(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))
const uint8_t MAX_MOTORS_PER_BUS = 8;  // size of the per-bus counters in stress()

struct MotorBus {
  uint8_t              busId;   // SerialBusManager bus number (bus N = Teensy SerialN)
  const char*          name;
  HardwareSerial*      port;    // the same UART, used only to throw away stale bytes
  const char*          pins;
  const ExpectedMotor* motors;  // motors we expect to answer on this bus
  uint8_t              motorCount;
};

MotorBus BUSES[] = {
  {1, "LEFT LEG",  &Serial1, "RX1 = pin 0, TX1 = pin 1",   LEG_MOTORS,   COUNT_OF(LEG_MOTORS)},
  {2, "RIGHT LEG", &Serial2, "RX2 = pin 7, TX2 = pin 8",   LEG_MOTORS,   COUNT_OF(LEG_MOTORS)},
  {3, "CHEST",     &Serial3, "RX3 = pin 15, TX3 = pin 14", CHEST_MOTORS, COUNT_OF(CHEST_MOTORS)},
};
const uint8_t BUS_COUNT = COUNT_OF(BUSES);

const uint32_t SUPPORTED_BAUDS[] = {57600, 115200, 200000, 250000,
                                    400000, 500000, 666666, 1000000};
uint32_t busBaud = 115200;  // HerkuleX factory default; Ava's firmware also uses it

// ---------- helpers ----------
void flushInput(HardwareSerial* port) {
  while (port->available() > 0) port->read();
}

void modelName(uint16_t model, char* out, size_t len) {
  snprintf(out, len, "DRS-%04X", model);
}

MotorBus* findBus(int busId) {
  for (uint8_t i = 0; i < BUS_COUNT; i++) if (BUSES[i].busId == busId) return &BUSES[i];
  return nullptr;
}

bool parseColor(String color, LED_STATE& c) {
  color.trim();
  if      (color == "green") c = LED_GREEN;
  else if (color == "blue")  c = LED_BLUE;
  else if (color == "red")   c = LED_RED;
  else if (color == "off")   c = LED_OFF;
  else return false;
  return true;
}

void printErrorMeaning(uint8_t e) {
  if (e == 0x00) { Serial.print("no errors"); return; }
  if (e & 0x01) Serial.print("input-voltage ");
  if (e & 0x02) Serial.print("pot-limit ");
  if (e & 0x04) Serial.print("over-temperature ");
  if (e & 0x08) Serial.print("invalid-packet ");
  if (e & 0x10) Serial.print("overload ");
  if (e & 0x20) Serial.print("driver-fault ");
  if (e & 0x40) Serial.print("EEPROM-distorted ");
}

void printDetailProblems(uint8_t d) {
  if (d & 0x04) Serial.print("checksum-error ");
  if (d & 0x08) Serial.print("unknown-command ");
  if (d & 0x10) Serial.print("register-range ");
  if (d & 0x20) Serial.print("garbage-detected ");
}

void printHelp() {
  Serial.println();
  Serial.println("Buses: 1 = left leg, 2 = right leg, 3 = chest (IDs 1-5: R shoulder, L shoulder, yaw, roll, pitch)");
  Serial.println("Commands (type one, then press Enter):");
  Serial.println("  ping         ask each bus's expected motors for status and model (read-only)");
  Serial.println("  scan         ask every ID 0-253 on all three buses (read-only, ~6 s)");
  Serial.println("  stress [n]   repeat STAT n times (default 100) on each bus, count replies");
  Serial.println("  led <id> <color>  set one ID's LED on all buses: green, blue, red or off (nothing stored)");
  Serial.println("  ledrange <a> <b> <color>  set the LED on IDs a..b (finds a motor that can't reply)");
  Serial.println("  id <bus> <old> <new>  change one motor's ID (stored in the motor)");
  Serial.println("  init         all motors on all buses: reply policy 1 + clear errors (RAM only)");
  Serial.println("  baud <rate>  change the Teensy's bus speed for searching (motors unchanged)");
  Serial.println("  help         show this list");
  Serial.println();
}

// ---------- ping: the expected IDs on each bus ----------
uint8_t pingBus(MotorBus& mb) {
  HerkulexClass& bus = SerialBusManager::getBus(mb.busId);
  uint8_t answered = 0, ok = 0;

  Serial.printf("\n== %s  (bus %u, Teensy %s, %lu baud) ==\n",
                mb.name, mb.busId, mb.pins, (unsigned long)busBaud);
  Serial.println("  ID  joint         model     reply     error  detail  torque  meaning");

  for (uint8_t i = 0; i < mb.motorCount; i++) {
    const ExpectedMotor& m = mb.motors[i];
    uint8_t err = 0, det = 0;
    uint16_t model = 0;

    flushInput(mb.port);
    bool statOk = bus.stat(m.id, &err, &det);
    delay(5);

    if (!statOk) {
      Serial.printf("  %2u  %-12s  --------  NO REPLY  --     --      --      no answer from this ID\n",
                    m.id, m.joint);
      continue;
    }
    answered++;

    flushInput(mb.port);
    bool modelOk = bus.getModel(m.id, &model);
    delay(5);

    char name[12];
    if (modelOk) modelName(model, name, sizeof(name));
    else         snprintf(name, sizeof(name), "unknown");

    const char* reply = "OK";
    if (!modelOk)                reply = "MODEL?";
    else if (model != m.model)   reply = "WRONG";
    else if (err != 0x00)        reply = "ERROR";

    Serial.printf("  %2u  %-12s  %-8s  %-8s  0x%02X   0x%02X    %-6s  ",
                  m.id, m.joint, name, reply, err, det, (det & 0x40) ? "on" : "off");
    if (!modelOk) {
      Serial.print("answered STAT but not the model read; ");
    } else if (model != m.model) {
      char want[12];
      modelName(m.model, want, sizeof(want));
      Serial.printf("expected %s; ", want);
    }
    printErrorMeaning(err);
    printDetailProblems(det);
    Serial.println();

    if (strcmp(reply, "OK") == 0) ok++;
  }

  Serial.printf("  %s: %u of %u motors answered, %u of %u OK\n",
                mb.name, answered, mb.motorCount, ok, mb.motorCount);
  return ok;
}

void ping() {
  uint8_t ok = 0, total = 0;
  for (uint8_t i = 0; i < BUS_COUNT; i++) {
    ok    += pingBus(BUSES[i]);
    total += BUSES[i].motorCount;
  }
  Serial.printf("\nPING RESULT: %s (%u of %u motors OK)\n\n",
                ok == total ? "PASS" : "FAIL", ok, total);
}

// ---------- scan: every ID 0-253 on each bus ----------
void scanBus(MotorBus& mb) {
  HerkulexClass& bus = SerialBusManager::getBus(mb.busId);
  uint8_t found = 0;

  Serial.printf("\n== %s: scanning IDs 0-253 at %lu baud ==\n",
                mb.name, (unsigned long)busBaud);

  for (uint16_t id = 0; id <= 253; id++) {
    uint8_t err = 0, det = 0;
    flushInput(mb.port);
    if (!bus.stat((uint8_t)id, &err, &det)) continue;

    uint16_t model = 0;
    delay(5);
    flushInput(mb.port);
    char name[12];
    if (bus.getModel((uint8_t)id, &model)) modelName(model, name, sizeof(name));
    else                                   snprintf(name, sizeof(name), "unknown");

    Serial.printf("  found ID %3u  model %-8s  error 0x%02X  detail 0x%02X\n",
                  id, name, err, det);
    found++;
    delay(5);
  }
  Serial.printf("  %s: %u motor(s) found\n", mb.name, found);
}

void scan() {
  for (uint8_t i = 0; i < BUS_COUNT; i++) scanBus(BUSES[i]);
  Serial.println();
}

// ---------- stress: repeat STAT many times, count replies per ID ----------
void stressBus(MotorBus& mb, uint16_t rounds) {
  HerkulexClass& bus = SerialBusManager::getBus(mb.busId);
  uint16_t okCount[MAX_MOTORS_PER_BUS] = {0};
  uint8_t n = min(mb.motorCount, MAX_MOTORS_PER_BUS);

  Serial.printf("\n== %s: %u rounds of STAT to %u motor(s) at %lu baud ==\n",
                mb.name, rounds, n, (unsigned long)busBaud);

  for (uint16_t r = 0; r < rounds; r++) {
    for (uint8_t i = 0; i < n; i++) {
      uint8_t err = 0, det = 0;
      flushInput(mb.port);
      if (bus.stat(mb.motors[i].id, &err, &det)) okCount[i]++;
      delay(2);
    }
  }

  Serial.println("  ID  joint         replies   success");
  for (uint8_t i = 0; i < n; i++) {
    Serial.printf("  %2u  %-12s  %3u/%-3u   %3u %%\n",
                  mb.motors[i].id, mb.motors[i].joint, okCount[i], rounds,
                  (unsigned)(100UL * okCount[i] / rounds));
  }
}

void stress(uint16_t rounds) {
  if (rounds == 0) rounds = 100;
  for (uint8_t i = 0; i < BUS_COUNT; i++) stressBus(BUSES[i], rounds);
  Serial.println();
}

// ---------- led: set one ID's LED (RAM write only: nothing stored, no torque) ----------
void setLedCmd(String args) {
  args.trim();                       // e.g. "3 green"
  int space = args.indexOf(' ');
  if (space < 0) { Serial.println("Usage: led <id> <green|blue|red|off>"); return; }
  int id = args.substring(0, space).toInt();
  String color = args.substring(space + 1);
  color.trim();

  LED_STATE c;
  if (!parseColor(color, c)) { Serial.println("Color must be green, blue, red or off."); return; }

  for (uint8_t i = 0; i < BUS_COUNT; i++) {
    SerialBusManager::getBus(BUSES[i].busId).setLed((uint8_t)id, c);
  }
  Serial.printf("Sent LED %s to ID %d on all %u buses (legs + chest).\n", color.c_str(), id, BUS_COUNT);
}

// ---------- ledrange: set the LED on a range of IDs (finds a motor that hears but can't reply) ----------
// Usage: ledrange <first> <last> <green|blue|red|off>    e.g. "ledrange 0 127 green"
void ledRangeCmd(String args) {
  args.trim();
  int s1 = args.indexOf(' ');
  String rest = (s1 < 0) ? String("") : args.substring(s1 + 1);
  rest.trim();
  int s2 = rest.indexOf(' ');
  if (s1 < 0 || s2 < 0) { Serial.println("Usage: ledrange <first> <last> <green|blue|red|off>"); return; }

  int first = args.substring(0, s1).toInt();
  int last  = rest.substring(0, s2).toInt();
  String color = rest.substring(s2 + 1);
  color.trim();

  LED_STATE c;
  if (!parseColor(color, c)) { Serial.println("Color must be green, blue, red or off."); return; }
  if (first < 0 || last > 253 || first > last) { Serial.println("IDs must be 0-253, first <= last."); return; }

  for (int id = first; id <= last; id++) {
    for (uint8_t i = 0; i < BUS_COUNT; i++) {
      SerialBusManager::getBus(BUSES[i].busId).setLed((uint8_t)id, c);
    }
    delay(2);
  }
  Serial.printf("Sent LED %s to IDs %d-%d on all %u buses (legs + chest).\n",
                color.c_str(), first, last, BUS_COUNT);
}

// ---------- id: change one motor's ID (EEPROM write + reboot) ----------
// Usage: id <bus> <oldID> <newID>    e.g. "id 3 1 3"
// Only run it when exactly ONE motor on that bus has <oldID>.
void changeIdCmd(String args) {
  args.trim();
  int s1 = args.indexOf(' ');
  String rest = (s1 < 0) ? String("") : args.substring(s1 + 1);
  rest.trim();
  int s2 = rest.indexOf(' ');
  if (s1 < 0 || s2 < 0) { Serial.println("Usage: id <bus> <oldID> <newID>   e.g. id 3 1 3"); return; }

  int busId = args.substring(0, s1).toInt();
  int oldId = rest.substring(0, s2).toInt();
  int newId = rest.substring(s2 + 1).toInt();

  MotorBus* mb = findBus(busId);
  if (mb == nullptr) {
    Serial.println("Bus must be 1 (left leg), 2 (right leg) or 3 (chest). Nothing changed.");
    return;
  }
  if (oldId < 0 || oldId > 253 || newId < 0 || newId > 253 || oldId == newId) {
    Serial.println("IDs must be 0-253 and different. Nothing changed.");
    return;
  }

  HerkulexClass& bus = SerialBusManager::getBus(busId);
  uint8_t err = 0, det = 0;

  flushInput(mb->port);
  if (!bus.stat((uint8_t)oldId, &err, &det)) {
    Serial.printf("No motor answers at ID %d on bus %d. Nothing changed.\n", oldId, busId);
    return;
  }
  delay(5);
  flushInput(mb->port);
  if (bus.stat((uint8_t)newId, &err, &det)) {
    Serial.printf("ID %d is already taken on bus %d. Nothing changed.\n", newId, busId);
    return;
  }

  Serial.printf("Changing ID %d -> %d on bus %d (%s) (EEPROM write + reboot, about 2 s)...\n",
                oldId, newId, busId, mb->name);
  bus.setID((uint8_t)oldId, (uint8_t)newId);   // driver: EEP write, 1 s, reboot, 1 s
  delay(200);

  flushInput(mb->port);
  bool newAnswers = bus.stat((uint8_t)newId, &err, &det);
  delay(5);
  flushInput(mb->port);
  bool oldAnswers = bus.stat((uint8_t)oldId, &err, &det);

  Serial.printf("  ID %d answers now:    %s\n", newId, newAnswers ? "yes" : "NO");
  Serial.printf("  ID %d still answers:  %s\n", oldId, oldAnswers ? "YES" : "no");
  Serial.println((newAnswers && !oldAnswers) ? "ID CHANGE: DONE" : "ID CHANGE: CHECK FAILED - run scan");
}

// ---------- baud: Teensy side only ----------
void setBaud(uint32_t rate) {
  bool supported = false;
  for (uint32_t b : SUPPORTED_BAUDS) if (b == rate) supported = true;
  if (!supported) {
    Serial.println("Not a HerkuleX baud rate. Use one of: 57600 115200 200000 250000 400000 500000 666666 1000000");
    return;
  }
  for (uint8_t i = 0; i < BUS_COUNT; i++) {
    SerialBusManager::getBus(BUSES[i].busId).updateSerialBaud(rate);
  }
  busBaud = rate;
  Serial.printf("All %u buses on the Teensy now run at %lu baud (motor settings unchanged).\n",
                BUS_COUNT, (unsigned long)rate);
}

// ---------- Arduino entry points ----------
void setup() {
  Serial.begin(115200);
  while (!Serial) {}  // wait here until the serial monitor is open

  for (uint8_t i = 0; i < BUS_COUNT; i++) SerialBusManager::createBus(BUSES[i].busId);
  SerialBusManager::startAllBuses(BAUD_RATE::SPEED_115K);

  Serial.println("Ava motor benchmark - Step 5: read-only ping of legs + chest");
  Serial.println("Nothing in this program moves a motor or switches torque on.");
  printHelp();
}

void loop() {
  if (Serial.available() == 0) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();

  if      (cmd == "ping")              ping();
  else if (cmd == "scan")              scan();
  else if (cmd.startsWith("stress"))   stress((uint16_t)cmd.substring(6).toInt());
  else if (cmd.startsWith("ledrange")) ledRangeCmd(cmd.substring(8));
  else if (cmd.startsWith("led"))      setLedCmd(cmd.substring(3));
  else if (cmd.startsWith("id "))      changeIdCmd(cmd.substring(3));
  else if (cmd == "init") {
    SerialBusManager::initAllMotors();   // RAM writes to all IDs: reply policy = 1, clear errors
    Serial.println("Sent to every motor on legs + chest: reply policy = 1, errors cleared (RAM only, nothing stored).");
  }
  else if (cmd.startsWith("baud"))     setBaud((uint32_t)cmd.substring(4).toInt());
  else if (cmd == "help")              printHelp();
  else if (cmd.length() > 0)           Serial.println("Unknown command. Type help.");
}
