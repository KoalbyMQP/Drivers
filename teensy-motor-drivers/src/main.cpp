#include <Arduino.h>
#include <HerkulexMotor.h>
#include <SerialBusManager.h>

/*
  Herkulex bus scanner for Teensy 4.1

  Scans every selected bus for Herkulex servos and prints bus, ID and model.
  Type "scan" in the serial monitor to run the scan again (no re-upload needed).

  Tips:
   - Power the motors BEFORE the Teensy boots / before you press "scan".
   - Motors and Teensy must share ground.
   - Baud must match the motors (your working firmware uses 115200).
*/

// ---------------- USER SETTINGS ----------------
// Buses to scan. Default is every bus; narrow it (e.g. {3, 4, 5}) for a faster scan.
const uint8_t BUSES_TO_SCAN[] = {1, 2, 3, 4, 5, 6, 7, 8};

const BAUD_RATE BUS_BAUD       = BAUD_RATE::SPEED_115K;  // 115200 baud
const uint8_t  FIRST_ID        = 0;
const uint8_t  LAST_ID         = 253;                    // 254/0xFE is the broadcast ID, so stop at 253
const uint8_t  ATTEMPTS_PER_ID = 3;                      // retries per ID so one dropped reply doesn't hide a motor
const uint16_t RETRY_GAP_MS    = 5;                      // pause between retries
const uint16_t ID_GAP_MS       = 3;                      // pause between IDs so the bus can settle
// -----------------------------------------------

struct FoundMotor {
  uint8_t  bus;
  uint8_t  id;
  uint16_t model;
  bool     modelOk;
};

constexpr uint16_t MAX_FOUND = 256;
FoundMotor found[MAX_FOUND];
uint16_t foundCount = 0;

bool busesStarted = false;

const char* modelName(uint16_t raw) {
  switch (raw) {
    case 0x0201: return "DRS_0201";
    case 0x0601: return "DRS_0601";
    case 0x0602: return "DRS_0602";
    default:     return "UNKNOWN_MODEL";
  }
}

// Try to get a status reply from this ID, retrying a few times.
bool pingId(uint8_t busId, uint8_t id) {
  for (uint8_t attempt = 0; attempt < ATTEMPTS_PER_ID; attempt++) {
    uint8_t error = 0, detail = 0;
    if (SerialBusManager::getBus(busId).stat(id, &error, &detail)) {
      return true;
    }
    delay(RETRY_GAP_MS);
  }
  return false;
}

// Try to read the model number, retrying a few times.
bool readModel(uint8_t busId, uint8_t id, uint16_t* model) {
  for (uint8_t attempt = 0; attempt < ATTEMPTS_PER_ID; attempt++) {
    uint16_t m = 0;
    if (SerialBusManager::getBus(busId).getModel(id, &m)) {
      *model = m;
      return true;
    }
    delay(RETRY_GAP_MS);
  }
  return false;
}

void scanBus(uint8_t busId) {
  Serial.print("Scanning bus ");
  Serial.print(busId);
  Serial.println("...");

  uint16_t busCount = 0;
  for (uint16_t id = FIRST_ID; id <= LAST_ID; id++) {
    if (!pingId(busId, (uint8_t)id)) {
      delay(ID_GAP_MS);
      continue;
    }

    uint16_t model = 0;
    bool modelOk = readModel(busId, (uint8_t)id, &model);

    if (foundCount < MAX_FOUND) {
      found[foundCount++] = {busId, (uint8_t)id, model, modelOk};
    }
    busCount++;

    Serial.print("  Found motor on bus ");
    Serial.print(busId);
    Serial.print(", ID ");
    Serial.print(id);
    if (modelOk) {
      Serial.print(", model 0x");
      Serial.print(model, HEX);
      Serial.print(" (");
      Serial.print(modelName(model));
      Serial.println(")");
    } else {
      Serial.println(", responded to status but model read FAILED");
    }
    delay(ID_GAP_MS);
  }

  Serial.print("  Bus ");
  Serial.print(busId);
  Serial.print(": ");
  Serial.print(busCount);
  Serial.println(" motor(s)");
}

void printSummary() {
  Serial.println();
  Serial.println("================ SCAN SUMMARY ================");
  Serial.println("Bus | ID  | Model");
  Serial.println("----+-----+----------------");
  for (uint16_t i = 0; i < foundCount; i++) {
    Serial.print(found[i].bus);
    Serial.print("   | ");
    Serial.print(found[i].id);
    Serial.print(found[i].id < 10 ? "   | " : (found[i].id < 100 ? "  | " : " | "));
    Serial.println(found[i].modelOk ? modelName(found[i].model) : "READ FAILED");
  }
  Serial.println("----+-----+----------------");
  Serial.print("Total motors found: ");
  Serial.println(foundCount);

  // Copy/paste-ready lines for your main firmware's motors[] array
  if (foundCount > 0) {
    Serial.println();
    Serial.println("Paste-ready motor declarations (bus numbers shown as ints):");
    for (uint16_t i = 0; i < foundCount; i++) {
      Serial.print("  HerkulexMotor(");
      Serial.print(found[i].id);
      Serial.print(", MotorModel::");
      Serial.print(found[i].modelOk ? modelName(found[i].model) : "UNKNOWN_MODEL");
      Serial.print(", ");
      Serial.print(found[i].bus);
      Serial.println("),");
    }
  } else {
    Serial.println("No motors found. Check motor power, shared GND, TX/RX wiring and baud rate.");
  }
  Serial.println("==============================================");
  Serial.println("SCAN COMPLETE. Type 'scan' to run again.");
}

void runScan() {
  foundCount = 0;
  for (uint8_t i = 0; i < sizeof(BUSES_TO_SCAN); i++) {
    scanBus(BUSES_TO_SCAN[i]);
  }
  printSummary();
}

void setup() {
  Serial.begin(115200);  // USB serial on Teensy ignores this rate

  // Wait (up to 5 s) for the serial monitor so you don't miss the output
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 5000) {}
  delay(500);

  Serial.println("BOOT OK");

  Serial.println("Creating buses...");
  for (uint8_t i = 0; i < sizeof(BUSES_TO_SCAN); i++) {
    SerialBusManager::createBus(BUSES_TO_SCAN[i]);
  }

  Serial.println("Starting buses...");
  SerialBusManager::startAllBuses(BUS_BAUD);
  busesStarted = true;

  delay(1000);  // let the motors settle
  runScan();
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.equalsIgnoreCase("scan") && busesStarted) {
      runScan();
    }
  }
}