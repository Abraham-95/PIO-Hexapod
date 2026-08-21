#include <Dynamixel2Arduino.h>

#if defined(ARDUINO_OpenRB)
  #define DXL_SERIAL Serial1
  #define DEBUG_SERIAL Serial
  const int DXL_DIR_PIN = -1;
#endif

const uint8_t DXL_ID[] = {9, 16};
int realPos[] = {512, 512};
const float DXL_PROTOCOL_VERSION = 1.0;
const int NUM_SERVOS = sizeof(DXL_ID) / sizeof(DXL_ID[0]);

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200);

  dxl.begin(1000000);
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);

  for (int i = 0; i < NUM_SERVOS; i++) {
    dxl.ping(DXL_ID[i]);
    dxl.torqueOff(DXL_ID[i]);
    dxl.setOperatingMode(DXL_ID[i], OP_POSITION);
    dxl.torqueOn(DXL_ID[i]);
  }
  midPos();
}

void loop() {
  if (Serial2.available()) {
    String command = Serial2.readStringUntil('\n');
    command.trim();
    Serial.print("Command : ");
    Serial.println(command);
    processCommand(command);
  }
}

void processCommand(String command) {
  if (command == "11") {
    for (int i = 0; i < NUM_SERVOS; i++) {
      dxl.setGoalPosition(DXL_ID[i], 1023);
    }
  } else if (command == "12") {
    for (int i = 0; i < NUM_SERVOS; i++) {
      dxl.setGoalPosition(DXL_ID[i], 0);
    }
  }
}

void midPos() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    dxl.setGoalPosition(DXL_ID[i], 512);
    int pos = 0;
    while (abs(512 - pos) > 10) {
      pos = dxl.getPresentPosition(DXL_ID[i]);
      delay(10);
    }
  }
}