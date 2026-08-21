#include "Config.h"

void setup() {
  Serial.begin(115200);
  pinMode(greenLED, OUTPUT); pinMode(blueLED, OUTPUT); pinMode(TRIGGER_PIN, OUTPUT);
  digitalWrite(greenLED, HIGH); digitalWrite(blueLED, HIGH); digitalWrite(TRIGGER_PIN, LOW);
  mySerial.begin(115200, SERIAL_8N1, 16, 17);
  Serial.printf("Firmware: %s\n", BP32.firmwareVersion());
  const uint8_t* addr = BP32.localBdAddress();
  Serial.printf("BD Addr: %2X:%2X:%2X:%2X:%2X:%2X\n", addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);

  BP32.setup(&onConnectedController, &onDisconnectedController);
  setupOLED();
}

void loop() {
  //readRobotData();
  static uint32_t lastDisplay = 0;
  if (millis() - lastDisplay >= 100) {lastDisplay = millis(); displayUpdate();}

  BP32.update();
  static uint32_t lastSendUs = 0; uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastSendUs) >= 8000) {
    lastSendUs += 8000;
    digitalWrite(TRIGGER_PIN, HIGH); delayMicroseconds(2); digitalWrite(TRIGGER_PIN, LOW);
    processControllers(); 
  }

  updateLED();
  delay(8);
}


