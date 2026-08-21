#include <HardwareSerial.h>

void setup() {
  Serial.begin(115200);        
  Serial2.begin(9600);         
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  if (Serial2.available()) {
    String cmd = Serial2.readStringUntil('\n');
    cmd.trim();

    if (cmd == "ON") {
      Serial.println("Received: ON");

      // LED berkedip
      digitalWrite(LED_BUILTIN, HIGH);
      delay(500);
      digitalWrite(LED_BUILTIN, LOW);
      delay(500);

      // Kirim DONE ke ESP32
      Serial2.println("DONE");
      Serial.println("Sent: DONE");
    }
  }
}
