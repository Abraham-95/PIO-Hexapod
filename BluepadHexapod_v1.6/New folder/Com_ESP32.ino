bool waitingForDone = false;

void setup() {
  Serial.begin(115200);                        // Serial Monitor
  Serial2.begin(9600, SERIAL_8N1, 16, 17);     // UART ke OpenRB
}

void loop() {
  // Jika belum menunggu DONE dan user kirim "ON"
  if (!waitingForDone && Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input == "ON") {
      Serial2.println("ON");          // Kirim ke OpenRB
      Serial.println("Sent: ON");
      waitingForDone = true;
    }
  }

  // Tunggu balasan dari OpenRB
  if (waitingForDone && Serial2.available()) {
    String response = Serial2.readStringUntil('\n');
    response.trim();

    if (response == "DONE") {
      Serial.println("Received: DONE");
      waitingForDone = false;
      Serial.println("Ketik 'ON' lagi untuk mengirim ulang...");
    }
  }
}
