#include "Config.h"
 
void setupOLED() {
  Serial.begin(115200);
  delay(50);
 
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
 
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED not found at 0x3C");
    while (1) delay(10);
  }
  display.clearDisplay(); display.setTextColor(SSD1306_WHITE);
 
  display.setTextSize(1); display.setCursor(0, 0);
  display.println("Display Booting Up"); drawStaticUI(); display.display();
}

void displayUpdate() {
  display.setTextSize(1);
  display.fillRect(40, 31, 80, 32, SSD1306_BLACK); 

  display.setCursor(41, 13); display.print(robotState);
  display.setCursor(41, 21); display.print(robotGait);
  //display.setCursor(41, 33); display.print(pitch, 1);
  //display.setCursor(41, 43); display.print(roll, 1);
  //display.setCursor(41, 53); display.print(yaw, 1);

  if(millis() - lastPacketTime > 1000) {
      robotState = "OFFLINE";
      robotGait  = "---";
  }
  display.display();
}

void drawStaticUI() {
  display.clearDisplay();
  display.drawRect(0,0,128,64,SSD1306_WHITE);
  display.drawLine(0,10,127,10,SSD1306_WHITE);
  display.drawLine(0,30,127,30,SSD1306_WHITE);

  display.setCursor(44,2);  display.print("HEXAPOD");
  display.setCursor(3,13);  display.print("STATE");
  display.setCursor(3,21);  display.print("GAIT");
  display.setCursor(3,33);  display.print("ROLL");
  display.setCursor(3,43);  display.print("PITCH");
  display.setCursor(3,53);  display.print("YAW");
}




