#include "Config.h"

void sendControllerEvent(uint8_t event) {
  uint8_t checksum = TYPE_CONTROLLER_EVENT ^ 1 ^ event;

  mySerial.write(HEADER1);
  mySerial.write(HEADER2);
  mySerial.write(TYPE_CONTROLLER_EVENT);
  mySerial.write(1);

  mySerial.write(event);
  mySerial.write(checksum);
}

const char* decodeState(uint8_t code) {
  switch(code) {
    case 0: return "INIT";
    case 1: return "STAND";
    case 2: return "WALK";
    case 3: return "GYRO";
    case 4: return "JUMP";
    case 5: return "SLEEP";
    default:return "UNKNOWN";
  }
}

const char* decodeGait(uint8_t code) {
  switch(code) {
    case 0: return "TRIPOD";
    case 1: return "RIPPLE";
    case 2: return "WAVE";
    case 3: return "QUAD";
    case 4: return "BI";
    case 5: return "HOP";
    default:return "UNKNOWN";
  }
}

void readRobotData() {
  while(mySerial.available() >= sizeof(RobotPacket)) {
    uint8_t b = mySerial.peek();
    
    if(b != 0xAA) {mySerial.read(); continue;}

    mySerial.readBytes((char*)&packet,sizeof(RobotPacket));
    
    Serial.print("State Code: "); Serial.print(packet.state);
    Serial.print(" Gait Code: "); Serial.println(packet.gait);

    lastPacketTime = millis();

    robotState = decodeState(packet.state);
    robotGait  = decodeGait(packet.gait);
  }
}



