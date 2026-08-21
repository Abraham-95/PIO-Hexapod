#pragma once

#include <Bluepad32.h>
#include <HardwareSerial.h>

#include <Wire.h>
 
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_I2CDevice.h>

// Bluepad Config
#define HEADER1 0xAA
#define HEADER2 0xBB
#define GYRO_HEADER 0xAB
#define TYPE_CONTROL          0xCC
#define TYPE_CONTROLLER_EVENT 0xCD
#define TYPE_ROBOT_STATUS     0xCE
#define TYPE_GYRO 0xCF
#define DEBUG_CONTROLLER 0 //1->ON 0->OFF 

ControllerPtr myControllers[BP32_MAX_GAMEPADS];

enum ControllerEvent {
    EVENT_CONNECTED = 1,
    EVENT_DISCONNECTED = 2
};

uint32_t greenLED = 32, blueLED = 2;
uint32_t ledPulseTime = 0;
bool ledPulseActive = false;

static uint8_t lastButtons = 0;
static int8_t lastLX = 0, lastLY = 0;
static int8_t lastRX = 0, lastRY = 0;

// OLED Config
#define SDA_PIN 21
#define SCL_PIN 22

#define OLED_ADDR 0x3C
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Robot Communication
HardwareSerial mySerial(2); // Use Serial2
#define TRIGGER_PIN 4

struct RobotPacket {
  uint8_t header;
  uint8_t state;
  uint8_t gait;
};

RobotPacket packet;
uint32_t lastPacketTime = 0;

const char* robotState = "---";
const char* robotGait  = "---";


