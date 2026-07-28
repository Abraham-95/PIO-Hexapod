#pragma once

#include <Wire.h>
#include "SparkFun_BNO08x_Arduino_Library.h"
#include <Adafruit_I2CDevice.h>
#include "LegManager.h"

//#define SDA_PIN 11
//#define SCL_PIN 12
#define INT A6
#define RST A5
#define BNO_ADDR  0x4B
#define DEBUG_IMU 1
#define DEBUG_STAND 0

extern BNO08x myIMU;
extern bool enableStabilization;

struct Quaternion {
  float x; float y; float z; float w;
};
struct BodyTarget {
  float x; float y; float z; Quaternion rot;
};
enum BalanceMode {
  STANDING_MODE, WALKING_MODE
};

extern Quaternion quat, quatBase, quatRelative;
extern BodyTarget bodyTarget, bodyTargetFilt;
extern BalanceMode balanceMode;

void setupIMU();
void imuUpdate();
void setReports();
void stabilization(BalanceMode mode);
Quaternion slerp(Quaternion q1, Quaternion q2, float t);
Quaternion quatMultiply(Quaternion a, Quaternion b);
Quaternion quatConjugate(Quaternion q);
Vector3 rotateBodyPoint(Vector3 point, BodyTarget& body);
Vector3 translateBodyPoint(Vector3 point, BodyTarget& body);
Vector3 applyBodyControl(Vector3 point);
Vector3 rotateVectorByQuat(Vector3 v, Quaternion q);


