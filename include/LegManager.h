#pragma once

#include <Dynamixel2Arduino.h>
#include "Utils.h"
#include "Gait.h"
#include "Com.h"
#include <vector>

#define NUM_LEGS 6
#define GOAL_POSITION_ADDR 30
#define GOAL_POSITION_LEN 2
#define TOTAL_SERVOS (NUM_LEGS * 3)
#define DEBUG_LOG_LATENCY 0
#define DEBUG_ANGLE 0

extern DYNAMIXEL::InfoSyncWriteInst_t syncWriteInfo;
extern DYNAMIXEL::XELInfoSyncWrite_t xels[TOTAL_SERVOS];

extern uint8_t goalPositionData[TOTAL_SERVOS][2];
extern uint8_t syncWritePacketBuf[256];
extern int16_t goalRaw[TOTAL_SERVOS];

#define DXL_SERIAL Serial1
#define DEBUG_SERIAL Serial
const int DXL_DIR_PIN = -1;

extern Dynamixel2Arduino dxl; extern int8_t calibrationOffsets[18];
extern Vector2 joyLTargetVector, joyLCurrentVector;
extern float joyLTargetMagnitude, joyLCurrentMagnitude;
extern Vector2 joyRTargetVector, joyRCurrentVector;
extern float joyRTargetMagnitude, joyRCurrentMagnitude;

extern uint32_t ikAccumUs, motionLatency;
extern float points;
extern Vector3 bodyVelEstimate;

extern Vector3 saved_offsets[NUM_LEGS];

const uint8_t DXL_ID_COXA[NUM_LEGS] = {1, 4, 7, 10, 13, 16};
const uint8_t DXL_ID_FEMUR[NUM_LEGS] = {2, 5, 8, 11, 14, 17};
const uint8_t DXL_ID_TIBIA[NUM_LEGS] = {3, 6, 9, 12, 15, 18};

struct FootState {
  bool contact; float correction;
  Vector3 desiredPos; Vector3 currentPos;
};

extern FootState feet[NUM_LEGS];
const int footPin[NUM_LEGS] = {0,1,2,3,4,5};

const float coxa = 52;      // coxa length
const float femur = 83;     // femur length
const float tibia = 153;    // tibia length
const float totalLegLength = coxa + femur + tibia;

const float COXA_BASE_OFFSET = 0;
const float FEMUR_BASE_OFFSET = 0;
const float TIBIA_BASE_OFFSET = 0;

const float strideMultiplier[6] = {-1, -1, -1, 1, 1, 1};
const float rotationMultiplier[6] = {1, 0, -1, 1, 0, -1};
const float globalLegPlacementRadians[6] = {
  120.0 * DEG_TO_RAD, // Leg 0: Front Left
  180.0 * DEG_TO_RAD, // Leg 1: Middle Left
  240.0 * DEG_TO_RAD, // Leg 2: Back Left
  300.0 * DEG_TO_RAD, // Leg 3: Back Right
  0.0   * DEG_TO_RAD, // Leg 4: Middle Right
  60.0  * DEG_TO_RAD  // Leg 5: Front Right
};

const unsigned long loopFrequency = 125; // Hz (adjust as needed)
const unsigned long loopPeriod = 1000000 / loopFrequency; // microseconds

const float distanceFromCenter = 68, distanceFromGround = -100;
const float legLandHeight = 45, legPlacementAngle = 60;

const float globalSpeedMult = 0.6;
const float globalRotationStrideLengthMult = 0.3;
const float globalStrafeStrideLengthMult = 0.3;
const float globalLiftHeightMult = 0.5;

const Vector3 baseLegCalibrationPosition = Vector3(0, coxa, femur + tibia);

const int TIME_TO_STAND = 1000;
const int TIME_TO_SLEEP = 500000;

Vector3 posToAngle(Vector3 pos);
void setLegAngles(int leg, Vector3 angles);
void moveToPos(int leg, Vector3 pos);
void attachServos();
void saveCalibrationOffsets();
void loadCalibrationOffsets();
void updateServos();
void updateFootContact();
void updateFootCorrection();
void updateKinematicVelocity();
Vector3 convertLocalLegPointToGlobal(Vector3 localLegPoint, int legIndex);
Vector3 convertGlobalLegPointToLocal(Vector3 globalLegPoint, int legIndex);

