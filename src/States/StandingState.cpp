#include <Dynamixel2Arduino.h>
#include <vector>
#include <algorithm>
#include "State.h"
#include "LegManager.h"

// Standing Control Points Array - Changed to a vector of vectors
Vector3 SCPA[6][3];

Vector3 standingStartPoints[6];      //the points the legs are at in the beginning of the standing state
Vector3 standingInBetweenPoints[6];  //the middle points of the bezier curves that the legs will follow to smoothly transition to the end points
Vector3 standingEndPoint = Vector3(0, distanceFromCenter, distanceFromGround);
Vector3 globalDebug[NUM_LEGS], localDebug[NUM_LEGS];

enum StandPhase {STAND_ADJUSTING, STAND_HOLD};
StandPhase StandingPhase;
unsigned long startTime;

int legAdjustOrder[6] = {1, 2, 3, 4, 5, 6}; // the order in which the legs will be adjusted to stand
int standProgress[6] = {0, 0, 0, 0, 0, 0};
unsigned int legAdjustTimeOffset = 100;

bool moveAllAtOnce = false;

void StandingState::init() {
  Serial.println("Standing State."); blinkLED();
  cGait = getGait(currentGait);
  moveAllAtOnce = (previousState == sleepState);
  calculateLegAdjustOrder();
  for (int i = 0; i < NUM_LEGS; i++) {
    standingStartPoints[i] = feet[i].currentPos;
  }
  // Calculate the inbetween and ending points
  for (int i = 0; i < 6; i++) {
    Vector3 mid = standingStartPoints[i];
    mid.x = (mid.x + standingEndPoint.x) * 0.5;
    mid.y = (mid.y + standingEndPoint.y) * 0.5;
    mid.z = max(mid.z, standingEndPoint.z) + 60.0;

    standingInBetweenPoints[i] = mid;
    SCPA[i][0] = standingStartPoints[i];
    SCPA[i][1] = standingInBetweenPoints[i];
    SCPA[i][2] = standingEndPoint;
    standProgress[i] = 0;
  }
  startTime = millis(); StandingPhase = STAND_ADJUSTING;
}

void StandingState::exit() {
}

void StandingState::loop() {
  motionStartTime = micros();
  if (StandingPhase == STAND_ADJUSTING) {bool allDone = true;
    for (int i = 0; i < 6; i++) {int leg = legAdjustOrder[i];
      if (standProgress[leg] < points) {allDone = false;
        if (moveAllAtOnce || millis() - startTime >= i * legAdjustTimeOffset) {
          standProgress[leg] = min(standProgress[leg] + 40, (int)points);
        }
        float t = standProgress[leg] / points;
        moveToPos(leg, GetPointOnBezierCurve(SCPA[leg], 3, t));
      }
    }
    if (allDone) {StandingPhase = STAND_HOLD;}
  }
  else if (StandingPhase == STAND_HOLD) {
    updateFootContact(); updateFootCorrection();
    if(enableStabilization) stabilization(STANDING_MODE);
    else bodyTargetFilt = {0,0,0,{0,0,0,1}};

    for (int i = 0; i < NUM_LEGS; i++) {
      Vector3 targetPoint = standingEndPoint;
      if (enableStabilization) targetPoint.z += feet[i].correction;
      Vector3 globalPoint = convertLocalLegPointToGlobal(targetPoint, i);
      if (enableStabilization) globalPoint = applyBodyControl(globalPoint);
      Vector3 localPoint = convertGlobalLegPointToLocal(globalPoint, i);
      globalDebug[i] = globalPoint; localDebug[i] = localPoint;
      moveToPos(i, localPoint);

      #if DEBUG_STAND
      static uint32_t lastLegPrint = 0;
      if (millis() - lastLegPrint >= 100) {
        lastLegPrint = millis();
        Serial.println("\n================ STAND ================");
        for(int i=0;i<NUM_LEGS;i++) {
          Serial.print("Leg "); Serial.print(i);
          Serial.print(" | Global "); Serial.print(globalDebug[i].x,1);
          Serial.print("  "); Serial.print(globalDebug[i].y,1);
          Serial.print("  "); Serial.print(globalDebug[i].z,1);
          Serial.print(" | Lokal "); Serial.print(localDebug[i].x,1);
          Serial.print("  "); Serial.print(localDebug[i].y,1);
          Serial.print("  "); Serial.print(localDebug[i].z,1);
          Serial.print(" | Corr "); Serial.print(feet[i].correction,2);
          Serial.print(" | Contact ");Serial.println(feet[i].contact);
        }
        Serial.println("======================================");
      }
      #endif

      //SCPA[i][2] = standingEndPoint;
      //moveToPos(i, standingEndPoint);
    }
  }
  motionEndTime = micros(); motionLatency = motionEndTime - motionStartTime;
}

void StandingState::calculateLegAdjustOrder() {
  // Fill with indices 0..5
  for (int i = 0; i < NUM_LEGS; i++) legAdjustOrder[i] = i;
  // Sort indices by z value, highest first
  std::sort(legAdjustOrder, legAdjustOrder + 6, [](int a, int b) {
    return feet[a].currentPos.z > feet[b].currentPos.z; });
}
