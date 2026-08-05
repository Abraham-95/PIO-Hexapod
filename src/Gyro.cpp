#include "Gyro.h"

BNO08x myIMU;
bool enableStabilization = false;

Quaternion quat = {0,0,0,1}, quatRel = {0,0,0,1}; float trimIntegralX = 0, trimIntegralY = 0;
Vector3 gyro = {0,0,0}, linAccel = {0,0,0}, bodyVel = {0,0,0};
BodyTarget bodyTarget = {0,0,0,{0,0,0,1}};
BodyTarget bodyTargetFilt = {0,0,0,{0,0,0,1}};

void setReports() {
  myIMU.enableGyroIntegratedRotationVector();
  myIMU.enableLinearAccelerometer();
}

void setupIMU() {
  Wire.begin();
  if (!myIMU.begin(BNO_ADDR, Wire, INT, RST)) {Serial.println("BNO08x not found!"); while (1);}
  setReports(); delay(100);
}

void imuUpdate() {
  if (myIMU.wasReset()) {Serial.println("Sensor was reset "); setReports();}
  if (myIMU.getSensorEvent()) {
    switch (myIMU.getSensorEventID()) {
      case SENSOR_REPORTID_GYRO_INTEGRATED_ROTATION_VECTOR: {
        // Value set to match robot orientation ( x -> y)
        quat.x = -myIMU.getGyroIntegratedRVI();
        quat.y = myIMU.getGyroIntegratedRVJ();
        quat.z = -myIMU.getGyroIntegratedRVK();                 // CW+
        quat.w = myIMU.getGyroIntegratedRVReal();

        quatRel = quat; quatRel.z = 0;
        float normSq = sq(quatRel.x) + sq(quatRel.y);
        quatRel.w = sqrt(max(0.0f, 1.0f - normSq));

        float rawGyroX = -myIMU.getGyroIntegratedRVangVelX();
        float rawGyroY = myIMU.getGyroIntegratedRVangVelY();
        float rawGyroZ = -myIMU.getGyroIntegratedRVangVelZ();   // CW+
        gyro.x += 0.40*(rawGyroX - gyro.x);
        gyro.y += 0.40*(rawGyroY - gyro.y);
        gyro.z += 0.40*(rawGyroZ - gyro.z);
        break;}
      case SENSOR_REPORTID_LINEAR_ACCELERATION: {
        // Value set to match robot orientation
        float rawAccelX = myIMU.getLinAccelX();
        float rawAccelY = myIMU.getLinAccelY();
        linAccel.x += 0.02*(rawAccelX - linAccel.x);
        linAccel.y += 0.02*(rawAccelY - linAccel.y);
      break;}
    }
  }
}

void stabilization(BalanceMode mode) {
  static Quaternion quatRelSlow = {0,0,0,1};
  float slowAlpha = (mode == WALKING_MODE) ? 0.01 : 1.0;

  quatRelSlow = slerp(quatRelSlow, quatRel, slowAlpha);
  Quaternion quatRelForCorr = (mode == WALKING_MODE) ? quatRelSlow : quatRel;
  // Trim Integral
  float kiTrim = 0.05, maxTrim = radians(10.0);
  float trimGy = 0.02, dt = 1.0/125.0;
  if (quatRel.x != 0 || quatRel.y != 0) {
    trimIntegralX += quatRel.x * kiTrim; trimIntegralY += quatRel.y * kiTrim;
  } else {trimIntegralX *= 0.98; trimIntegralY *= 0.98;}
  trimIntegralX = constrain(trimIntegralX, -maxTrim, maxTrim);
  trimIntegralY = constrain(trimIntegralY, -maxTrim, maxTrim);

  Quaternion intCorr;
  intCorr.x = trimIntegralX*0.5; intCorr.y = trimIntegralY*0.5; intCorr.z = 0;
  float n2 = sq(intCorr.x)+sq(intCorr.y); intCorr.w = sqrt(max(0.0, 1.0 - n2));

  Quaternion feedforwardCorr = quatMultiply(quatRelForCorr, intCorr);;
  // Trim Gyro
  Quaternion trim = {gyro.x*trimGy, gyro.y*trimGy, 0, 1};
  float n = sqrt(sq(trim.w) + sq(trim.x) + sq(trim.y));
  trim.w /= n; trim.x /= n; trim.y /= n;

  bodyTarget.rot = slerp(feedforwardCorr, quatMultiply(feedforwardCorr, trim), 0.2);
  // Support Polygon
  Vector2 spCenter = {0,0}; int count = 0;
  float countFilt = 0; bool comEngaged = false;
  for (int i = 0; i < NUM_LEGS; i++) {
    if (feet[i].contact) {
      Vector3 g = convertLocalLegPointToGlobal(feet[i].currentPos, i);
      spCenter.x += g.x; spCenter.y += g.y; count++;
    }
  }
  if (count > 0) {spCenter.x /= count; spCenter.y /= count;}
  countFilt += 0.05*((float)count - countFilt);
  float engageThreshold = (mode == WALKING_MODE) ? 2.5 : 4.5;
  float disengageThreshold = (mode == WALKING_MODE) ? 1.5 : 3.0;
  if (!comEngaged && countFilt >= engageThreshold) comEngaged = true;
  if (comEngaged && countFilt < disengageThreshold) comEngaged = false;
  float comErrorX = comEngaged ? -spCenter.x : 0;
  float comErrorY = comEngaged ? -spCenter.y : 0;
  // COM Shift
  float pivotHeight = abs(distanceFromGround);
  float shiftX = pivotHeight * tan(quatRelForCorr.y);
  float shiftY = pivotHeight * tan(quatRelForCorr.x);
  bodyVel.x = 0.95*bodyVel.x + linAccel.x*dt;
  bodyVel.y = 0.95*bodyVel.y + linAccel.y*dt;
  float shiftVelX = -bodyVel.x, shiftVelY = -bodyVel.y;
  float tilt = sqrt(sq(quatRelForCorr.x) + sq(quatRelForCorr.y));
  float kVel = constrain(tilt/0.25, 0.0, 1.0);
  float kCom  = constrain(tilt/0.15, 0.0, 1.0);

  bodyTarget.x = constrain(shiftX + kVel*shiftVelX + kCom*comErrorX, -25, 25);
  bodyTarget.y = constrain(shiftY + kVel*shiftVelY + kCom*comErrorY, -25, 25);
  bodyTarget.z = -constrain(tilt*30, 0, 20);

  bodyTargetFilt.rot = slerp(bodyTargetFilt.rot, bodyTarget.rot, 0.20);
  bodyTargetFilt.x += 0.30*(bodyTarget.x - bodyTargetFilt.x);
  bodyTargetFilt.y += 0.20*(bodyTarget.y - bodyTargetFilt.y);
  bodyTargetFilt.z += 0.20*(bodyTarget.z - bodyTargetFilt.z);

  #if DEBUG_IMU
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    Serial.println("\n================ IMU ================");
    Serial.print("Quat : "); Serial.print(quat.w,3);
    Serial.print("  "); Serial.print(quat.x,3);
    Serial.print("  "); Serial.print(quat.y,3);
    Serial.print("  "); Serial.println(quat.z,3);
    Serial.print("Gyro : "); Serial.print(gyro.x,2);
    Serial.print("  "); Serial.print(gyro.y,2);
    Serial.print("  "); Serial.println(gyro.z,2);
    Serial.print("LinAccel : "); Serial.print(linAccel.x,2);
    Serial.print("  "); Serial.println(linAccel.y,2);
    Serial.println("----------- ERROR -----------");
    Serial.print("Err : "); Serial.print(quatRel.x,3);
    Serial.print("  "); Serial.print(quatRel.y,3);
    Serial.print("  "); Serial.println(quatRel.z,3);
    Serial.println("----------- SUPPORT POLYGON -----------");
    Serial.print("SC : "); Serial.print(spCenter.x,2);
    Serial.print("  "); Serial.println(spCenter.y,2);
    Serial.print("COM Error : "); Serial.print(comErrorX,2);
    Serial.print("  "); Serial.println(comErrorY,2);
    Serial.print("Tilt : "); Serial.println(tilt,2);
    Serial.println("----------- COM -----------");
    Serial.print("BodyVel : "); Serial.print(bodyVel.x,2);
    Serial.print("  "); Serial.println(bodyVel.y,2);
    Serial.print("Shift : "); Serial.print(bodyTarget.x,2);
    Serial.print("  "); Serial.print(bodyTarget.y,2);
    Serial.print("  "); Serial.println(bodyTarget.z,2);
    Serial.println("----------- TARGET -----------");
    Serial.print("Target Rot : "); Serial.print(bodyTarget.rot.w,2);
    Serial.print("  "); Serial.print(bodyTarget.rot.x,2);
    Serial.print("  "); Serial.print(bodyTarget.rot.y,2);
    Serial.print("  "); Serial.println(bodyTarget.rot.z,2);
    Serial.print("Filt Rot : "); Serial.print(bodyTargetFilt.rot.w,2);
    Serial.print("  "); Serial.print(bodyTargetFilt.rot.x,2);
    Serial.print("  "); Serial.print(bodyTargetFilt.rot.y,2);
    Serial.print("  "); Serial.println(bodyTargetFilt.rot.z,2);
    Serial.println("=====================================");
  }
  #endif
}

void logIMUCSV() {
    #if DEBUG_LOG_CSV
  static bool headerPrinted = false;
  static uint32_t lastLogTime = 0;
  if (millis() - lastLogTime >= 20) {  // 50Hz logging rate
    lastLogTime = millis();
    if (!headerPrinted) {
      Serial.println("time_ms,quat_x,quat_y,tilt_deg,quat_z,contact_count,odo_vx_mms,odo_vy_mms");
      headerPrinted = true;
    }
    int contactCount = 0;
    for (int i = 0; i < NUM_LEGS; i++) if (feet[i].contact) contactCount++;
    float tilt = degrees(2*asin(constrain(sqrt(sq(quatRel.x) + sq(quatRel.y)), -1.0, 1.0 )));

    Serial.print(millis()); Serial.print(",");
    Serial.print(quatRel.x, 5); Serial.print(",");
    Serial.print(quatRel.y, 5); Serial.print(",");
    Serial.print(tilt, 3); Serial.print(",");
    Serial.print(quat.z, 5); Serial.print(",");
    Serial.print(contactCount); Serial.print(",");
    Serial.print(bodyVelEstimate.x, 2); Serial.print(",");
    Serial.println(bodyVelEstimate.y, 2);
  }
  #endif
}

Quaternion slerp(Quaternion q1, Quaternion q2, float t) {
  float dot = q1.w*q2.w + q1.x*q2.x + q1.y*q2.y + q1.z*q2.z;
  if (dot < 0.0) {dot = -dot; q2.x = -q2.x; q2.y = -q2.y; q2.z = -q2.z; q2.w = -q2.w;}
  if (dot > 0.9995) {
    Quaternion r;
    r.x = q1.x + t*(q2.x - q1.x); r.y = q1.y + t*(q2.y - q1.y);
    r.z = q1.z + t*(q2.z - q1.z); r.w = q1.w + t*(q2.w - q1.w);

    float n = sqrt(r.x*r.x + r.y*r.y + r.z*r.z + r.w*r.w);
    r.x /= n; r.y /= n; r.z /= n; r.w /= n;
    return r;
  }
  float theta = acos(dot); float sinTheta = sin(theta);
  float a = sin((1 - t) * theta) / sinTheta;
  float b = sin(t * theta) / sinTheta;

  Quaternion r;
  r.x = a*q1.x + b*q2.x; r.y = a*q1.y + b*q2.y;
  r.z = a*q1.z + b*q2.z; r.w = a*q1.w + b*q2.w;
  return r;
}

Quaternion quatMultiply(Quaternion a, Quaternion b) {
  Quaternion r;
  r.w = a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z;
  r.x = a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y;
  r.y = a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x;
  r.z = a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w;
  return r;
}

Vector3 rotateBodyPoint(Vector3 point, BodyTarget& body) {
  Quaternion q = body.rot;
  float xx = q.x*q.x, yy = q.y*q.y, zz = q.z*q.z;
  float xy = q.x*q.y, xz = q.x*q.z, yz = q.y*q.z;
  float wx = q.w*q.x, wy = q.w*q.y, wz = q.w*q.z;
  Vector3 out;
  out.x = (1 - 2*(yy + zz))*point.x + (2*(xy - wz))*point.y + (2*(xz + wy))*point.z;
  out.y = (2*(xy + wz))*point.x + (1 - 2*(xx + zz))*point.y + (2*(yz - wx))*point.z;
  out.z = (2*(xz - wy))*point.x + (2*(yz + wx))*point.y + (1 - 2*(xx + yy))*point.z;
  return out;
}

Vector3 translateBodyPoint(Vector3 point, BodyTarget& body) {
  point.x += body.x; point.y += body.y; point.z += body.z;
  return point;
}

Vector3 applyBodyControl(Vector3 point) {
  point = rotateBodyPoint(point, bodyTargetFilt);
  point = translateBodyPoint(point, bodyTargetFilt);
  return point;
}





