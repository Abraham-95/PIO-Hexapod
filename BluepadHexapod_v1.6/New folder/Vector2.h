#include <Arduio.h>
#include <vector.h>
using std::vector;

class Vector2 {
public:
  float x;
  float y;

  // constructor
  Vector2() {
    x = 0;
    y = 0;
  }

  Vector2(float newX, float newY) {
    x = newX;
    y = newY;
  }

  String toString() {
    String xs = String(x);
    String ys = String(y);

    String ret = "(" + xs + "," + ys + ")";
    return ret;
  }

  float magnitude() const {
    return sqrt(x * x + y * y);
  }

  // Function to normalize the vector
  void normalize() {
    float mag = magnitude();
    if (mag > 0) {
      x /= mag;
      y /= mag;
    }
  }

  Vector2 operator+(Vector2 val) {
    // Implement the multiply operator
    Vector2 result;
    result.x = x + val.x;
    result.y = y + val.y;
    return result;
  }

  Vector2 operator*(float val) {
    // Implement the multiply operator
    Vector2 result;
    result.x = x * val;
    result.y = y * val;
    return result;
  }

  Vector2 operator*(Vector2 val){
    // Implement the multiply operator
    Vector2 result;
    result.x = x * val.x;
    result.y = y * val.y;
    return result;
  }

  Vector2 rotate(int angle, Vector2 pivot) {
    // Translate line so pivot point is at the origin
    x -= pivot.x;
    y -= pivot.y;

    // Rotate point by angle
    int x_rotated = x * cos(angle) - y * sin(angle);
    int y_rotated = x * sin(angle) + y * cos(angle);

    // Translate point back to original position
    x = x_rotated + pivot.x;
    y = y_rotated + pivot.y;
    return Vector2(x, y);
  }
}

Vector2 GetPointOnBezierCurve(vector<Vector2>& controlPoints, float t) {
  Vector2 pos;
    int totalPoints = controlPoints.size();   //total number of control points
    if (totalPoints == 0) return pos;         // Return zero vector if no points are provided

    for (int i = 0; i < totalPoints; i++) {
      float b = binomialCoefficient(totalPoints - 1, i) * pow(1 - t, totalPoints - 1 - i) * pow(t, i);
      pos.x += b * controlPoints[i].x;
      pos.y += b * controlPoints[i].y;
    }
    return pos;
}

int binomialCoefficient(int n, int k) {
  int result = 1;

  // Calculate the binomial coefficient using the formula:
  // (n!) / (k! * (n - k)!)
  for (int i = 1; i <= k; i++) {
    result *= (n - (k - i));
    result /= i;
  }
  return result;
}

float lerp(float a, float b, float f) {
  return a * (1.0 - f) + (b * f);
}
Vector2 lerp(Vector2 a, Vector2 b, float f) {
  return Vector2(lerp(a.x, b.x, f), lerp(a.y, b.y, f));
}





