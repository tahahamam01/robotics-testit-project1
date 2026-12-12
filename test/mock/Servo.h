#pragma once
namespace mock { extern int servoAngle; extern int servoWrites; }
class Servo {
 public:
  void attach(int) {}
  void write(int a) { mock::servoAngle = a; mock::servoWrites++; }
};
