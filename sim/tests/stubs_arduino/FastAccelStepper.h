#pragma once
#include "Arduino.h"
class FastAccelStepper {
 public:
  void setDirectionPin(int, bool){}
  void setSpeedInHz(uint32_t){}
  void setAcceleration(int32_t){}
  void move(int32_t){}
  void runForward(){}
  void runBackward(){}
  void stopMove(){}
  void forceStopAndNewPosition(int32_t){}
  int32_t getCurrentPosition(){return 0;}
  bool isRunning(){return false;}
};
class FastAccelStepperEngine {
 public:
  void init(){}
  FastAccelStepper* stepperConnectToPin(int){return nullptr;}
};
