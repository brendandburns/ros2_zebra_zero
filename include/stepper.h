#ifndef __STEPPER_H__
#define __STEPPER_H__

#include "module.h"

class Stepper: public Module
{
public:
  Stepper(int index)
    : Module(index, ModuleType::STEPPER) {
  }
  ~Stepper() {
  }

  bool deactivate() override {return true;}
  bool moving() override {return false;}
};

#endif // __STEPPER_H__
