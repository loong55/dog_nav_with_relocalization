#pragma once
#include <memory>

namespace gy {
struct Backend {
  virtual ~Backend() = default;
  virtual int init() = 0;
  virtual int GetSdkSwitch() = 0;
  virtual int Move(double lm, double vm, double lrm) = 0;
  virtual int StopMove() = 0;
};
using CreateBackend = Backend *(*)();
}  // namespace gy
