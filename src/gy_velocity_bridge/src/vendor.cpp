#include "backend.hpp"
#include <high_level_base.h>
#include <stdexcept>

namespace {
class Wheel final : public gy::Backend {
 public:
  int init() override {
    robot_ = createQuadruped();
    if (!robot_) throw std::runtime_error("createQuadruped returned null");
    return robot_->init();
  }
  int GetSdkSwitch() override { return robot_->GetSdkSwitch(); }
  int Move(double lm, double vm, double lrm) override { return robot_->Move(lm, vm, lrm); }
  int StopMove() override { return robot_->StopMove(); }
 private:
  std::shared_ptr<Robot> robot_;
};
}

extern "C" gy::Backend *gy_create_wheel() { return new Wheel; }
