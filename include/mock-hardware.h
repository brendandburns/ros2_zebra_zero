#ifndef __MOCK_HAL_H__
#define __MOCK_HAL_H__

#include "hal.h"

#include <vector>

namespace zebra_zero
{
  class MockHardwareAbstractionLayer: public zebra_zero::HardwareAbstractionLayer
  {
private:
    std::vector < bool > moving_;
    size_t noop_count_ = 0;
    std::vector < size_t > stop_counts_;
    std::vector < uint8_t > stop_flags_;
    uint8_t failing_stop_ = 0;
    size_t trajectory_count_ = 0;
    std::vector < uint8_t > trajectory_flags_, trajectory_pwm_;

public:
    MockHardwareAbstractionLayer();
    ~MockHardwareAbstractionLayer() = default;

    void SetMoving(uint8_t addr, bool moving);
    size_t NoOpCount() const;
    size_t StopCount(uint8_t addr) const;
    uint8_t StopFlags(uint8_t addr) const;
    void SetFailingStop(uint8_t addr);
    size_t TrajectoryCount() const;
    uint8_t TrajectoryFlags(uint8_t addr) const;
    uint8_t TrajectoryPwm(uint8_t addr) const;

    void Shutdown() override;
    uint8_t Init(char * path, int baudrate) override;
    uint8_t GetModType(uint8_t addr);
    bool DefineStatus(uint8_t addr, int flags) override;
    void NoOp(uint8_t addr) override;

    void InitPath(uint8_t addr) override;
    bool StartPathMode(uint8_t group_addr, uint8_t leader_addr) override;
    bool AddPathpoints(uint8_t addr, size_t num, long * pts) override;
    bool ResetPos(uint8_t addr) override;
    bool LoadTraj(
      uint8_t addr, uint8_t flags, int32_t position, uint32_t velocity,
      uint32_t acceleration, uint8_t pwm) override;
    bool StopMotor(uint8_t addr, uint8_t flags) override;
    long GetPos(uint8_t addr) override;
    void GetPosAndVel(uint8_t addr, int * pos, int * vel) override;
    bool SetGain(
      uint8_t addr, long Kp, long Kd, long Ki, long IL, long OL, long CL, long EL, long SR,
      long DC) override;

    bool Moving(uint8_t addr) override;
  };
}

#endif // __MOCK_HAL_H__
