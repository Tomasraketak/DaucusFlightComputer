// Compile-time feature detection for Voltino_TriSense >= 1.7.1.
// Kept in a header so Arduino IDE auto-prototyping never sees a template in .ino.
#ifndef DAUCUS_IMU_COMPAT_H
#define DAUCUS_IMU_COMPAT_H

#include <stdint.h>

template <typename IMU>
static inline auto daucus_imu_fifo_safe(IMU &imu, int) -> decltype(imu.getFIFOResyncCount(), bool())
{
    (void)imu;
    return true;
}

template <typename IMU>
static inline bool daucus_imu_fifo_safe(IMU &, long)
{
    return false;
}

#endif // DAUCUS_IMU_COMPAT_H
