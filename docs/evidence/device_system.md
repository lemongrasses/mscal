# Offline device system test (2026-12-11)

Synthetic evidence (simulated devices, no hardware): `tests/e2e/test_device_system.py`, development PC (x86_64).

A camera-IMU recording on one ideal clock (camera 20 Hz, IMU 200 Hz on one rigid body in front of a 6×9
checkerboard, known T_cam_imu; `tests/e2e/rig_sim.py`, the same motion as the rig system test) is replayed through
the device interface with a simulated clock per stream, recorded on host receive time, imported and analysed.

| | Injected | Recovered |
|---|---|---|
| Camera clock | offset 1234.5 s, drift 0 ppm, stamp noise 20 µs | device stamp at the first sample 1234.4999 s, drift +4.35 ppm (the fit's 1σ for 240 frames over 12 s with 0.3 ms receive scatter is ≈ 5.6 ppm, for the IMU ≈ 0.7 ppm; the test allows 5σ + 1 ppm) |
| IMU clock | offset 87.25 s, drift +30 ppm, stamp noise 2 µs | 87.2501 s, +30.93 ppm |
| Camera receive latency | 8 ms + half-normal jitter σ 0.5 ms | receive scatter 0.276 ms (expected 0.301 ms) |
| IMU receive latency | 2 ms + half-normal jitter σ 0.2 ms | receive scatter 0.121 ms (expected 0.121 ms) |
| Camera–IMU time shift on host receive time (t_imu = t_cam + shift) | L_imu − L_cam = −6.24 ms (mean latencies) | −6.32 ms |
| T_cam_imu | known | 0.089° / 3.3 mm from it; validation passed |

Also checked: recording such a replay on the devices' own time is refused (two clocks); a simulated clock for a
stream the dataset does not have, or with too few values, is refused.

Reading:
- On host receive time, what camera–IMU calibrates as the "time shift" is the difference of the mean transport
  latencies; their jitter is the receive scatter `dataset timing` reports. With the rig's devices on separate clocks,
  this is the expected situation (`docs/timing.md`), and the time shift has to be re-estimated if a transport
  changes (driver, USB/GigE settings, load).
- The device-clock fit reads drift and offset of each device's own clock from `device_stamps.csv`; it does not
  need the devices to be synchronised, and it is what a real recording will show first.
