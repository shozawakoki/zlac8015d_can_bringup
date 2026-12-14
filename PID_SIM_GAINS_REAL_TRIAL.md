# Real-robot validation profile: PID gains imported from Simulink

This branch is a **new, unverified experimental profile** for comparing real
robot PID responses against the simulation. It preserves the bringup `main`
branch and changes **only the source URDF PID gains and derivative time
constant**. It does not change the hardware controller algorithm or safety
limits.

## Configuration

| Parameter | Setting |
| --- | --- |
| Independent-wheel PID `pid_kp` | 0.88 |
| Independent-wheel PID `pid_ki` | 1.75 |
| Independent-wheel PID `pid_kd` | 0.015 |
| MIMO-PID `mimo_pid_{kp,ki,kd}_v` | 0.88 / 1.75 / 0.015 |
| MIMO-PID `mimo_pid_{kp,ki,kd}_omega` | 0.88 / 1.75 / 0.015 |
| `pid_derivative_filter_tau_s` | 0.01 s |
| Corresponding *continuous-time parallel-form* filter coefficient | `N=1/tau=100 s^-1` |

The real C++ controller exposes the first-order filter time constant
`pid_derivative_filter_tau_s`, not the Simulink parameter `N`.
For the parallel PIDF filter `D*N*s/(s+N)`, `tau=1/N`. The C++ implementation
filters **the measured velocity derivative** using
`alpha = sample_dt/(tau + sample_dt)` and updates it on **fresh CAN TPDO0
samples**. This is not necessarily the same discrete update formula, derivative
signal, or timing behavior as Simulink's PID block. **Identical numbers do not
prove identical closed-loop controllers.**

The `pid_*` scalar parameters are read by the independent-wheel `pid_torque`
controller; the six `mimo_pid_*` parameters are read by the
`mimo_pid_no_breakaway` and `mimo_pid_torque` controllers.
The real MIMO controller regulates body `[v, omega]` via a
coupled current-conversion matrix, rather than directly implementing the
two Simulink wheel PID blocks.

The default URDF `control_mode` remains `mimo_ladrc_torque`; always select
the desired PID experiment explicitly at launch.

## Build and verify

Stop the motor controller and any watchdog first. Then:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws/src/zlac8015d_can_bringup
git fetch origin
git switch --track origin/experiment/pid-kp088-ki175-kd0015-n100
python3 -m unittest discover -s tests -p 'test_sim_pid_gain_profile.py' -v

cd ~/ros2_ws
colcon build --packages-select zlac_can_bringup --symlink-install
source install/setup.bash

# Verify the *installed* URDF, not only the source file:
grep -E 'pid_(kp|ki|kd)|pid_derivative_filter_tau_s|mimo_pid_' \
  ~/ros2_ws/install/zlac_can_bringup/share/zlac_can_bringup/urdf/orange_go_2025.urdf
```

If your workspace uses a different installation layout, obtain the installed
share directory with
`ros2 pkg prefix --share zlac_can_bringup` instead of the hardcoded path.

## Start with the intended mode

MIMO PID no-breakaway:

```bash
ZLAC_CONTROL_MODE=mimo_pid_no_breakaway \
  ros2 launch zlac_can_bringup zlac_can_bringup.launch.py
```

Independent-wheel PID torque controller (different structure; do not combine
the two modes as the same test group):

```bash
ZLAC_CONTROL_MODE=pid_torque \
  ros2 launch zlac_can_bringup zlac_can_bringup.launch.py
```

Verify that the hardware startup log reports the requested
`Configured mode=...`. The launch log's generic `PID: Kp` line may reflect
the legacy scalar PID gains rather than the six MIMO gains. The installed URDF
parameters and run metadata together document the intended gains, but do not
prove the compiled plugin or runtime response matches the simulation.

## Safety and experimental comparability

- The integral gain `Ki=1.75` is substantially higher than the prior real
  test settings; do **not** begin with 1.0 m/s on a robot on the ground.
- Confirm independent emergency-stop operation; test only in a physically
  isolated safe setup, first off-ground at a small speed, then low-speed
  grounded trials.
- Watch for current saturation, excessive ramping, reverse motion after the
  stop command, and integral accumulation. A watchdog restart can clear a
  controller-latched overspeed stop; ensure restarting is safe.
- Differences from Simulink remain: command/current limits, CAN timing,
  dead time, filtered derivative discretization, setpoint weighting, the
  independent-wheel vs MIMO controller structure and plant modeling.
- Keep PID mode, gain profile and trial configuration in the saved
  `metadata.json` and verify the source/install configuration before each
  data collection batch.
