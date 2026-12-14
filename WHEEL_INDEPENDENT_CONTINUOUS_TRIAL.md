# Independent-wheel LADRC vs PID: uninterrupted closed-loop start/stop

This **experimental** branch must be used with the matching experimental
\`zlac8015d_hardware\` plugin branch
\`experiment/wheel-independent-continuous-adrc-pid\`.
The stable/main branches are unchanged.

## Controllers and identified parameters

Both experiments regulate wheel angular velocity independently:
\`wheel_L -> current_L\` and \`wheel_R -> current_R\`.
The standard differential-drive ROS2 controller converts \`cmd_vel\` to the
two wheel angular-speed references; there is no body-frame MIMO control,
wheel coupling, or wheel-sync correction in these modes.

| parameter | value | comment |
| --- | --- | --- |
| wheel radius \`r\` | 0.064 m | \`mimo_wheel_radius\` |
| wheel separation \`l\` | 0.354 m | \`mimo_wheel_separation\` |
| identified nominal gain \`b0_left/right\` | 18 (rad/s²)/A | per wheel |
| identified input delay \`L\` | 0.023 s | identified *plant* dead time; not explicitly implemented as a delay in either controller |
| first-order LADRC bandwidth \`wc\` | 5 rad/s | both wheels |
| LESO bandwidth \`wo\` | 40 rad/s | both wheels |
| wheel PID \`Kp\` | 0.88 | parallel form |
| wheel PID \`Ki\` | 1.75 | parallel form |
| wheel PID \`Kd\` | 0.015 | derivative on measured speed |
| PID filter \`N\` | 100 1/s | implemented via \`tau=0.01 s\` |

The real PID uses filtered differentiation of encoder speed on fresh CAN TPDO0
samples. This is not the same discrete-time PID algorithm as the Simulink
block, despite matching gains and continuous-time filter time constant.

### Continuous control logic

- \`wheel_ladrc_continuous_actual_current\`:
  two first-order LESOs \`z1_L,z2_L\`, \`z1_R,z2_R\`; the known model input is
  the measured motor current from TPDO1. Controller
  \`u=(wc*(reference-z1)-z2)/b0\` for each wheel.
- \`wheel_pid_continuous\`:
  two independent parallel PIDF controllers with conditional integration
  anti-windup, derivative on measured wheel speed.
- Both modes are active **from standstill through acceleration, tracking,
  command zero, and actual stopping**: no open-loop startup,
  BREAKAWAY, stop-specific feedforward, special stop ramp, or ZERO HOLD.
  PID integrator and LADRC LESO states persist through the zero reference.
  Only restarting the controller or fault recovery resets them.
- Both share current cap up to **8 A** (configured here as 8 A),
  current slew **20 A/s**, measured speed/current freshness timeout **30 ms**,
  per-wheel 2.0 m/s overspeed latch which forces BOTH motor-current requests to
  zero until controller restart.
- These safety checks are software protections, not a physical emergency stop.
  A watchdog auto-restart can clear the overspeed latch.

## Build both repos

Stop the robot controller and any external watchdog before switching branches.

\`\`\`bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws/src/zlac8015d_hardware
git fetch origin
git switch --track origin/experiment/wheel-independent-continuous-adrc-pid

cd ~/ros2_ws/src/zlac8015d_can_bringup
git fetch origin
git switch --track origin/experiment/wheel-independent-continuous-adrc-pid

cd ~/ros2_ws
colcon build --packages-select zlac8015d_hardware zlac_can_bringup --symlink-install
source install/setup.bash
\`\`\`

If you have uncommitted local changes, save or stash them before
\`git switch\`. If already on the branch, use
\`git switch experiment/wheel-independent-continuous-adrc-pid\`
and \`git pull --ff-only\`.

### Verify installed URDF

\`\`\`bash
grep -E 'control_mode|ladrc_b0|ladrc_wc|ladrc_wo|pid_(kp|ki|kd)|pid_derivative_filter_tau_s|no_breakaway_current_limit' \
  "$(ros2 pkg prefix --share zlac_can_bringup)/urdf/orange_go_2025.urdf"
\`\`\`

## Launch

Independent wheel LADRC:

\`\`\`bash
ZLAC_CONTROL_MODE=wheel_ladrc_continuous_actual_current \
  ros2 launch zlac_can_bringup zlac_can_bringup.launch.py
\`\`\`

Independent wheel PID:

\`\`\`bash
ZLAC_CONTROL_MODE=wheel_pid_continuous \
  ros2 launch zlac_can_bringup zlac_can_bringup.launch.py
\`\`\`

Check ROS startup logs for
\`Configured mode=wheel_ladrc_continuous_actual_current\` or
\`Configured mode=wheel_pid_continuous\`, respectively, **and**
\`WHEEL_INDEPENDENT_CONTINUOUS_PID_LADRC_20261214_R1 active\`.
These are runtime compiled-plugin markers.

**Do not run an old \`can_launch_watchdog.py\` in parallel:** the earlier
watchdog hardcodes a different MIMO mode and starts its own ROS launch.

## Data capture

The existing commands and GPS recorder are unchanged:

\`\`\`bash
ros2 run zlac_can_bringup run_cmdvel_trial_gps.py \
  --linear 0.1 --angular 0.0 --duration 3.0 --arm
\`\`\`

The recorder mode-to-hardware CSV mapping includes:

- \`/tmp/ladrc_wheel_continuous_actual_current_200hz.csv\`
- \`/tmp/pid_wheel_continuous_200hz.csv\`

The LADRC CSV's \`z1_left,z2_left,z1_right,z2_right\` columns are wheel
velocity and estimated total wheel disturbance; PID \`z2_*\` values are
only placeholders (zero). PID internal integral and filtered derivative are
exported using the existing \`pid_integral_*_A\` and \`pid_dvel_*\` columns.

## Offline tests

\`\`\`bash
cd ~/ros2_ws/src/zlac8015d_can_bringup
python3 -m unittest discover -s tests -p 'test_sim_pid_gain_profile.py' -v
python3 -m unittest discover -s tests -p 'test_cmdvel_trial_provenance.py' -v

cd ~/ros2_ws
colcon test --packages-select zlac8015d_hardware
colcon test-result --verbose
\`\`\`

## Safety/interpretation

Start with wheels suspended and a working independent hardware emergency
stop, then proceed to low-speed, isolated grounded testing. Do not directly
run the 1 m/s experimental profile. The PID integral gain is considerably
higher than previous physical tests. Record launch log, actual current
response, speed response, overcurrent/saturation, and stop residual speed.

No physical robot test or ROS2 build has been performed by the author of
these branch changes.
