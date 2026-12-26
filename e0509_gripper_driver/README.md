# e0509_gripper_driver

ROBOTIS RH-P12-RN(A) on the Doosan E0509 tool flange. Modbus RTU runs through the
flange X1 serial port using the dsr_controller2 flange services (`/dsr01/flange/*`,
branch `feature/flange-modbus`).

## Run

```bash
# real: start the Doosan bringup first (mode:=real), then
ros2 launch e0509_gripper_driver gripper.launch.py
# no hardware
ros2 launch e0509_gripper_driver gripper.launch.py transport:=sim sim_object_position:=420
```

The driver only reads on startup. It moves the gripper only when it receives a command.

## Interfaces (namespace `dsr01`)

| name | type | notes |
|---|---|---|
| `gripper/gripper_cmd` | `control_msgs/action/GripperCommand` | `position` = finger gap [m] (`command_units: width`; `<= 0` = `close_position`, tips touching) or rh_r1 [rad] (`joint`); `max_effort` = Goal Current [mA], `<= 0` uses `default_current_ma` |
| `gripper/set_torque` | `std_srvs/SetBool` | before torque on, the goal is set to the present position |
| `gripper/stop` | `std_srvs/Trigger` | stops a running goal and holds where it is |
| `joint_states` | `sensor_msgs/JointState` | `rh_r1` [rad]; `effort` = current [A] |
| `gripper/status` | `diagnostic_msgs/DiagnosticStatus` | position, width_mm, current, goal current, torque, hw_error, temperature, voltage, last_outcome |

```bash
# close to a 50 mm gap with 150 mA
ros2 action send_goal /dsr01/gripper/gripper_cmd control_msgs/action/GripperCommand \
  "{command: {position: 0.050, max_effort: 150}}" --feedback
# fully open
ros2 action send_goal /dsr01/gripper/gripper_cmd control_msgs/action/GripperCommand \
  "{command: {position: 0.105, max_effort: 0}}"
```

## Result outcomes

| outcome | action | meaning |
|---|---|---|
| reached | succeeded, `reached_goal` | within `tolerance` of the goal |
| grasped | succeeded, `stalled` | closing stopped short: an object is held; the goal moves to contact + `hold_offset`, so the gripper travels at most that far if the object slips |
| blocked | aborted, `stalled` | opening was blocked; the gripper holds where it stopped |
| timeout / error | aborted | the gripper holds its present position |
| canceled | canceled | the gripper holds its present position |

The grasp test is: position error >= `contact_error` and no motion for `contact_reads`
reads in a row. Moving Status / In-Position are not used: they stay 0x31 even while
blocked (measured). Measured on hardware, the current is about 69 mA per pulse of
error and saturates at Goal Current.

## Safety and write policy

- Only FC 0x03, 0x06 and 0x10 are used. FC 0x17 is not supported by the gripper.
- A write is never resent. If the acknowledgement is missing, the register is read back once and the write counts only if the value matches.
- `flange_allow_write` on the controller is set at start and cleared on exit (`manage_write_access`).
- Link recovery: after `reconnect_after_failures` (3) failed state reads in a row, for example when the bringup restarts and the controller closes the port and clears `flange_allow_write`, goals are rejected and every `reconnect_interval_s` (2 s) the driver re-grants write access, reopens the port and re-identifies the gripper. Recovery only reads; nothing moves.
- Command latency: every flange transaction takes about 230-250 ms (the controller's flange serial relay, independent of frame size and of `pre_read_delay_ms`). A goal therefore starts from the last polled state when it is younger than `state_max_age_s` (0.5 s) and shows torque on and no error, and the move loop reuses that state, so the goal-position write is the first frame sent. Measured 2026-12-26 with the wrist camera: first visible finger motion 0.29-0.51 s after the goal (was about 0.85-1.1 s); the remainder is waiting for an in-flight poll read (0-0.25 s) plus the write reaching the gripper.
- The default force is 150 mA. Commands are clamped to `max_current_ma` and to the gripper's Current Limit.

## Timing (flange X1, measured)

About 230–243 ms per transaction (about 4/s). A command costs one write, then reads
until the gripper settles. A full stroke takes about 1.6 s with acceleration 3447.

Width calibration: `e0509_gripper_description/docs/gripper_width_calibration.md`
(`width_pulse_offset` is setup-specific).
