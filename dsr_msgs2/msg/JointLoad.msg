# Per-joint load snapshot of the arm, published by dsr_controller2 on state/joint_load.
# Read-only; nothing here commands the robot.
#
# Monitoring fields come from the controller's monitoring callback, which the controller
# refreshes about every 100 ms, so they repeat between updates at faster publish rates.
# RT fields come from the RT stream (read_data_rt) and are NaN when it is not connected.
std_msgs/Header header
bool rt_valid                      # RT fields below hold fresh data

# Monitoring (~10 Hz)
float64[6] position_deg            # actual joint position
float64[6] motor_current           # motor input current, controller units (A)
float64[6] motor_temperature       # motor temperature (degC)
float64[6] joint_torque            # joint torque sensor value (Nm)
float64[6] dynamic_torque          # model dynamics torque (Nm)
float64[6] external_joint_torque   # estimated external joint torque (Nm)
float64[6] external_tcp_force      # estimated external force/torque at the TCP (N, Nm)

# RT stream
float64[6] rt_motor_torque         # actual motor torque (Nm)
float64[6] rt_joint_torque         # actual joint torque (Nm)
float64[6] rt_gravity_torque       # model gravity torque (Nm)
float64[6] rt_external_joint_torque
float64[6] rt_external_tcp_force
float64[6] rt_joint_temperature    # (degC)
