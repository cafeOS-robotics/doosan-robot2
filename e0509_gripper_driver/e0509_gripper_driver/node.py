"""ROS 2 node: RH-P12-RN(A) on the E0509 flange.

Interfaces (relative to the node namespace, e.g. /dsr01):
  action   gripper/gripper_cmd   control_msgs/action/GripperCommand
             command.position: finger gap [m] (command_units=width, default) or
                               rh_r1 joint angle [rad] (command_units=joint)
             command.max_effort: Goal Current [mA]; <= 0 uses default_current_ma
             result.effort: present current [mA]; stalled = object grasped / blocked
  service  gripper/set_torque    std_srvs/SetBool
  service  gripper/stop          std_srvs/Trigger   (goal = present position)
  topic    joint_states          sensor_msgs/JointState  (rh_r1 [rad], effort = current [A])
  topic    gripper/status        diagnostic_msgs/DiagnosticStatus

Nothing moves on startup: the node only reads. Torque is switched on at the first
command only when auto_torque_on is true.

Link recovery: after reconnect_after_failures consecutive failed state reads (e.g. the
controller restarted, which closes the flange port and resets flange_allow_write), the node
marks the link down, rejects goals, and every reconnect_interval_s re-grants write access,
reopens the port and re-identifies the gripper. Recovery only reads; nothing moves.
"""
import math
import signal
import dataclasses
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions

from control_msgs.action import GripperCommand
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

from . import registers as R
from .calibration import WidthModel
from .core import GripperCore, GripperError
from .modbus import ModbusError
from .motion import MoveParams, execute_move
from .transport import TransportError

COMM_ERRORS = (TransportError, ModbusError, GripperError)


class GripperDriver(Node):
    def __init__(self):
        super().__init__('gripper_driver')
        d = self.declare_parameter
        d('transport', 'flange')                       # flange | sim
        d('flange_service_prefix', '/dsr01/flange')
        d('controller_node', '/dsr01/dsr_controller2')
        d('manage_write_access', True)                 # set flange_allow_write true/false
        d('open_port', True)
        d('port', 1)
        d('baudrate', 57600)
        d('device_id', 1)
        d('poll_rate_hz', 4.0)
        d('joint_name', 'rh_r1')
        # rh_r1 [rad] = polynomial in pulse (highest power first), fitted so the URDF finger gap
        # equals the width model (max 0.11 mm) and is exactly 0 at 734 pulses (tips touch)
        d('joint_coeffs', [-5.0959141253e-08, 1.5449615951e-03, 1.2642029423e-02])
        d('joint_max_rad', 1.15)                       # URDF rh_r1 upper limit (published value is clamped)
        d('command_units', 'width')                    # width | joint
        d('open_position', 0)
        d('close_position', 734)                       # stock tips touch (ruler + current step test 2026-12-26)
        d('default_current_ma', 150)
        d('max_current_ma', 661)
        d('profile_acceleration', 3447)                # < 0: leave as is
        d('auto_torque_on', True)
        d('move_timeout_s', 8.0)
        d('tolerance', 3)
        d('contact_error', 3)
        d('contact_reads', 2)
        d('hold_offset', 10)
        d('width_pulse_offset', 29.7269)               # width model, see calibration.py
        d('width_k', 0.00149850)
        d('width_offset_mm', 3.0496)
        d('sim_object_position', -1)                   # sim only: < 0 = no object
        d('reconnect_after_failures', 3)               # consecutive failed reads; 0 disables
        d('reconnect_interval_s', 2.0)
        d('state_max_age_s', 0.5)                      # a goal may start from a polled state this fresh; 0 = always read

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = {n: g(n) for n in (
            'transport', 'flange_service_prefix', 'controller_node', 'manage_write_access',
            'open_port', 'port', 'baudrate', 'device_id', 'poll_rate_hz', 'joint_name',
            'joint_coeffs', 'joint_max_rad', 'command_units', 'open_position', 'close_position',
            'default_current_ma', 'max_current_ma', 'profile_acceleration', 'auto_torque_on',
            'move_timeout_s', 'tolerance', 'contact_error', 'contact_reads', 'hold_offset',
            'width_pulse_offset', 'width_k', 'width_offset_mm', 'sim_object_position',
            'reconnect_after_failures', 'reconnect_interval_s', 'state_max_age_s')}
        if self.p['command_units'] not in ('width', 'joint'):
            raise ValueError('command_units must be width or joint')
        self.width = WidthModel(k=float(self.p['width_k']),
                                pulse_offset=float(self.p['width_pulse_offset']),
                                width_offset=float(self.p['width_offset_mm']))
        self.move_params = MoveParams(
            tolerance=self.p['tolerance'], contact_error=self.p['contact_error'],
            contact_reads=self.p['contact_reads'], hold_offset=self.p['hold_offset'],
            timeout=self.p['move_timeout_s'])

        self._io_group = MutuallyExclusiveCallbackGroup()   # service client responses
        self._cb_group = ReentrantCallbackGroup()
        if self.p['transport'] == 'sim':
            from .sim import SimGripperTransport
            obj = self.p['sim_object_position']
            self.transport = SimGripperTransport(self.p['device_id'],
                                                 object_position=obj if obj >= 0 else None)
        elif self.p['transport'] == 'flange':
            from .transport import FlangeTransport
            self.transport = FlangeTransport(self, self.p['flange_service_prefix'], self.p['port'],
                                             self.p['baudrate'], callback_group=self._io_group)
        else:
            raise ValueError('transport must be flange or sim')
        self.core = GripperCore(self.transport, self.p['device_id'])

        self.ready = False
        self.info = {}
        self.last_state = None
        self._last_state_t = 0.0      # monotonic time of last_state; 0 = invalid
        self._reads = 0               # fresh state reads made by _prepare (diagnostics)
        self.last_outcome = 'none'
        self._busy = threading.Lock()
        self._acc_done = False
        self._write_access = False
        self._stop_requested = threading.Event()
        self._fail_count = 0
        self._link_down = False
        self._last_reconnect = 0.0

        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.status_pub = self.create_publisher(DiagnosticStatus, 'gripper/status', 10)
        self.create_service(SetBool, 'gripper/set_torque', self._on_set_torque,
                            callback_group=self._cb_group)
        self.create_service(Trigger, 'gripper/stop', self._on_stop, callback_group=self._cb_group)
        self.action = ActionServer(
            self, GripperCommand, 'gripper/gripper_cmd', execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=self._cb_group)

        self._startup_timer = self.create_timer(0.5, self._startup, callback_group=self._cb_group)
        self.create_timer(1.0 / max(0.1, self.p['poll_rate_hz']), self._poll,
                          callback_group=self._cb_group)

    # startup --------------------------------------------------------------------
    def _startup(self):
        if self.ready:
            return
        if self.p['transport'] == 'flange' and not self.transport.ready():
            self.get_logger().info('waiting for flange services...', throttle_duration_sec=5.0)
            return
        self._startup_timer.cancel()
        if self.p['transport'] == 'flange':
            if self.p['manage_write_access']:
                self._set_write_access(True)
            if self.p['open_port']:
                ok, msg = self.transport.open()
                # newer flange I/O boards do not support open/close; keep going and let reads decide
                self.get_logger().info(f'flange serial_open: {ok} {msg}')
        try:
            self.info = self.core.identify()
        except COMM_ERRORS as e:
            self.get_logger().error(f'gripper not responding: {e}; retrying')
            self._startup_timer.reset()
            return
        if self.info['model'] != R.MODEL_NUMBER:
            self.get_logger().error(f'unexpected model {self.info["model"]}, commands disabled')
            return
        if self.info['op_mode'] != R.OP_MODE_CURRENT_BASED_POSITION:
            self.get_logger().error(f'operating mode {self.info["op_mode"]} is not 5 '
                                    '(current-based position), commands disabled')
            return
        self.ready = True
        self.get_logger().info(f'RH-P12-RN(A) ready: {self.info}')

    def _set_write_access(self, allow):
        from rclpy.parameter_client import AsyncParameterClient
        client = AsyncParameterClient(self, self.p['controller_node'])
        if not client.wait_for_services(timeout_sec=3.0):
            self.get_logger().warn('controller parameter service not available: '
                                   f'set {self.p["controller_node"]} flange_allow_write manually')
            return False
        done = threading.Event()
        fut = client.set_parameters([Parameter('flange_allow_write', value=allow)])
        fut.add_done_callback(lambda _f: done.set())
        ok = done.wait(3.0) and fut.result() is not None and all(r.successful for r in fut.result().results)
        self._write_access = allow if ok else self._write_access
        self.get_logger().info(f'flange_allow_write -> {allow}: {"ok" if ok else "FAILED"}')
        return ok

    def release_write_access(self):
        if self._write_access:
            self._set_write_access(False)

    # state publishing -------------------------------------------------------------
    def _publish(self, st):
        self.last_state = st
        self._last_state_t = time.monotonic()
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.p['joint_name']]
        js.position = [self._joint_rad(st.position)]
        js.effort = [st.current / 1000.0]
        self.js_pub.publish(js)

        s = DiagnosticStatus(name='rh_p12_rn_a', hardware_id=f'flange-x1-id{self.p["device_id"]}')
        if st.hw_error:
            s.level, s.message = DiagnosticStatus.ERROR, f'hardware error 0x{st.hw_error:02x}'
        elif st.temperature >= 70:
            s.level, s.message = DiagnosticStatus.WARN, f'temperature {st.temperature} C'
        else:
            s.level, s.message = DiagnosticStatus.OK, 'ok'
        vals = dict(position=st.position, goal_position=st.goal_position,
                    width_mm=f'{self.width.width_mm(st.position):.1f}', current_ma=st.current,
                    goal_current_ma=st.goal_current, torque=int(st.torque), moving=st.moving,
                    moving_status=f'0x{st.moving_status:02x}', hw_error=st.hw_error,
                    temperature_c=st.temperature, voltage_v=f'{st.voltage:.1f}',
                    profile_acc=st.profile_acc, last_outcome=self.last_outcome)
        s.values = [KeyValue(key=k, value=str(v)) for k, v in vals.items()]
        self.status_pub.publish(s)

    def _poll(self):
        if not self.ready or not self._busy.acquire(blocking=False):
            return
        try:
            if self._link_down:
                self._try_reconnect()
                return
            self._publish(self.core.read_state())
            self._fail_count = 0
        except COMM_ERRORS as e:
            self._fail_count += 1
            self.get_logger().warn(f'state read failed: {e}', throttle_duration_sec=5.0)
            n = self.p['reconnect_after_failures']
            if n > 0 and self._fail_count >= n:
                self._link_down = True
                self.get_logger().warn(f'link lost after {self._fail_count} failed reads; '
                                       'reconnecting (goals rejected until restored)')
                self._publish_link_down(str(e))
        finally:
            self._busy.release()

    def _publish_link_down(self, detail):
        s = DiagnosticStatus(name='rh_p12_rn_a', hardware_id=f'flange-x1-id{self.p["device_id"]}',
                             level=DiagnosticStatus.ERROR, message='link down, reconnecting')
        s.values = [KeyValue(key='detail', value=detail), KeyValue(key='link', value='down'),
                    KeyValue(key='failed_reads', value=str(self._fail_count))]
        self.status_pub.publish(s)

    def _try_reconnect(self):
        """Re-grant write access, reopen the port, re-identify. Reads only; nothing moves."""
        now = time.monotonic()
        if now - self._last_reconnect < self.p['reconnect_interval_s']:
            return
        self._last_reconnect = now
        if not self.transport.ready():
            self._publish_link_down('flange services not available')
            return
        if self.p['transport'] == 'flange':
            if self.p['manage_write_access']:
                self._set_write_access(True)
            if self.p['open_port']:
                ok, msg = self.transport.open()
                self.get_logger().info(f'reconnect: serial_open {ok} {msg}')
        try:
            info = self.core.identify()
        except COMM_ERRORS as e:
            self.get_logger().warn(f'reconnect: gripper not responding: {e}', throttle_duration_sec=10.0)
            self._publish_link_down(str(e))
            return
        if info['model'] != R.MODEL_NUMBER or info['op_mode'] != R.OP_MODE_CURRENT_BASED_POSITION:
            self.get_logger().error(f'reconnect: unexpected gripper {info}, commands disabled')
            self.ready = False
            return
        self.info = info
        self._acc_done = False        # the gripper may have been power-cycled
        self._fail_count = 0
        self._link_down = False
        self.get_logger().info(f'link restored: {info}')

    # commands ---------------------------------------------------------------------
    def _target_pulse(self, position):
        if self.p['command_units'] == 'joint':
            pulse = self._pulse_for_joint(position)
        elif position <= 0.0:
            pulse = self.p['close_position']      # "close": stop where the tips touch
        else:
            pulse = self.width.pulse_for_width(position * 1000.0)
        lo = max(self.p['open_position'], self.info.get('min_position', 0))
        hi = min(self.p['close_position'], self.info.get('max_position', 1150))
        return max(lo, min(hi, pulse))

    def _feedback_position(self, pulse):
        if self.p['command_units'] == 'joint':
            return self._joint_rad(pulse)
        return self.width.width_mm(pulse) / 1000.0

    def _joint_raw(self, pulse):
        q = 0.0
        for a in self.p['joint_coeffs']:
            q = q * pulse + a
        return q

    def _joint_rad(self, pulse):
        return max(0.0, min(self.p['joint_max_rad'], self._joint_raw(pulse)))

    def _pulse_for_joint(self, q):
        lo, hi = 0.0, float(self.info.get('max_position', 1150))   # map is monotonic here
        for _ in range(40):
            mid = (lo + hi) / 2.0
            lo, hi = (mid, hi) if self._joint_raw(mid) < q else (lo, mid)
        return round((lo + hi) / 2.0)

    def _on_goal(self, goal):
        if not self.ready or self._link_down:
            self.get_logger().warn('goal rejected: gripper not ready' if not self.ready
                                   else 'goal rejected: link down, reconnecting')
            return GoalResponse.REJECT
        if not math.isfinite(goal.command.position):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _prepare(self, current_ma):
        """Make the gripper ready for a move; return the state the move starts from.

        Every flange transaction costs ~230 ms, so a state polled less than state_max_age_s
        ago (the driver is idle between goals, so the fingers are where it says) is reused
        when it shows torque on and no error; otherwise the state is read fresh."""
        st = self.last_state
        age = time.monotonic() - self._last_state_t
        if (st is None or age > self.p['state_max_age_s'] or not st.torque or st.hw_error
                or not self._acc_done):
            st = self.core.read_state()
            self._reads += 1
            self._publish(st)
        if st.hw_error:
            raise GripperError(f'hardware error 0x{st.hw_error:02x}')
        if not self._acc_done and self.p['profile_acceleration'] >= 0:
            if st.profile_acc != self.p['profile_acceleration']:
                self.core.set_profile_acceleration(self.p['profile_acceleration'])
            self._acc_done = True
        if st.goal_current != current_ma:
            self.core.set_goal_current(current_ma)
            st = dataclasses.replace(st, goal_current=current_ma)
        if not st.torque:
            if not self.p['auto_torque_on']:
                raise GripperError('torque is off (auto_torque_on is false)')
            # hold where it is before enabling torque, so it cannot jump to an old goal
            self.core.set_goal_position(st.position)
            self.core.set_torque(True)
            st = dataclasses.replace(st, torque=True, goal_position=st.position)
        return st

    def _execute(self, goal_handle):
        cmd = goal_handle.request.command
        result = GripperCommand.Result()
        t_in = time.monotonic()
        if not self._busy.acquire(timeout=2.0):
            goal_handle.abort()
            return result
        try:
            limit = min(self.p['max_current_ma'], self.info.get('current_limit', 661))
            current = int(cmd.max_effort) if cmd.max_effort > 0 else int(self.p['default_current_ma'])
            current = max(1, min(limit, current))
            target = self._target_pulse(cmd.position)
            self.get_logger().info(f'command: target {target} pulse, goal current {current} mA')
            t_prep = time.monotonic()
            reads_before = self._reads
            try:
                start = self._prepare(current)
            except COMM_ERRORS as e:
                self.last_outcome = 'error'
                self.get_logger().error(f'prepare failed: {e}')
                goal_handle.abort()
                return result

            fb = GripperCommand.Feedback()

            def on_state(st):
                self._publish(st)
                fb.position = self._feedback_position(st.position)
                fb.effort = float(st.current)
                goal_handle.publish_feedback(fb)

            self.get_logger().info(f'bus wait {1000 * (t_prep - t_in):.0f} ms, '
                                   f'prepare {1000 * (time.monotonic() - t_prep):.0f} ms, '
                                   f'{self._reads - reads_before} state read(s)')
            self._stop_requested.clear()
            res = execute_move(self.core, target, self.move_params, start=start,
                               should_cancel=lambda: (goal_handle.is_cancel_requested
                                                      or self._stop_requested.is_set()),
                               on_state=on_state)
            self.last_outcome = res.outcome
            result.position = self._feedback_position(res.position)
            result.effort = float(res.current)
            result.stalled = res.stalled
            result.reached_goal = res.reached
            self.get_logger().info(f'{res.outcome}: position {res.position}, '
                                   f'current {res.current} mA, {res.message}')
            if res.outcome == 'canceled' and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif res.ok:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return result
        finally:
            self._busy.release()

    def _on_set_torque(self, req, res):
        if not self.ready:
            res.success, res.message = False, 'not ready'
            return res
        with self._busy:
            self._last_state_t = 0.0
            try:
                if req.data:
                    st = self.core.read_state()
                    self.core.set_goal_position(st.position)
                self.core.set_torque(req.data)
                res.success, res.message = True, f'torque {"on" if req.data else "off"}'
            except COMM_ERRORS as e:
                res.success, res.message = False, str(e)
        return res

    def _on_stop(self, _req, res):
        if not self.ready:
            res.success, res.message = False, 'not ready'
            return res
        self._stop_requested.set()          # a running goal stops itself and holds
        self._last_state_t = 0.0
        try:
            st = self.core.read_state()
            self.core.set_goal_position(st.position)
            res.success, res.message = True, f'holding at {st.position}'
        except COMM_ERRORS as e:
            res.success, res.message = False, str(e)
        return res


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = GripperDriver()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    # Explicit handlers: a process started in the background of a non-interactive shell
    # inherits SIGINT as ignored, and SIGTERM would skip releasing flange_allow_write.
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    try:
        while spin.is_alive() and not stop.wait(0.5):
            pass
    finally:
        try:
            node.release_write_access()
        except Exception as e:  # noqa: BLE001
            node.get_logger().warn(f'could not release flange_allow_write: {e}')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
