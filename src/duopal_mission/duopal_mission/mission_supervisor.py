"""Runs the mission as a state machine over the action servers.

INIT -> APPROACH -> GRASP -> TRANSPORT -> PLACE -> DONE, and SAFE_STOP from any state when the
panel breaks or a step fails for good. Approach (with its detections) and grasp are retried once.
On each transition the lifecycle groups are switched: detectors, the robots' navigation and the
formation stack. State on /mission/state and /mission/marker, timeline in <out>/timeline.csv.
"""
import csv
import json
import math
import os
import threading
import time
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, Twist
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

from duopal_coordination.dual_carry_test import ROBOTS
from duopal_coordination.waits import Deadline
from duopal_interfaces.action import Approach, Grasp, Place, Transport
from duopal_interfaces.msg import MissionState, PanelMonitorState
from duopal_mission.common import pose_error
from duopal_mission.verdict import LIMITS, judge
from duopal_traffic.geometry import clearance, yaw_of
from duopal_traffic.worlds import world_config

LEADER = ROBOTS[0]
DETECTORS = ('panel_detector', 'station_marker_detector')
FORMATION_NODES = ('planner_server', 'controller_server', 'behavior_server', 'bt_navigator',
                   'velocity_smoother')
ATTEMPTS = 2
RETRY_DELAY = 2.0


class Failed(Exception):
    pass


class Step:
    """One action goal and what has come back from it."""

    def __init__(self, supervisor, client, goal, name):
        self.name = name
        self.report = name
        self.saved = False
        self.phase = ''
        self.handle = None
        self.result = None
        self.status = None
        self.supervisor = supervisor
        client.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(
            self.on_goal)

    def on_feedback(self, message):
        if message.feedback.phase != self.phase:
            self.phase = message.feedback.phase
            self.supervisor.event('step', f'{self.name}: {self.phase}')

    def on_goal(self, future):
        self.handle = future.result()
        if not self.handle.accepted:
            self.status = GoalStatus.STATUS_ABORTED
            return
        self.handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        response = future.result()
        self.result, self.status = response.result, response.status

    def done(self):
        return self.status is not None

    def succeeded(self):
        return self.status == GoalStatus.STATUS_SUCCEEDED and self.result.success

    def message(self):
        return self.result.message if self.result is not None else 'goal rejected'


class Supervisor(Node):
    def __init__(self):
        super().__init__('mission_supervisor', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        param = lambda name, value: self.declare_parameter(name, value).value
        self.from_station = param('from_station', 'a')
        self.to_station = param('to_station', 'b')
        self.auto_start = param('auto_start', True)
        self.out = param('out', '/tmp/mission')
        self.state, self.text = 'INIT', 'waiting for the robots'
        self.started = None
        self.start_requested = False
        self.broken = ''
        self.reason = ''
        self.panel_state = dict.fromkeys(ROBOTS)
        self.panel = None
        self.config = world_config(param('world', 'duopal_room.sdf'))
        self.limits = {name: param(name, value) for name, value in LIMITS.items()}
        self.truth = {}
        self.min_clearance = None
        self.slot_errors = {ns: (None, None) for ns in ROBOTS}
        self.placement_perceived = None
        self.monitor = None
        self.steps = {}
        self.lock = threading.Lock()
        self.clients_cache = {}
        os.makedirs(self.out, exist_ok=True)
        # The verdict of an earlier run must not be read as this one's.
        if os.path.exists(os.path.join(self.out, 'summary.json')):
            os.remove(os.path.join(self.out, 'summary.json'))
        self.timeline = open(os.path.join(self.out, 'timeline.csv'), 'w', newline='')
        self.writer = csv.writer(self.timeline)
        self.writer.writerow(['sim_t', 'wall_t', 'elapsed', 'state', 'event', 'message'])

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(MissionState, '/mission/state', latched)
        self.marker_pub = self.create_publisher(Marker, '/mission/marker', latched)
        self.create_service(Trigger, '~/start', self.on_start)
        self.create_subscription(String, '/panel_monitor/reason', self.on_broken, latched)
        for ns in ROBOTS:
            self.create_subscription(String, f'/{ns}/panel/state',
                                     lambda m, ns=ns: self.panel_state.__setitem__(ns, m.data), 10)
        self.create_subscription(PoseArray, '/glass_panel/pose',
                                 lambda m: setattr(self, 'panel', m.poses[0]), 1)
        for ns in ROBOTS:
            self.create_subscription(PoseArray, f'/{ns}/ground_truth',
                                     lambda m, ns=ns: self.truth.__setitem__(ns, m.poses[0]), 1)
        self.create_timer(0.1, self.watch_clearance)
        self.stop_pubs = [self.create_publisher(Twist, f'/{ns}/coop/cmd_vel', 10)
                          for ns in ROBOTS]
        self.stop_pubs.append(self.create_publisher(Twist, '/formation/cmd_vel', 10))
        self.approach = {ns: ActionClient(self, Approach, f'/{ns}/approach') for ns in ROBOTS}
        self.grasp = ActionClient(self, Grasp, '/mission/grasp')
        self.transport = ActionClient(self, Transport, '/mission/transport')
        self.place = ActionClient(self, Place, '/mission/place')
        self.create_timer(0.5, self.publish_state)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        return 0.0 if self.started is None else self.now() - self.started

    def event(self, kind, message):
        self.text = message
        self.get_logger().info(f'[{self.now():8.2f}] {self.state} {kind}: {message}')
        with self.lock:
            self.writer.writerow([round(self.now(), 2), round(time.time(), 1),
                                  round(self.elapsed(), 2), self.state, kind, message])
            self.timeline.flush()

    def enter(self, state):
        self.state = state
        self.steps = {}
        self.event('state', state)
        self.publish_state()

    def publish_state(self):
        step = ', '.join(f'{s.name}: {s.phase}' if len(self.steps) > 1 else s.phase
                         for s in self.steps.values() if not s.done())
        msg = MissionState(state=self.state, step=step, elapsed=self.elapsed(),
                           message=self.reason or self.text)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(msg)
        marker = Marker(ns='mission', type=Marker.TEXT_VIEW_FACING,
                        text=f'{self.state}  {step}\n{msg.elapsed:.0f} s'
                        + (f'\n{self.reason}' if self.reason else ''))
        marker.header.frame_id = 'map'
        marker.pose.position.y, marker.pose.position.z = 4.0, 2.0
        marker.scale.z = 0.45
        marker.color.a = marker.color.r = marker.color.g = marker.color.b = 1.0
        if self.state == 'SAFE_STOP':
            marker.color.g = marker.color.b = 0.0
        self.marker_pub.publish(marker)

    def on_start(self, request, response):
        self.start_requested = True
        response.success = self.state == 'INIT'
        response.message = 'starting' if response.success else f'already in {self.state}'
        return response

    def on_broken(self, msg):
        if msg.data and not self.broken:
            self.broken = f'panel broken ({msg.data})'
            self.event('broken', self.broken)

    # Waiting and services

    def wait(self, condition, timeout, what, watch=True):
        deadline = Deadline(self.now, timeout)
        while not condition():
            if watch and self.broken and self.state != 'INIT':
                raise Failed(self.broken)
            if deadline.expired():
                raise Failed(f'timeout waiting for {what} ({deadline.reason})')
            time.sleep(0.05)

    def sleep(self, dt):
        deadline = Deadline(self.now, dt)
        while not deadline.expired():
            time.sleep(0.01)
        if deadline.on_safety_limit():
            raise Failed(f'pause ended by the {deadline.reason}')

    def client(self, kind, name):
        if name not in self.clients_cache:
            self.clients_cache[name] = self.create_client(kind, name)
        return self.clients_cache[name]

    def call(self, kind, name, request, timeout=120.0):
        client = self.client(kind, name)
        self.wait(client.service_is_ready, timeout, f'service {name}', watch=False)
        future = client.call_async(request)
        self.wait(future.done, timeout, name, watch=False)
        return future.result()

    # Lifecycle groups

    def node_state(self, node):
        return self.call(GetState, f'{node}/get_state', GetState.Request()).current_state.id

    def transition(self, node, transition):
        request = ChangeState.Request(transition=Transition(id=transition))
        if not self.call(ChangeState, f'{node}/change_state', request).success:
            raise Failed(f'{node}: lifecycle transition {transition} failed')

    def detectors(self, wanted):
        """Activates exactly the given '<ns>/<detector>' nodes."""
        for node in [f'/{ns}/{name}' for ns in ROBOTS for name in DETECTORS]:
            state = self.node_state(node)
            if state == State.PRIMARY_STATE_UNCONFIGURED:
                self.transition(node, Transition.TRANSITION_CONFIGURE)
                state = State.PRIMARY_STATE_INACTIVE
            active = state == State.PRIMARY_STATE_ACTIVE
            if (node in wanted) != active:
                self.transition(node, Transition.TRANSITION_ACTIVATE if node in wanted
                                else Transition.TRANSITION_DEACTIVATE)
                self.event('lifecycle', f'{node} {"active" if node in wanted else "inactive"}')

    def manage(self, group, command, label, check, wanted):
        """A lifecycle manager command, checked on the state of one of its nodes."""
        start = time.time()
        response = self.call(ManageLifecycleNodes, f'{group}/manage_nodes',
                             ManageLifecycleNodes.Request(command=command), timeout=300.0)
        if not response.success or self.node_state(check) != wanted:
            raise Failed(f'{group}: {label} failed')
        self.event('lifecycle', f'{group} {label} ({time.time() - start:.1f} s wall)')

    def navigation(self, on):
        command = ManageLifecycleNodes.Request
        for ns in ROBOTS:
            group = f'/{ns}/lifecycle_manager_navigation'
            node = f'/{ns}/bt_navigator'
            active = self.node_state(node) == State.PRIMARY_STATE_ACTIVE
            if on and not active:
                first = self.node_state(node) == State.PRIMARY_STATE_UNCONFIGURED
                self.manage(group, command.STARTUP if first else command.RESUME, 'active', node,
                            State.PRIMARY_STATE_ACTIVE)
            elif not on and active:
                self.manage(group, command.PAUSE, 'inactive', node, State.PRIMARY_STATE_INACTIVE)

    def configure_formation(self):
        for name in FORMATION_NODES:
            node = f'/formation/{name}'
            if self.node_state(node) == State.PRIMARY_STATE_UNCONFIGURED:
                self.transition(node, Transition.TRANSITION_CONFIGURE)
        self.event('lifecycle', '/formation configured')

    def formation(self, on):
        command = ManageLifecycleNodes.Request
        node = '/formation/bt_navigator'
        if (self.node_state(node) == State.PRIMARY_STATE_ACTIVE) == on:
            return
        self.manage('/formation/lifecycle_manager_formation',
                    command.RESUME if on else command.PAUSE, 'active' if on else 'inactive', node,
                    State.PRIMARY_STATE_ACTIVE if on else State.PRIMARY_STATE_INACTIVE)

    def traffic_mode(self, mode):
        for ns in ROBOTS:
            request = SetParameters.Request(parameters=[ParameterMsg(name='mode',
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=mode))])
            client = self.client(SetParameters, f'/{ns}/traffic_rules/set_parameters')
            if client.service_is_ready():
                self.call(SetParameters, f'/{ns}/traffic_rules/set_parameters', request)

    # States

    def init(self):
        actions = [*self.approach.values(), self.grasp, self.transport, self.place]
        self.wait(lambda: all(a.server_is_ready() for a in actions), 900.0, 'action servers')
        self.event('ready', 'action servers up')

        def localized():
            for ns in ROBOTS:
                client = self.client(Trigger, f'/{ns}/lifecycle_manager_localization/is_active')
                if not client.service_is_ready():
                    return False
                future = client.call_async(Trigger.Request())
                deadline = Deadline(self.now, 5.0)
                while not future.done() and not deadline.expired():
                    time.sleep(0.05)
                if not future.done() or not future.result().success:
                    return False
            return True
        self.wait(localized, 900.0, 'localization')
        self.wait(lambda: self.panel is not None and 'panel_release' not in self.get_node_names(), 600.0,
                  'the panel on its stand')
        self.event('ready', 'localization active, panel released')
        self.detectors(set())
        self.configure_formation()

    def steps_done(self):
        self.wait(lambda: all(s.done() for s in self.steps.values()), 7200.0, 'the action result')

    def do_approach(self):
        self.navigation(True)
        self.detectors({f'/{ns}/{name}' for ns in ROBOTS for name in DETECTORS})
        goal = Approach.Goal(station=self.from_station)
        attempts = dict.fromkeys(ROBOTS, 1)
        retry_at = {}
        # Both goals are sent at once (#80).
        self.steps = {ns: Step(self, self.approach[ns], goal, ns) for ns in ROBOTS}
        finished = set()
        while len(finished) < len(ROBOTS):
            self.wait(lambda: any(s.done() for ns, s in self.steps.items()
                                  if ns not in finished and ns not in retry_at)
                      or any(self.now() >= t for t in retry_at.values()), 7200.0, 'the approach')
            for ns, at in list(retry_at.items()):
                if self.now() >= at:
                    del retry_at[ns]
                    self.steps[ns] = Step(self, self.approach[ns], goal, ns)
            for ns, step in list(self.steps.items()):
                if ns in finished or ns in retry_at or not step.done():
                    continue
                step.report = f'approach_{ns}_{attempts[ns]}'
                self.save_report(step)
                if step.succeeded():
                    finished.add(ns)
                    report = json.loads(step.result.report)
                    self.slot_errors[ns] = (report.get('slot_error_true'), {
                        'position_cm': round(step.result.slot_error_cm, 2),
                        'yaw_deg': round(step.result.slot_error_deg, 2)})
                    self.event('result', f'{ns}: in the slot, perceived error '
                               f'{step.result.slot_error_cm:.2f} cm '
                               f'{step.result.slot_error_deg:.2f} deg')
                    continue
                self.check_cancelled(step)
                if attempts[ns] >= ATTEMPTS:
                    raise Failed(f'approach of {ns} failed twice: {step.message()}')
                attempts[ns] += 1
                self.event('retry', f'{ns}: approach failed ({step.message()}), trying again')
                retry_at[ns] = self.now() + RETRY_DELAY
        self.navigation(False)
        self.detectors(set())

    def run_step(self, client, goal, name, attempt=1):
        self.steps = {name: Step(self, client, goal, name)}
        step = self.steps[name]
        step.report = f'{name}_{attempt}'
        self.steps_done()
        self.save_report(step)
        self.check_cancelled(step)
        return step

    def check_cancelled(self, step):
        """The supervisor cancels only in SAFE_STOP: any other cancel is the user's."""
        if step.status == GoalStatus.STATUS_CANCELED:
            raise Failed('cancelled by user')

    def do_grasp(self):
        self.traffic_mode('carrying')
        for attempt in range(1, ATTEMPTS + 1):
            step = self.run_step(self.grasp, Grasp.Goal(station=self.from_station), 'grasp', attempt)
            if step.succeeded():
                self.event('result', f'holding, payload {[round(m, 3) for m in step.result.payload_mass]} kg')
                return
            holding = step.result is not None and step.result.holding
            if holding or self.broken:
                raise Failed(f'grasp failed: {step.message()}')
            if attempt == ATTEMPTS:
                raise Failed(f'grasp failed twice: {step.message()}')
            self.event('retry', f'grasp failed ({step.message()}), trying again')
            self.sleep(RETRY_DELAY)

    def do_transport(self):
        self.detectors({f'/{LEADER}/station_marker_detector'})
        self.formation(True)
        # The formation costmaps fill with the first scans.
        self.sleep(3.0)
        step = self.run_step(self.transport, Transport.Goal(from_station=self.from_station,
                                                            to_station=self.to_station),
                             'transport')
        if not step.succeeded():
            raise Failed(f'transport failed: {step.message()}')
        self.event('result', f'over the stand, perceived error '
                   f'{step.result.alignment_error_cm:.2f} cm '
                   f'{step.result.alignment_error_deg:.2f} deg')
        self.formation(False)
        self.detectors(set())

    def do_place(self):
        step = self.run_step(self.place, Place.Goal(station=self.to_station), 'place')
        if not step.succeeded():
            raise Failed(f'place failed: {step.message()}')
        self.placement_perceived = {
            'position_cm': round(step.result.placement_error_cm, 2),
            'yaw_deg': round(step.result.placement_error_deg, 2)}
        self.event('result', f'placed, perceived error {step.result.placement_error_cm:.2f} cm '
                   f'{step.result.placement_error_deg:.2f} deg')
        self.traffic_mode('single')

    def save_report(self, step, reason=''):
        """The step's result; reason: why the mission stopped in this step."""
        result = step.result
        if result is None:
            return
        out = {'success': result.success, 'message': result.message,
               'report': json.loads(result.report or '{}')}
        if reason:
            out.update(message=reason, server_message=result.message)
        with open(os.path.join(self.out, f'{step.report}.json'), 'w') as f:
            json.dump(out, f, indent=1)

    def safe_stop(self, reason):
        """Everything stops; a held panel stays in the grippers."""
        steps = self.steps
        if 'panel broken' in reason and not self.broken:
            # The server saw the break first; the monitor's reason is on its way.
            deadline = Deadline(self.now, 2.0)
            while not self.broken and not deadline.expired():
                time.sleep(0.05)
        reason = self.broken or reason
        self.reason = reason
        self.state = 'SAFE_STOP'
        self.event('state', reason)
        for step in steps.values():
            if step.handle is not None and step.handle.accepted and not step.done():
                step.handle.cancel_goal_async()
        for _ in range(10):
            for pub in self.stop_pubs:
                pub.publish(Twist())
            time.sleep(0.05)
        try:
            self.wait(lambda: all(s.done() for s in steps.values()), 120.0, 'the cancelled goals',
                      watch=False)
        except Failed as e:
            self.event('stop', str(e))
        for step in steps.values():
            if step.done() and not step.succeeded():
                self.save_report(step, reason)
        # Each part on its own: a failure in one does not leave the others running.
        for part in (self.restore_traffic, lambda: self.navigation(False),
                     lambda: self.formation(False), lambda: self.detectors(set())):
            try:
                part()
            except Exception as e:
                self.event('stop', f'{type(e).__name__}: {e}')
        self.event('stopped', reason)

    def restore_traffic(self):
        """Normal traffic rules again, unless the panel is still in a gripper."""
        if 'attached' in self.panel_state.values():
            self.event('stop', 'panel held: traffic mode stays carrying')
            return
        self.traffic_mode('single')
        self.event('stop', 'traffic mode single')

    # Verdict

    def watch_clearance(self):
        if self.started is None or len(self.truth) < len(ROBOTS):
            return
        gap = float(clearance(*((p.position.x, p.position.y, yaw_of(p.orientation))
                                for p in (self.truth[ns] for ns in ROBOTS))))
        self.min_clearance = gap if self.min_clearance is None else min(self.min_clearance, gap)

    def placement_true(self):
        if self.panel is None:
            return None
        p = self.panel
        return pose_error((p.position.x, p.position.y, yaw_of(p.orientation)),
                          self.config['stations'][self.to_station], symmetric=True)

    def peaks(self):
        """Peak |F_int| [N] and tilt [deg] since the panel was grasped, as the monitor saw them."""
        self.create_subscription(PanelMonitorState, '/panel_monitor/state',
                                 lambda m: setattr(self, 'monitor', m), 1)
        deadline = Deadline(self.now, 10.0)
        while self.monitor is None and not deadline.expired():
            time.sleep(0.02)
        m = self.monitor
        if m is None or m.peak_f_int == 0.0:
            return None, None
        return round(m.peak_f_int, 3), round(math.degrees(m.peak_tilt), 3)

    def verdict(self, wall):
        f_int, tilt = self.peaks()
        gap = None if self.min_clearance is None else round(self.min_clearance, 3)
        out = judge(self.state, self.slot_errors,
                    (self.placement_true(), self.placement_perceived), f_int, tilt, gap,
                    self.limits)
        total, real = self.elapsed(), time.time() - wall
        out.update(final_state=self.state, reason=self.reason,
                   simulated_s=round(total, 1), real_s=round(real, 1),
                   rtf=round(total / max(real, 1e-3), 3))
        # Written aside and renamed: a reader never sees a partial file.
        path = os.path.join(self.out, 'summary.json')
        with open(path + '.tmp', 'w') as f:
            json.dump(out, f, indent=1)
        os.replace(path + '.tmp', path)
        failed = f' (failed: {", ".join(out["failed"])})' if out['failed'] else ''
        skipped = (f' (not evaluated: {", ".join(out["not_evaluated"])})'
                   if out['not_evaluated'] else '')
        self.event('verdict', ('SUCCESS' if out['success'] else 'FAILURE') + failed + skipped)

    def run(self):
        wall = time.time()
        try:
            self.init()
            if not self.auto_start:
                self.event('ready', 'waiting for ~/start')
                self.wait(lambda: self.start_requested, 1e9, 'start')
            self.started = self.now()
            wall = time.time()
            for state, work in (('APPROACH', self.do_approach), ('GRASP', self.do_grasp),
                                ('TRANSPORT', self.do_transport), ('PLACE', self.do_place)):
                self.enter(state)
                work()
                if self.broken:
                    raise Failed(self.broken)
            self.enter('DONE')
            total = self.elapsed()
            self.event('done', f'mission completed in {total:.1f} s simulated, '
                       f'{time.time() - wall:.0f} s real, RTF {total / (time.time() - wall):.3f}')
        except Failed as e:
            self.safe_stop(str(e))
        except Exception as e:
            self.get_logger().error(traceback.format_exc())
            self.safe_stop(f'supervisor error: {type(e).__name__}: {e}')
        self.verdict(wall)


def main():
    rclpy.init()
    node = Supervisor()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        node.run()
        spinner.join()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
