"""Task 13: ROS-only validation of rar_mission_manager (in-process; fake Nav2 action server, supervisor, limiter, TF).

No Gazebo and no Nav2. Isolated on a private ROS domain with localhost discovery.
"""

import json
import os
import threading
import time

os.environ.setdefault('ROS_DOMAIN_ID', '211')
# the launches load this Fast DDS reply-writer profile (Task 6.2 service-reply race); the in-process test does too
os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'fastdds_service_reply.xml'))
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import pytest  # noqa: E402
import rclpy  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

from rar_sim_bringup.mission_manager_node import MissionManagerNode  # noqa: E402


class FakeWorld(Node):
    """Supervisor + limiter diagnostics at 20 Hz, TF at 30 Hz, and a scripted navigate_to_pose server."""

    def __init__(self, script):
        super().__init__('fake_world')
        self.sup_state, self.lim_state, self.amcl_alive, self.sup_alive = 'NORMAL', 'OK', True, True
        self.script = list(script)              # per goal: ('abort'|'succeed'|'hang', seconds[, error_code])
        self.goals, self.concurrent_max, self.active, self.cancels = 0, 0, 0, 0
        self.lock = threading.Lock()
        self.sup_pub = self.create_publisher(DiagnosticArray, '/rar_supervisor/diagnostics', 10)
        self.lim_pub = self.create_publisher(DiagnosticArray, '/rar_limiter/diagnostics', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/rar_mission/goal', 10)
        self.cancel_pub = self.create_publisher(Empty, '/rar_mission/cancel', 10)
        self.status = []
        self.create_subscription(DiagnosticArray, '/rar_mission/status', self._status, 10)
        self.tfb = TransformBroadcaster(self)
        self.create_timer(0.05, self._diag)
        self.create_timer(0.033, self._tf)
        cb = ReentrantCallbackGroup()
        self.server = ActionServer(self, NavigateToPose, 'navigate_to_pose', self._execute, callback_group=cb,
                                   goal_callback=lambda g: GoalResponse.ACCEPT,
                                   cancel_callback=self._cancel_cb)

    def _cancel_cb(self, _req):
        self.cancels += 1
        return CancelResponse.ACCEPT

    def _status(self, arr):
        kv = {x.key: x.value for x in arr.status[0].values}
        self.status.append(kv)

    def state(self):
        return self.status[-1].get('state') if self.status else None

    def _diag(self):
        now = time.monotonic()
        if self.sup_alive:
            a = DiagnosticArray()
            stamp = self.get_clock().now().nanoseconds * 1e-9     # same time base as the TF stamps below
            a.status.append(DiagnosticStatus(name='rar_supervisor: decision', values=[
                KeyValue(key='state', value=self.sup_state), KeyValue(key='decision_wall_s', value='%.4f' % now),
                KeyValue(key='monitor_stamp_s', value='%.4f' % stamp)]))
            self.sup_pub.publish(a)
        b = DiagnosticArray()
        b.status.append(DiagnosticStatus(name='rar_limiter: status', values=[
            KeyValue(key='envelope_reason', value=self.lim_state), KeyValue(key='wall_s', value='%.4f' % now)]))
        self.lim_pub.publish(b)

    def _tf(self):
        stamp = self.get_clock().now().to_msg()
        out = []
        for parent, child, alive in (('map', 'odom', self.amcl_alive), ('odom', 'base_footprint', True)):
            if not alive:
                continue
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
            t.transform.rotation.w = 1.0
            out.append(t)
        self.tfb.sendTransform(out)

    def _execute(self, handle):
        with self.lock:
            self.goals += 1
            self.active += 1
            self.concurrent_max = max(self.concurrent_max, self.active)
            item = self.script.pop(0) if self.script else ('succeed', 0.5)
            kind, dur = item[0], item[1]
            code = item[2] if len(item) > 2 else 0
        end = time.monotonic() + dur
        try:
            while time.monotonic() < end or kind == 'hang':
                if handle.is_cancel_requested:
                    handle.canceled()
                    return NavigateToPose.Result()
                time.sleep(0.02)
            res = NavigateToPose.Result()
            if kind == 'abort':
                res.error_code, res.error_msg = code, 'fake abort %d' % code
                handle.abort()
            else:
                handle.succeed()
            return res
        finally:
            with self.lock:
                self.active -= 1

    def send_mission(self):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.orientation.w = 1.0, 1.0
        self.goal_pub.publish(p)


@pytest.fixture
def system(tmp_path, request):
    rclpy.init()
    params = dict(getattr(request, 'param', {}))
    log = str(tmp_path / 'events.jsonl')
    from rclpy.parameter import Parameter
    overrides = [Parameter('event_log_path', value=log), Parameter('min_resubmit_interval_s', value=1.0),
                 Parameter('ready_settle_s', value=0.3)] + [Parameter(k, value=v) for k, v in params.items()]
    script = request.node.get_closest_marker('script').args[0]
    world = FakeWorld(script)
    mgr = MissionManagerNode(parameter_overrides=overrides)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(world)
    ex.add_node(mgr)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    yield world, mgr, log
    ex.shutdown()
    world.destroy_node()
    mgr.destroy_node()
    rclpy.try_shutdown()


def wait(pred, timeout=15.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.05)
    return False


# Scripted aborts that must happen *after* the test switches the fake supervisor to STOP use a 4 s margin: the test
# observes ACTIVE through the 10 Hz status topic, which can lag under full-suite load (Task 14 fixture race).
def start(world):
    assert wait(lambda: world.state() == 'IDLE')
    assert wait(lambda: (world.send_mission() or True) and world.state() not in (None, 'IDLE'), 10)


@pytest.mark.script([('succeed', 1.0)])
def test_node_normal_mission(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'SUCCEEDED')
    assert world.goals == 1 and world.concurrent_max == 1
    assert world.status[-1]['attempts'] == '1'


@pytest.mark.script([('abort', 4.0), ('succeed', 1.0)])
def test_node_safety_abort_then_resubmission_after_recovery(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.sup_state, world.amcl_alive = 'STOP_REQUIRED', False         # LiDAR lost: STOP, AMCL silent
    assert wait(lambda: world.state() == 'WAITING')
    time.sleep(2.0)
    assert world.goals == 1                                             # no resubmission during the fault
    assert 'SUPERVISOR_NOT_NORMAL' in world.status[-1]['wait_reasons']
    world.sup_state = 'NORMAL'                                          # contradictory: AMCL still silent
    time.sleep(1.5)
    assert world.goals == 1
    world.amcl_alive = True
    assert wait(lambda: world.state() == 'SUCCEEDED')
    assert world.goals == 2 and world.concurrent_max == 1
    log_rows = [json.loads(x) for x in open(log)]
    assert [r['new'] for r in log_rows][-1] == 'SUCCEEDED'
    assert any('(safety: immediate' in r['reason'] for r in log_rows)


@pytest.mark.script([('abort', 1.0)])
def test_node_unrelated_abort_fails_without_retry(system):
    world, mgr, log = system
    start(world)
    ok = wait(lambda: world.state() == 'FAILED')
    assert ok, (world.status[-1], [t.__dict__ for t in mgr.mgr.transitions], world.goals)
    assert world.status[-1]['reason'] == 'NAV_ABORT_UNRELATED' and world.goals == 1


@pytest.mark.parametrize('system', [{'max_interruption_s': 2.0}], indirect=True)
@pytest.mark.script([('abort', 4.0)])
def test_node_permanent_fault(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.sup_state = 'STOP_REQUIRED'
    ok = wait(lambda: world.state() == 'FAILED')
    assert ok, world.status[-1]
    assert world.status[-1]['reason'] == 'PERMANENT_FAULT' and world.goals == 1


@pytest.mark.script([('hang', 0)])
def test_node_operator_cancel(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.cancel_pub.publish(Empty())
    assert wait(lambda: world.state() == 'CANCELED')
    assert world.cancels == 1 and world.goals == 1


@pytest.mark.script([('abort', 4.0), ('succeed', 1.0)])
def test_node_supervisor_loss_blocks_resubmission(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.sup_state = 'STOP_REQUIRED'
    assert wait(lambda: world.state() == 'WAITING')
    world.sup_alive = False
    time.sleep(2.5)
    assert world.goals == 1 and 'SUPERVISOR_STALE' in world.status[-1]['wait_reasons']


@pytest.mark.parametrize('system', [{'policy': 'generic', 'max_attempts': 3}], indirect=True)
@pytest.mark.script([('abort', 4.0), ('abort', 0.5), ('abort', 0.5)])
def test_node_generic_retry_budget(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.sup_state = 'STOP_REQUIRED'
    assert wait(lambda: world.state() == 'FAILED', 20)
    assert world.status[-1]['reason'] == 'RETRY_BUDGET_EXHAUSTED'
    assert world.goals == 3 and world.concurrent_max == 1



@pytest.mark.script([('abort', 9.0, 105), ('succeed', 1.0)])
def test_node_delayed_progress_abort_after_safety_hold_is_restored(system):
    """Supervisor holds the robot, returns to NORMAL, and Nav2 aborts ~5 s later with FAILED_TO_MAKE_PROGRESS."""
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.sup_state = 'STOP_REQUIRED'
    time.sleep(2.0)
    world.sup_state = 'NORMAL'
    assert wait(lambda: world.state() == 'SUCCEEDED', 20)
    assert world.goals == 2
    att = json.loads(world.status[-1]['attempt_log'])
    assert att[0][1] == 'aborted' and att[0][2] == 'safety' and att[0][5].startswith('delayed:progress_code_105')
    assert att[0][6] == 105 and att[0][8] >= 1
    assert world.status[-1]['clock_mode'] == 'sampled' and world.status[-1]['attribution'] == 'causal'


@pytest.mark.script([('abort', 9.0, 206)])
def test_node_planner_failure_after_safety_hold_is_not_retried(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.sup_state = 'STOP_REQUIRED'
    time.sleep(2.0)
    world.sup_state = 'NORMAL'
    assert wait(lambda: world.state() == 'FAILED', 20)
    assert world.status[-1]['reason'] == 'NAV_ABORT_UNRELATED' and world.goals == 1
    att = json.loads(world.status[-1]['attempt_log'])
    assert att[0][5].startswith('unrelated:code_206') and att[0][6] == 206
    rows = [json.loads(x) for x in open(log)]
    assert rows[-1]['last_attempt']['error_code'] == 206


@pytest.mark.parametrize('system', [{'attribution': 'window'}], indirect=True)
@pytest.mark.script([('abort', 9.0, 105)])
def test_node_window_reference_reproduces_task13_behaviour(system):
    world, mgr, log = system
    start(world)
    assert wait(lambda: world.state() == 'ACTIVE')
    world.sup_state = 'STOP_REQUIRED'
    time.sleep(2.0)
    world.sup_state = 'NORMAL'
    assert wait(lambda: world.state() == 'FAILED', 20)
    assert world.goals == 1
