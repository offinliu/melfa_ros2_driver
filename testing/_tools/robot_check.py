"""ROS checks shared by the runtime stages: controllers, joint states, base pose, motion, GPIO.

Robots are dicts with name, model, namespace, prefix, parent_frame, xyz, rpy (see robots_from_cell
and robot). Every check returns (ok, detail) so a stage can record it with stage.result().
"""

import math
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from melfa_bringup.robot_config import get_model, load_cell


def robot(model, namespace='', prefix='', parent_frame='world', xyz=(0, 0, 0), rpy=(0, 0, 0), name=None):
    info = get_model(model)
    return {'name': name or namespace or model, 'model': model, 'namespace': namespace.strip('/'),
            'prefix': prefix, 'parent_frame': parent_frame, 'xyz': list(xyz), 'rpy': list(rpy),
            'joints': [prefix + j for j in info['joints']], 'scara': info['scara']}


def robots_from_cell(path):
    cell = load_cell(path)
    return [robot(r['model'], r['namespace'], r['prefix'], cell['world_frame'],
                  r['pose']['xyz'], r['pose']['rpy'], r['name']) for r in cell['robots']], cell


def _ns(r, name):
    return f"/{r['namespace']}/{name}" if r['namespace'] else f'/{name}'


def _rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [roll, pitch, yaw]


def _angle_diff(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class Checker:
    def __init__(self, robots):
        rclpy.init()
        self.node = Node('melfa_test_checker')
        self.robots = robots
        self.states = {}
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self.node)
        self.publishers = {}
        self.list_clients = {}
        for r in robots:
            self.node.create_subscription(JointState, _ns(r, 'joint_states'),
                                          lambda msg, n=r['name']: self.states.__setitem__(n, msg), 10)
            self.publishers[r['name']] = self.node.create_publisher(
                JointTrajectory, _ns(r, f"{r['model']}_controller/joint_trajectory"), 10)
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self):
        # Stop spinning before the node goes away, or the spin thread trips over it.
        self.executor.shutdown(timeout_sec=3.0)
        self.thread.join(timeout=3.0)
        self.node.destroy_node()
        rclpy.shutdown()

    # -- controllers -----------------------------------------------------------
    def controllers(self, r, expected, timeout):
        """expected: {controller name: 'active' | 'inactive'}; waits until all match."""
        # One client per robot for the checker's lifetime: destroying a client the executor
        # still holds raises "cannot use Destroyable" in the spin thread.
        if r['name'] not in self.list_clients:
            self.list_clients[r['name']] = self.node.create_client(
                ListControllers, _ns(r, 'controller_manager/list_controllers'))
        client = self.list_clients[r['name']]
        deadline = time.time() + timeout
        seen = {}
        while time.time() < deadline:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(ListControllers.Request())
                end = time.time() + 5
                while not future.done() and time.time() < end:
                    time.sleep(0.05)
                if future.done() and future.result() is not None:
                    seen = {c.name: c.state for c in future.result().controller}
                    if all(seen.get(n) == s for n, s in expected.items()):
                        return True, ', '.join(f'{n}={s}' for n, s in sorted(seen.items()))
            time.sleep(1.0)
        wrong = {n: seen.get(n, 'missing') for n, s in expected.items() if seen.get(n) != s}
        return False, f'after {timeout:.0f} s: {wrong}' if seen else f'no controller manager after {timeout:.0f} s'

    # -- joint states ----------------------------------------------------------
    def positions(self, r, timeout=5.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            msg = self.states.get(r['name'])
            if msg is not None and all(j in msg.name for j in r['joints']):
                return [msg.position[msg.name.index(j)] for j in r['joints']]
            time.sleep(0.1)
        return None

    def joint_states(self, r):
        msg = None
        deadline = time.time() + 5
        while msg is None and time.time() < deadline:
            msg = self.states.get(r['name'])
            time.sleep(0.1)
        if msg is None:
            return False, f"nothing on {_ns(r, 'joint_states')}"
        missing = [j for j in r['joints'] if j not in msg.name]
        if missing:
            return False, f'missing {missing}, got {list(msg.name)}'
        values = self.positions(r)
        if not all(math.isfinite(v) for v in values):
            return False, f'non-finite positions {values}'
        return True, f'{len(values)} joints, all finite'

    # -- TF --------------------------------------------------------------------
    def base_pose(self, r, pos_tol, ang_tol):
        base = f"{r['prefix']}{r['model']}_base"
        deadline = time.time() + 8
        while time.time() < deadline:
            try:
                t = self.tf.lookup_transform(r['parent_frame'], base, rclpy.time.Time())
                break
            except Exception:  # noqa: BLE001 - tf2 raises several types while waiting
                time.sleep(0.2)
        else:
            return False, f"no transform {r['parent_frame']} -> {base}"
        xyz = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
        rpy = _rpy(t.transform.rotation)
        dpos = max(abs(a - b) for a, b in zip(xyz, r['xyz']))
        dang = max(_angle_diff(a, b) for a, b in zip(rpy, r['rpy']))
        detail = f"xyz {[round(v, 4) for v in xyz]} rpy {[round(v, 4) for v in rpy]}"
        return dpos <= pos_tol and dang <= ang_tol, detail

    # -- motion ----------------------------------------------------------------
    def _send(self, r, target, move_time):
        pub = self.publishers[r['name']]
        deadline = time.time() + 5
        while pub.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.1)
        msg = JointTrajectory()
        msg.joint_names = r['joints']
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in target]
        point.time_from_start = Duration(sec=int(move_time), nanosec=int((move_time % 1) * 1e9))
        msg.points = [point]
        pub.publish(msg)

    def wait_settled(self, r, min_wait, timeout=30.0, window=1.0, threshold=1e-4):
        """Wait at least min_wait, then until the joints stop moving (or timeout).

        Simulated time can run slower than wall time (Gazebo with several robots), so a
        fixed wall-clock wait would read a trajectory before it has finished.
        """
        time.sleep(min_wait)
        deadline = time.time() + timeout
        previous = self.positions(r)
        while time.time() < deadline:
            time.sleep(window)
            now = self.positions(r)
            if previous and now and max(abs(a - b) for a, b in zip(now, previous)) < threshold:
                return
            previous = now

    def move(self, index, motion, revolute_step):
        """Command robot `index` a small step and back; every other robot must not move.

        Returns a list of (check name, ok, detail).
        """
        r = self.robots[index]
        results = []
        start = {o['name']: self.positions(o) for o in self.robots}
        if start[r['name']] is None:
            return [(f"{r['name']} moves", False, 'no joint states')]
        target = []
        for i, value in enumerate(start[r['name']]):
            prismatic = r['scara'] and i == 2
            step = motion['prismatic_step'] if prismatic else revolute_step
            sign = -1.0 if value > (0.05 if prismatic else 0.5) else 1.0
            target.append(value + sign * step)
        self._send(r, target, motion['move_time'])
        self.wait_settled(r, motion['move_time'] + motion['settle_time'])
        reached = self.positions(r)
        error = max(abs(a - b) for a, b in zip(reached, target)) if reached else float('inf')
        results.append((f"{r['name']} reaches commanded step", error <= motion['reached_tolerance'],
                        f'max error {error:.4f}'))
        for other in self.robots:
            if other is r:
                continue
            now = self.positions(other)
            drift = max(abs(a - b) for a, b in zip(now, start[other['name']])) if now else float('inf')
            results.append((f"{other['name']} stays still while {r['name']} moves",
                            drift <= motion['still_tolerance'], f'max drift {drift:.5f}'))
        self._send(r, start[r['name']], motion['move_time'])
        self.wait_settled(r, motion['move_time'] + motion['settle_time'])
        return results
