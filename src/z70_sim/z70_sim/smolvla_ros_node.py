"""Live async ROS 2 SmolVLA policy runner publishing smooth multi-step ActionChunks.

Runs SmolVLA inference asynchronously in a worker subprocess (~6 Hz on M5 Pro MPS) and
publishes bounded 5-step ActionChunks onto /z70/action_chunk so L0 ChunkMux executes
smooth continuous motion at 10 Hz without waiting for verification between steps.

Use --shadow to log predicted chunks against live camera topics without actuating.
"""
import argparse
import math
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from z70_interfaces.msg import ActionChunk, ActionStep, ArmEstimate, RobotState

from z70_sim.policy import CameraSlot, EmbodimentObs, SmolVlaSubprocessAdapter


class SmolVlaRosNode(Node):
    def __init__(self, *, model: str, task: str, shadow: bool = True, rate_hz: float = 5.0, lease_id: str = 'smolvla-live'):
        super().__init__('z70_smolvla_policy')
        self.shadow = bool(shadow)
        self.lease_id = lease_id
        self._lock = threading.Lock()
        self._frames: dict[str, tuple[bytes, float]] = {}
        self._arm_deg: dict[str, float] = {'m3': 150.0, 'm4': 45.0, 'm5': 0.0, 'm6': 90.0}
        self._arm_state = 'IN_ROBOT'
        self._robot_state: dict = {}

        self.adapter = SmolVlaSubprocessAdapter(task, model=model, lease_id=lease_id, priority=2, steps_per_chunk=5)
        self.get_logger().info(f'SmolVLA ready ({self.adapter.ready_info}), shadow={self.shadow}, task={task!r}')

        self.pub_chunk = self.create_publisher(ActionChunk, '/z70/action_chunk', 10)
        self.create_subscription(CompressedImage, '/camera/front/image_raw/compressed', lambda m: self._on_img('front', m), 2)
        self.create_subscription(CompressedImage, '/camera/gripper/image_raw/compressed', lambda m: self._on_img('gripper', m), 2)
        self.create_subscription(ArmEstimate, '/z70/arm_estimate', self._on_arm, 5)
        self.create_subscription(RobotState, '/z70/state', self._on_state, 5)

        self._stop = threading.Event()
        self._period = 1.0 / max(0.5, float(rate_hz))
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()

    def _on_img(self, lens: str, msg: CompressedImage) -> None:
        with self._lock:
            self._frames[lens] = (bytes(msg.data), time.time())

    def _on_arm(self, msg: ArmEstimate) -> None:
        with self._lock:
            self._arm_state = 'WORKING_POS' if msg.state != 0 else 'IN_ROBOT'
            if len(msg.joints_rad) >= 5:
                self._arm_deg['m3'] = math.degrees(msg.joints_rad[2])
                self._arm_deg['m4'] = math.degrees(msg.joints_rad[3])
                self._arm_deg['m5'] = math.degrees(msg.joints_rad[4])

    def _on_state(self, msg: RobotState) -> None:
        with self._lock:
            self._robot_state = {'connected': bool(msg.connected), 'battery': float(msg.battery_fraction)}

    def _loop(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            t0 = time.monotonic()
            now = time.time()
            with self._lock:
                frames = dict(self._frames)
                arm_deg = dict(self._arm_deg)
                arm_state = self._arm_state
                rstate = dict(self._robot_state)

            if not frames:
                self._stop.wait(0.1)
                continue

            slots = {}
            for lens in ('front', 'gripper'):
                if lens in frames:
                    jpg, ts = frames[lens]
                    age = max(0.0, now - ts)
                    mode = 'live' if age < 1.0 else 'held'
                    slots[lens] = CameraSlot(lens=lens, mode=mode, jpeg=jpg, age_s=age,
                                             usable_for=('context', 'servo') if mode == 'live' else ('context',))
                else:
                    slots[lens] = CameraSlot(lens=lens, mode='missing', jpeg=None, age_s=float('inf'), usable_for=())

            obs = EmbodimentObs(t_obs_s=now, front=slots['front'], gripper=slots['gripper'],
                                robot_state=rstate, arm_state=arm_state, joints_deg_est=arm_deg)
            chunk = self.adapter.act(obs)
            if chunk is not None:
                if self.shadow:
                    s0 = chunk.steps[0]
                    self.get_logger().info(
                        f'[SHADOW {self.adapter.last_inference_ms:.0f}ms] '
                        f'base=({s0.v_x:+.2f},{s0.omega_z:+.2f}) arm={list(s0.arm_steps)} grip={s0.gripper}'
                    )
                else:
                    msg = ActionChunk(policy_id=chunk.policy_id, lease_id=chunk.lease_id,
                                      priority=chunk.priority, dt_s=chunk.dt_s)
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.t_obs.sec = chunk.t_obs.sec
                    msg.t_obs.nanosec = chunk.t_obs.nanosec
                    msg.steps = [
                        ActionStep(has_base=s.has_base, v_x=float(s.v_x), omega_z=float(s.omega_z),
                                   duration_ms=int(s.duration_ms), has_arm=s.has_arm,
                                   arm_steps=[int(v) for v in s.arm_steps], gripper=int(s.gripper))
                        for s in chunk.steps
                    ]
                    self.pub_chunk.publish(msg)

            self._stop.wait(max(0.0, self._period - (time.monotonic() - t0)))

    def destroy_node(self) -> bool:
        self._stop.set()
        self.adapter.close()
        return super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser(description='Live async ROS 2 SmolVLA ActionChunk runner')
    parser.add_argument('--model', required=True, help='Path or HF repo for SmolVLA checkpoint')
    parser.add_argument('--task', default='pick up the yellow dodecahedron')
    parser.add_argument('--live', action='store_true', help='Publish live chunks (default is shadow-only logging)')
    parser.add_argument('--rate-hz', type=float, default=5.0)
    args = parser.parse_args()

    rclpy.init()
    node = SmolVlaRosNode(model=args.model, task=args.task, shadow=not args.live, rate_hz=args.rate_hz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
