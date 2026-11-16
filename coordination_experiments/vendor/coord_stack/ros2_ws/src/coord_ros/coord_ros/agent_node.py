"""coord_agent: one car, one process (ARCHITECTURE.md §6, SCENARIO_SIM.md §B.1).

    ros2 run coord_ros coord_agent --ros-args -p car_id:=0 -p scenario:=intersection_4

Subscribes /carK/odom and /carK/inbox/{state,lock}; publishes /carK/cmd,
/carK/outbox/{state,lock} and /carK/diag. A MultiThreadedExecutor runs two mutually
exclusive callback groups: `comm` (odom and inbox) and `control` (the control timer).
The callbacks share an AgentRunner, which keeps the locked sections to a list swap.
"""

from __future__ import annotations

import math

import rclpy
from coord_msgs.msg import AgentDiag, CarState as CarStateMsg, DriveCmd, LockMsg as LockMsgMsg
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from coord_core.agent import Agent
from coord_core.config import load_params
from coord_core.messages import CarState
from coord_ros.bridge import (AgentRunner, carstate_from_ros, carstate_to_ros, lock_from_ros,
                              lock_to_ros, yaw_of_quat)
from fastsim.scenarios import load_scenario


def state_qos(tau_max: float) -> QoSProfile:
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST,
                      depth=1, lifespan=Duration(seconds=tau_max))


LOCK_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST, depth=10)


class CoordAgent(Node):
    def __init__(self):
        super().__init__("coord_agent")
        self.car_id = self.declare_parameter("car_id", 0).value
        scenario = self.declare_parameter("scenario", "intersection_4").value
        variant = self.declare_parameter("variant", "full").value
        params_file = self.declare_parameter("params_file", "").value
        cbf_backend = self.declare_parameter("cbf_backend", "").value
        k_lat = self.declare_parameter("k_lat", 1.5).value
        k_head = self.declare_parameter("k_head", 2.0).value

        overrides = {"cbf.backend": cbf_backend} if cbf_backend else None
        self.p = load_params(params_file or None, overrides=overrides)
        sc = load_scenario(scenario)
        spec = next(c for c in sc.cars if c.id == self.car_id)
        agent = Agent(self.car_id, spec.path, sc.regions, self.p, variant, spec.v_des)
        self.runner = AgentRunner(agent, sc.paths[spec.path], self.p, k_lat, k_head)

        comm, control = MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup()
        ns = f"/car{self.car_id}"
        sq = state_qos(self.p.network.tau_max)
        self.create_subscription(Odometry, f"{ns}/odom", self.on_odom, qos_profile_sensor_data,
                                 callback_group=comm)
        self.create_subscription(CarStateMsg, f"{ns}/inbox/state",
                                 lambda m: self.runner.push(carstate_from_ros(m)), sq,
                                 callback_group=comm)
        self.create_subscription(LockMsgMsg, f"{ns}/inbox/lock",
                                 lambda m: self.runner.push(lock_from_ros(m)), LOCK_QOS,
                                 callback_group=comm)
        self.pub_cmd = self.create_publisher(DriveCmd, f"{ns}/cmd", 1)
        self.pub_state = self.create_publisher(CarStateMsg, f"{ns}/outbox/state", sq)
        self.pub_lock = self.create_publisher(LockMsgMsg, f"{ns}/outbox/lock", LOCK_QOS)
        self.pub_diag = self.create_publisher(AgentDiag, f"{ns}/diag", 10)
        self.create_timer(self.p.dt, self.on_control, callback_group=control)
        self.get_logger().info(f"car {self.car_id} on path {spec.path}, variant {variant}, "
                               f"t_act={self.p.vehicle.t_act}s, drive={self.p.vehicle.drive}, "
                               f"cbf={self.p.cbf.backend}")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        self.runner.set_pose(m.pose.pose.position.x, m.pose.pose.position.y,
                             yaw_of_quat(q.x, q.y, q.z, q.w), m.twist.twist.linear.x,
                             stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def on_control(self) -> None:
        t = self.now()
        res = self.runner.tick(t)
        if res is None:
            return
        cmd, outbox, diag = res
        out = DriveCmd(stamp=t, accel=float(cmd.accel), speed=float(cmd.speed),
                       lateral_speed=float(cmd.lateral_speed), yaw_rate=float(cmd.yaw_rate),
                       steer=float(cmd.steer))
        self.pub_cmd.publish(out)
        for msg, _dst in outbox:
            if isinstance(msg, CarState):
                self.pub_state.publish(carstate_to_ros(msg, CarStateMsg()))
            else:
                self.pub_lock.publish(lock_to_ros(msg, LockMsgMsg()))
        regions = diag["lock"]["regions"]
        own = self.runner.last_own
        min_h = diag["min_h"]
        self.pub_diag.publish(AgentDiag(
            stamp=t, car_id=self.car_id,
            lock_state=next(iter(regions.values()))["state"] if regions else "NONE",
            fail_safe=bool(diag["lock"]["fail_safe"]), cbf_status=str(diag["cbf"]),
            min_h_belief=float(min_h) if math.isfinite(min_h) else 1e9,
            accel=float(cmd.accel), s=float(own.s), v=float(own.v)))


def main(args=None):
    rclpy.init(args=args)
    node = CoordAgent()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
