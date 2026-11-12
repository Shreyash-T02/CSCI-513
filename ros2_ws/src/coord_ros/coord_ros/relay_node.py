"""netem_relay: the "air" between cars (SCENARIO_SIM.md §B.1).

    ros2 run coord_ros netem_relay --ros-args -p car_ids:="[0,1,2,3]" \
        -p delay:=lognormal:0.04,0.12 -p loss:=ge:0.02,0.3 -p seed:=3

Subscribes every /carK/outbox/{state,lock}, pushes each message through the same
fastsim Channel the sweeps use (per-link delay, loss, reordering) and publishes it on the
receiver's /carJ/inbox/... when it is due. It only reads `to_id` to route; it never
inspects or changes message contents.

Hardware in the loop (`real_cars`): links to or from a real car pass straight through
with no added delay or loss, because those messages already crossed the real Wi-Fi. Only
ghost <-> ghost links (both on this machine) get the emulated delay, e.g. the measured
Wi-Fi trace, so no pair of cars talks over an unrealistically perfect link.
"""

from __future__ import annotations

import numpy as np
import rclpy
from coord_msgs.msg import CarState as CarStateMsg, LockMsg as LockMsgMsg
from rclpy.node import Node

from coord_core.config import load_params
from coord_core.messages import BROADCAST
from coord_ros.agent_node import LOCK_QOS, state_qos
from fastsim.channel import Channel, ConstDelay, NoLoss


class NetemRelay(Node):
    def __init__(self):
        super().__init__("netem_relay")
        ids = list(self.declare_parameter("car_ids", [0, 1, 2, 3]).value)
        delay = self.declare_parameter("delay", "const:0").value
        loss = self.declare_parameter("loss", "none").value
        seed = self.declare_parameter("seed", 0).value
        params_file = self.declare_parameter("params_file", "").value
        tick = self.declare_parameter("tick_s", 0.002).value
        real = {k for k in self.declare_parameter("real_cars", [-1]).value if k >= 0}

        sq = state_qos(load_params(params_file or None).network.tau_max)
        self.channel = Channel(np.random.default_rng(seed), ids, delay=delay, loss=loss)
        for (i, j) in self.channel.links:
            if i in real or j in real:              # already went over the real network
                self.channel.links[(i, j)] = (ConstDelay(0.0), NoLoss())
        self.pubs = {}
        for k in ids:
            self.create_subscription(CarStateMsg, f"/car{k}/outbox/state",
                                     lambda m, k=k: self.channel.send(m, k, BROADCAST, self.now()), sq)
            self.create_subscription(LockMsgMsg, f"/car{k}/outbox/lock",
                                     lambda m, k=k: self.channel.send(m, k, int(m.to_id), self.now()),
                                     LOCK_QOS)
            self.pubs[(k, CarStateMsg)] = self.create_publisher(CarStateMsg, f"/car{k}/inbox/state", sq)
            self.pubs[(k, LockMsgMsg)] = self.create_publisher(LockMsgMsg, f"/car{k}/inbox/lock",
                                                               LOCK_QOS)
        self.create_timer(tick, self.deliver)
        self.create_timer(5.0, self.report)
        self.get_logger().info(f"relaying {ids}: delay={delay} loss={loss} seed={seed}"
                               f"{f', pass-through for real cars {sorted(real)}' if real else ''}")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def deliver(self) -> None:
        for dst, msgs in self.channel.deliver(self.now()).items():
            for m in msgs:
                self.pubs[(dst, type(m))].publish(m)

    def report(self) -> None:
        st = self.channel.stats
        d = np.array(st.delays) if st.delays else np.zeros(1)
        self.get_logger().info(f"sent={st.sent} dropped={st.dropped} delivered={st.delivered} "
                               f"delay p50={np.percentile(d, 50)*1e3:.0f}ms "
                               f"p95={np.percentile(d, 95)*1e3:.0f}ms")


def main(args=None):
    rclpy.init(args=args)
    node = NetemRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
