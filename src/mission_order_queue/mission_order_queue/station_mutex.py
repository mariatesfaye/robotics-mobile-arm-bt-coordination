"""FIFO station access for the second-mobile extension."""

from __future__ import annotations

from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from mission_interfaces.srv import SetStationBusy


class StationMutex(Node):
    def __init__(self) -> None:
        super().__init__('station_mutex')
        self._holder = ''
        self._wait: deque[str] = deque()
        self.create_service(SetStationBusy, 'set_station_busy', self._set)
        self._pub_busy = self.create_publisher(Bool, 'station_busy', 10)
        self._pub_holder = self.create_publisher(String, 'station_holder', 10)
        self.create_timer(0.2, self._tick)
        self.get_logger().info('Station mutex ready')

    def _tick(self) -> None:
        self._pub_busy.publish(Bool(data=bool(self._holder)))
        self._pub_holder.publish(String(data=self._holder))

    def _set(self, req: SetStationBusy.Request, res: SetStationBusy.Response):
        if req.busy:
            if not self._holder or self._holder == req.robot_id:
                self._holder = req.robot_id
                res.granted = True
            else:
                if req.robot_id not in self._wait:
                    self._wait.append(req.robot_id)
                res.granted = False
        else:
            if req.robot_id in self._wait:
                self._wait.remove(req.robot_id)
            if self._holder == req.robot_id:
                self._holder = self._wait.popleft() if self._wait else ''
            res.granted = True
        res.holder = self._holder
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StationMutex()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
