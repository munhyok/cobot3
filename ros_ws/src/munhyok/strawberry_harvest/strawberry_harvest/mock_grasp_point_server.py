"""Mock /vision/get_grasp_point (strawberry_msgs/srv/GetGraspPoint) server for Isaac Sim testing.

Returns configurable dummy m0609_base grasp points (x, y, z in m) so munhyok's harvest pipeline
can be tested end-to-end before Hoteasik's live perception server is connected.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from strawberry_msgs.srv import GetGraspPoint


class MockGraspPointServer(Node):
    def __init__(self) -> None:
        super().__init__("mock_grasp_point_server")

        self.declare_parameter("frame_id", "m0609_base")
        self.declare_parameter("dummy_points_xyz", [0.46, 0.00, 0.36])
        self.declare_parameter("dummy_berry_ids", ["berry_dummy_01"])
        self.declare_parameter("dummy_ripeness_scores", [0.95])
        self.declare_parameter("dummy_confidences", [0.92])
        self.declare_parameter("dummy_sigma_mm", [1.2])

        self.create_service(GetGraspPoint, "/vision/get_grasp_point", self._handle_request)
        self.get_logger().info("mock_grasp_point_server ready (service=/vision/get_grasp_point)")

    def _handle_request(
        self, request: GetGraspPoint.Request, response: GetGraspPoint.Response
    ) -> GetGraspPoint.Response:
        if not request.scan_trigger:
            response.success = False
            response.message = "NO_TARGET"
            return response

        frame_id = str(self.get_parameter("frame_id").value)
        flat_xyz = list(self.get_parameter("dummy_points_xyz").value)
        berry_ids = list(self.get_parameter("dummy_berry_ids").value)
        ripeness = list(self.get_parameter("dummy_ripeness_scores").value)
        confidences = list(self.get_parameter("dummy_confidences").value)
        sigmas = list(self.get_parameter("dummy_sigma_mm").value)

        n_pts = len(flat_xyz) // 3
        stamp = self.get_clock().now().to_msg()

        items = []
        for i in range(n_pts):
            rip = float(ripeness[i]) if i < len(ripeness) else 0.95
            if rip < float(request.min_ripeness):
                continue
            pt = PointStamped()
            pt.header.stamp = stamp
            pt.header.frame_id = frame_id
            pt.point.x = float(flat_xyz[3 * i + 0])
            pt.point.y = float(flat_xyz[3 * i + 1])
            pt.point.z = float(flat_xyz[3 * i + 2])

            bid = str(berry_ids[i]) if i < len(berry_ids) else f"berry_dummy_{i+1:02d}"
            conf = float(confidences[i]) if i < len(confidences) else 0.90
            sig = float(sigmas[i]) if i < len(sigmas) else 1.0
            items.append((conf, pt, rip, bid, sig))

        if not items:
            response.success = False
            response.message = "NO_TARGET"
            return response

        # Spec: sorted by confidence descending, all arrays equal length
        items.sort(key=lambda x: x[0], reverse=True)
        response.success = True
        response.message = "OK"
        response.grasp_points = [x[1] for x in items]
        response.ripeness_scores = [x[2] for x in items]
        response.berry_ids = [x[3] for x in items]
        response.confidences = [x[0] for x in items]
        response.sigma_mm = [x[4] for x in items]

        self.get_logger().info(
            f"[MockGraspPoint] Returning {len(items)} target(s): "
            + ", ".join(
                f"{b}@({p.point.x:.3f},{p.point.y:.3f},{p.point.z:.3f})"
                for b, p in zip(response.berry_ids, response.grasp_points)
            )
        )
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockGraspPointServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
