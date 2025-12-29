# #!/usr/bin/env python3

# import zmq
# import json
# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import PoseStamped, TransformStamped
# from tf2_ros import TransformBroadcaster


# class ViveUltimateTrackerPublisher(Node):
#     def __init__(self):
#         super().__init__('vive_ultimate_tracker_publisher')

#         # Publisher
#         self.pose_pub = self.create_publisher(
#             PoseStamped,
#             '/vive_ultimate_tracker/pose',
#             10
#         )

#         # TF broadcaster
#         self.br = TransformBroadcaster(self)

#         # ZMQ Subscriber
#         ctx = zmq.Context()
#         self.socket = ctx.socket(zmq.SUB)

#         # Windows ZMQ Publisher IP
#         self.socket.connect("tcp://192.168.56.101:5555")
#         self.socket.setsockopt(zmq.SUBSCRIBE, b"")

#         self.get_logger().info("Connected to Windows ZMQ at tcp://192.168.56.101:5555")

#         # Timer @ 100 Hz
#         self.timer = self.create_timer(0.01, self.timer_callback)

#     def timer_callback(self):
#         try:
#             msg = self.socket.recv_json(flags=zmq.NOBLOCK)
#         except zmq.Again:
#             return

#         pos = msg["position"]
#         rot = msg["rotation"]

#         # PoseStamped
#         pose_msg = PoseStamped()
#         pose_msg.header.frame_id = "world"
#         pose_msg.header.stamp = self.get_clock().now().to_msg()

#         # pose_msg.pose.position.x = pos[0]
#         # pose_msg.pose.position.y = pos[1]
#         # pose_msg.pose.position.z = pos[2]

#         # pose_msg.pose.orientation.x = rot[0]
#         # pose_msg.pose.orientation.y = rot[1]
#         # pose_msg.pose.orientation.z = rot[2]
#         # pose_msg.pose.orientation.w = rot[3]

#         # Transfer the LHS to RHS
#         pose_msg.pose.position.x = -pos[1]
#         pose_msg.pose.position.y = -pos[0]
#         pose_msg.pose.position.z = -pos[2]

#         pose_msg.pose.orientation.x = -rot[1]
#         pose_msg.pose.orientation.y = -rot[0]
#         pose_msg.pose.orientation.z = -rot[2]
#         pose_msg.pose.orientation.w = rot[3]

#         self.pose_pub.publish(pose_msg)

#         # TF transform
#         t = TransformStamped()
#         t.header = pose_msg.header
#         t.child_frame_id = "vive_ultimate_tracker"

#         # t.transform.translation.x = pos[0]
#         # t.transform.translation.y = pos[1]
#         # t.transform.translation.z = pos[2]

#         # t.transform.rotation.x = rot[0]
#         # t.transform.rotation.y = rot[1]
#         # t.transform.rotation.z = rot[2]
#         # t.transform.rotation.w = rot[3]

#         # Transfer the LHS to RHS

#         t.transform.translation.x = -pos[1]
#         t.transform.translation.y = -pos[0]
#         t.transform.translation.z = -pos[2]

#         t.transform.rotation.x = -rot[1]
#         t.transform.rotation.y = -rot[0]
#         t.transform.rotation.z = -rot[2]
#         t.transform.rotation.w = rot[3]

#         self.br.sendTransform(t)


# def main(args=None):
#     rclpy.init(args=args)
#     node = ViveUltimateTrackerPublisher()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()


# if __name__ == '__main__':
#     main()

#!/usr/bin/env python3

import zmq
import json
import rclpy
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation as R


def slerp(q1, q2, alpha):
    """Quaternion slerp without SciPy, supports numpy arrays"""
    q1 = np.array(q1, dtype=float)
    q2 = np.array(q2, dtype=float)

    # Normalize
    q1 /= np.linalg.norm(q1)
    q2 /= np.linalg.norm(q2)

    # Dot product determines angle
    dot = np.dot(q1, q2)

    # Avoid long path
    if dot < 0.0:
        q2 = -q2
        dot = -dot

    # If very close → linear interpolation
    if dot > 0.9995:
        q = q1 + alpha * (q2 - q1)
        return q / np.linalg.norm(q)

    # SLERP
    theta_0 = np.arccos(dot)
    theta = theta_0 * alpha

    q3 = q2 - q1 * dot
    q3 /= np.linalg.norm(q3)

    return q1 * np.cos(theta) + q3 * np.sin(theta)



class ViveUltimateTrackerPublisher(Node):
    def __init__(self):
        super().__init__('vive_ultimate_tracker_publisher')

        # ------------------------------
        # ROS PARAMS 
        # ------------------------------
        self.alpha = self.declare_parameter(
            "pose_smoothing_alpha", 0.25).value  # smoothing factor

        self.max_sudden_jump = self.declare_parameter(
            "max_position_jump", 0.50).value  # meters

        self.max_vel = self.declare_parameter(
            "max_pose_linear_velocity", 1.0).value  # m/s

        self.max_acc = self.declare_parameter(
            "max_pose_linear_acceleration", 3.0).value  # m/s^2

        self.ifSmoother = self.declare_parameter(
            "ifSmoother", True).value

        # ------------------------------
        # Publishers
        # ------------------------------
        self.pose_pub = self.create_publisher(PoseStamped,
                                              '/vive_ultimate_tracker/pose',
                                              10)

        self.br = TransformBroadcaster(self)

        ctx = zmq.Context()
        self.socket = ctx.socket(zmq.SUB)
        self.socket.connect("tcp://192.168.56.101:5555")
        self.socket.setsockopt(zmq.SUBSCRIBE, b"")
        self.get_logger().info("Connected to Windows ZMQ at tcp://192.168.56.101:5555")

        # state for smoothing & velocity limiting
        self.prev_pos = None
        self.prev_vel = np.zeros(3)
        self.prev_quat = None
        self.prev_time = None

        self.timer = self.create_timer(0.01, self.timer_callback)

    # ------------------------------------------------------
    # Utility: limit velocity & acceleration
    # ------------------------------------------------------
    def limit_motion(self, pos, dt):

        if self.prev_pos is None:
            # return pos
            jump = np.linalg.norm(pos - self.prev_pos)
            if jump > self.max_sudden_jump:
                self.get_logger().warn(
                    f"Outlier detected → using previous pose (jump = {jump:.3f} m)"
                )
                pos = self.prev_pos.copy()
                quat = self.prev_quat.copy()


        displacement = pos - self.prev_pos
        raw_vel = displacement / dt

        # Limit velocity
        vel_mag = np.linalg.norm(raw_vel)
        if vel_mag > self.max_vel:
            raw_vel = raw_vel / vel_mag * self.max_vel

        # Acceleration limiting
        acc = (raw_vel - self.prev_vel) / dt
        acc_mag = np.linalg.norm(acc)
        if acc_mag > self.max_acc:
            acc = acc / acc_mag * self.max_acc
            raw_vel = self.prev_vel + acc * dt

        # new limited position
        limited_pos = self.prev_pos + raw_vel * dt

        self.prev_vel = raw_vel
        return limited_pos

    # ------------------------------------------------------
    # Main callback
    # ------------------------------------------------------
    def timer_callback(self):
        try:
            msg = self.socket.recv_json(flags=zmq.NOBLOCK)
        except zmq.Again:
            return

        pos_lhs = np.array(msg["position"])
        rot_lhs = np.array(msg["rotation"])

        # LHS → RHS conversion
        pos = np.array([-pos_lhs[1], -pos_lhs[0], -pos_lhs[2]])
        quat = np.array([-rot_lhs[1], -rot_lhs[0], -rot_lhs[2], rot_lhs[3]])

        now = self.get_clock().now()
        t = now.to_msg()

        # -------------------------
        # Safety Check: sudden jump
        # -------------------------
        if self.prev_pos is not None:
            if np.linalg.norm(pos - self.prev_pos) > self.max_sudden_jump:
                self.get_logger().warn("Outlier detected → Discarded pose")
                return

        # -------------------------
        # Smoothing
        # -------------------------
        if self.ifSmoother and self.prev_pos is not None:
            pos = self.alpha * pos + (1 - self.alpha) * self.prev_pos
            quat = slerp(self.prev_quat, quat, self.alpha)

        # -------------------------
        # Velocity/Acceleration limit
        # -------------------------
        # if self.prev_time is not None:
        #     dt = (now - self.prev_time).nanoseconds / 1e9
        #     if dt > 0:
        #         pos = self.limit_motion(pos, dt)

        self.prev_pos = pos
        self.prev_quat = quat
        self.prev_time = now

        # -------------------------
        # Publish PoseStamped
        # -------------------------
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = "world"
        pose_msg.header.stamp = t
        pose_msg.pose.position.x, pose_msg.pose.position.y, pose_msg.pose.position.z = pos
        pose_msg.pose.orientation.x, pose_msg.pose.orientation.y, pose_msg.pose.orientation.z, pose_msg.pose.orientation.w = quat
        self.pose_pub.publish(pose_msg)

        # -------------------------
        # Publish TF
        # -------------------------
        tf_msg = TransformStamped()
        tf_msg.header = pose_msg.header
        tf_msg.child_frame_id = "vive_ultimate_tracker"
        tf_msg.transform.translation.x = pos[0]
        tf_msg.transform.translation.y = pos[1]
        tf_msg.transform.translation.z = pos[2]
        tf_msg.transform.rotation.x = quat[0]
        tf_msg.transform.rotation.y = quat[1]
        tf_msg.transform.rotation.z = quat[2]
        tf_msg.transform.rotation.w = quat[3]
        self.br.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ViveUltimateTrackerPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
