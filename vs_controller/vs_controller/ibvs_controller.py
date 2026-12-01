"""IBVS(Image-Based Visual Servoing) 제어 노드.

제어 법칙:  q_dot = -lambda * J^+ * (s - s*)
  s   : 현재 특징점,  s* : 목표 특징점
  J   : 이미지 자코비안(L) x 로봇 자코비안 을 합친 행렬

Sub: /vs/features        (std_msgs/Float64MultiArray)
     /joint_states       (sensor_msgs/JointState)
Pub: /vs/joint_velocity  (std_msgs/Float64MultiArray)  [q1_dot, q2_dot]
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class IBVSController(Node):
    def __init__(self):
        super().__init__('ibvs_controller')
        self.declare_parameter('gain', 0.5)
        self.declare_parameter('target_features', [0.0, 0.0])
        self.declare_parameter('control_rate', 30.0)

        self.gain = self.get_parameter('gain').value
        self.s_star = np.array(self.get_parameter('target_features').value, dtype=float)

        self.s = None   # 현재 특징점
        self.q = None   # 현재 관절각

        self.create_subscription(Float64MultiArray, '/vs/features', self.feature_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/vs/joint_velocity', 10)

        rate = self.get_parameter('control_rate').value
        self.create_timer(1.0 / rate, self.control_loop)

    def feature_cb(self, msg):
        self.s = np.array(msg.data, dtype=float)

    def joint_cb(self, msg):
        self.q = np.array(msg.position[:2], dtype=float)

    def compute_jacobian(self, s, q):
        # TODO: 이미지 자코비안 L(s, Z)과 2-link 로봇 자코비안 J_robot(q)를 합쳐서 반환
        return np.eye(len(s), 2)

    def control_loop(self):
        if self.s is None or self.q is None or self.s.size != self.s_star.size:
            return
        error = self.s - self.s_star
        J = self.compute_jacobian(self.s, self.q)
        q_dot = -self.gain * np.linalg.pinv(J) @ error

        out = Float64MultiArray()
        out.data = q_dot.tolist()
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = IBVSController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
