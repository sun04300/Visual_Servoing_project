#!/usr/bin/env python3
"""ArUco 마커 인식 + 추종 (Visual Servoing) 단일 노드.

기존 패키지 수정/빌드 없이 실행:
    source ~/ros2_ws/install/setup.bash
    python3 marker_follow.py

입력  카메라 영상/CameraInfo (RealSense 기본 토픽), robot_state (twolink_msgs/XYpos)
출력  des_value (twolink_msgs/CMD : q1des, q2des [rad])
      /marker_follow/image    인식 결과 영상
      /marker_follow/markers  RViz 시각화 (MarkerArray)
      /marker_follow/error    오차 (x=중앙 좌우각 deg, y=거리오차 m, z=평행오차 deg)

처리 흐름
  1) ArUco 검출 + solvePnP(IPPE_SQUARE) 로 카메라 기준 마커 3D 포즈
  2) 영상 촬영 시각의 관절각으로 정기구학 -> base_link 기준 마커 포즈, 필터링
  3) 역기구학: 영상 중앙 정렬은 닫힌 해, 거리/평행은 남은 1자유도에서 최적 절충
  4) 속도/가속도 제한된 부드러운 관절 명령 -> des_value
"""
from collections import deque
import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Vector3Stamped
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray
from twolink_msgs.msg import CMD, XYpos


# ======================================================================
# 수학 유틸
# ======================================================================
def wrap(a):
    """각도를 [-pi, pi) 로."""
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def rot_z(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_to_quat(R):
    """회전행렬 -> (x, y, z, w)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s,
                (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s,
                (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s,
            0.25 * s, (R[1, 0] - R[0, 1]) / s)


# camera_link -> camera_optical_frame (URDF rpy = -pi/2, 0, -pi/2)
# optical 축: z = link2 앞(+x), x = 오른쪽(-y), y = 아래(-z)
R_LINK_OPT = np.array([[0.0, 0.0, 1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, -1.0, 0.0]])


# ======================================================================
# 기구학 / 역기구학
# ======================================================================
class TwoLinkCamera:
    """두 관절 모두 +Z 축 회전 -> 카메라는 수평면 위 (x, y, 방향 th=q1+q2) 만 바꿀 수 있다."""

    def __init__(self, l1, h, cam_x, cam_y, q1_lim, q2_lim):
        self.l1 = l1            # joint1 -> joint2 (도면 143 mm)
        self.h = h              # 카메라 높이 (base 기준)
        self.cam_x = cam_x      # joint2 축 -> 카메라 렌즈 (link2 앞 방향)
        self.cam_y = cam_y      # 카메라 좌우 오프셋
        self.q1_lim = q1_lim
        self.q2_lim = q2_lim

    def camera_pose(self, q1, q2):
        """정기구학: base_link 기준 카메라(optical) 위치 p, 회전 R."""
        th = q1 + q2
        c, s = math.cos(th), math.sin(th)
        p = np.array([self.l1 * math.cos(q1) + c * self.cam_x - s * self.cam_y,
                      self.l1 * math.sin(q1) + s * self.cam_x + c * self.cam_y,
                      self.h])
        return p, rot_z(th) @ R_LINK_OPT

    def solve(self, m_xy, facing, q_ref, d, w_dist, w_par, w_reg, window, n=481):
        """역기구학.

        q1 이 정해지면 joint2 위치 j2 가 정해진다. v = 마커 - j2 (길이 r, 방향 a).
        마커가 영상 중앙(카메라 좌우 성분 0)에 오려면
            th = a - asin(cam_y / r)          (닫힌 해),  q2 = th - q1
            거리 = sqrt(r^2 - cam_y^2) - cam_x
        남은 자유도 q1 은 비용 J 를 최소화하도록 1차원 탐색:
            J = w_dist (거리 - d)^2 + w_par (th - facing)^2 + w_reg (q1 - q1_현재)^2
        (2자유도라 거리와 평행을 동시에 완벽히 맞출 수 없는 위치에서는 가중치로 절충)
        """
        lo = max(self.q1_lim[0], q_ref[0] - window)
        hi = min(self.q1_lim[1], q_ref[0] + window)
        if hi <= lo:
            return None
        q1 = np.linspace(lo, hi, n)
        vx = m_xy[0] - self.l1 * np.cos(q1)
        vy = m_xy[1] - self.l1 * np.sin(q1)
        r = np.hypot(vx, vy)
        b = self.cam_y
        with np.errstate(invalid='ignore', divide='ignore'):
            th = np.arctan2(vy, vx) - np.arcsin(np.clip(b / r, -1.0, 1.0))
            dist = np.sqrt(np.maximum(r * r - b * b, 0.0)) - self.cam_x
        q2 = q_ref[1] + wrap(th - q1 - q_ref[1])          # 현재 q2 와 가까운 동치각
        cost = w_dist * (dist - d) ** 2 + w_reg * (q1 - q_ref[0]) ** 2
        if facing is not None:
            cost = cost + w_par * wrap(th - facing) ** 2
        bad = (r <= abs(b) + 1e-6) | (dist < 0.05) | (q2 < self.q2_lim[0]) | (q2 > self.q2_lim[1])
        cost = np.where(bad, np.inf, cost)
        if not np.any(np.isfinite(cost)):
            return None
        i = int(np.argmin(cost))
        par = 0.0 if facing is None else float(wrap(th[i] - facing))
        return float(q1[i]), float(q2[i]), par


# ======================================================================
# ROS 노드
# ======================================================================
class MarkerFollow(Node):
    def __init__(self):
        super().__init__('marker_follow')
        p = lambda name, val: self.declare_parameter(name, val).value  # noqa: E731

        # ---- 카메라 / 마커
        image_topic = p('image_topic', '/camera/camera/color/image_raw')
        info_topic = p('camera_info_topic', '/camera/camera/color/camera_info')
        self.marker_length = p('marker_length', 0.06)     # 검은 테두리 한 변 [m] - 실측!
        self.marker_id = p('marker_id', -1)                # -1: 보이는 것 중 가장 큰 마커
        self.max_reproj = p('max_reprojection_error', 3.0)
        dict_name = p('dictionary', 'DICT_4X4_50')

        # ---- 로봇 기하 (twolinkbot.urdf.xacro 와 같게)
        self.kin = TwoLinkCamera(
            l1=p('link1_length', 0.143),
            h=p('camera_height', 0.128 + 0.052 + 0.03),
            cam_x=p('cam_offset_x', 0.10),                 # joint2 -> 렌즈, 실측해서 수정
            cam_y=p('cam_offset_y', 0.0),
            q1_lim=(p('q1_min', -2.6), p('q1_max', 2.6)),
            q2_lim=(p('q2_min', -2.6), p('q2_max', 2.6)))

        # ---- 목표 / 역기구학 가중치
        self.target_distance = p('target_distance', 0.30)
        self.w_dist = 1.0 / p('dist_tolerance', 0.02) ** 2
        self.w_par = 1.0 / math.radians(p('parallel_tolerance_deg', 8.0)) ** 2
        self.w_reg = 1.0 / p('motion_tolerance', 0.6) ** 2
        self.window = p('search_window', 1.2)

        # ---- 필터 / 명령 궤적
        self.alpha_pos = p('filter_alpha_pos', 0.4)
        self.alpha_yaw = p('filter_alpha_yaw', 0.25)
        self.outlier_jump = p('outlier_jump', 0.12)
        self.timeout = p('marker_timeout', 0.5)
        self.kp = p('kp', 3.0)
        self.max_vel = p('max_vel', 1.2)
        self.max_acc = p('max_acc', 4.0)
        self.deadband = p('deadband', 0.004)
        self.max_lead = p('max_lead', 0.4)
        self.enabled = p('enabled', True)                  # false: 인식/시각화만, 로봇 정지
        rate = p('control_rate', 50.0)

        # ---- ArUco (OpenCV 4.6 이하 / 4.7 이상 모두 지원)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            params = cv2.aruco.DetectorParameters_create()
        else:
            params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_params = params
        self.detector = (cv2.aruco.ArucoDetector(self.aruco_dict, params)
                         if hasattr(cv2.aruco, 'ArucoDetector') else None)
        L = self.marker_length / 2.0
        self.obj_pts = np.array([[-L, L, 0], [L, L, 0], [L, -L, 0], [-L, -L, 0]], np.float32)

        # ---- 상태
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.prev_rvec = None
        self.q_hist = deque(maxlen=200)
        self.q_meas = None
        self.q_cmd = None
        self.v_cmd = np.zeros(2)
        self.dt = 1.0 / rate
        self.m_pos = None        # base 기준 마커 위치 (필터)
        self.m_R = None
        self.m_facing = None     # 카메라가 향해야 할 방향 (마커 법선 반대)
        self.m_time = None
        self.outliers = 0
        self.err = None          # (중앙 좌우각, 거리오차, 평행오차)
        self.goal = None
        self.trail = deque(maxlen=300)

        self.create_subscription(Image, image_topic, self.image_cb, 10)
        self.create_subscription(CameraInfo, info_topic, self.info_cb, 10)
        self.create_subscription(XYpos, 'robot_state', self.state_cb, 10)
        self.cmd_pub = self.create_publisher(CMD, 'des_value', 10)
        self.img_pub = self.create_publisher(Image, '/marker_follow/image', 10)
        self.viz_pub = self.create_publisher(MarkerArray, '/marker_follow/markers', 10)
        self.err_pub = self.create_publisher(Vector3Stamped, '/marker_follow/error', 10)
        self.create_timer(self.dt, self.control_step)
        self.create_timer(0.1, self.publish_viz)
        self.create_timer(1.0, self.log_status)
        self.get_logger().info(f'marker_follow start ({image_topic}), '
                               f'target_distance={self.target_distance} m, '
                               f'enabled={self.enabled}')

    # ------------------------------------------------------------ 입력
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def info_cb(self, msg):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64)
            self.get_logger().info('CameraInfo OK')

    def state_cb(self, msg):
        q = np.array([msg.qpos1, msg.qpos2], dtype=float)
        if np.all(np.isfinite(q)):
            self.q_meas = q
            self.q_hist.append((self.now_s(), q))

    def q_at(self, t):
        """영상 촬영 시각에 가장 가까운 관절각 (로봇이 움직이는 중의 오차 감소)."""
        best = min(self.q_hist, key=lambda e: abs(e[0] - t))
        return best[1] if abs(best[0] - t) < 0.3 else self.q_meas

    # ------------------------------------------------------------ 1) 인식
    def detect_pose(self, gray):
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict,
                                                      parameters=self.aruco_params)
        id_list = [] if ids is None else [int(v) for v in np.asarray(ids).flatten()]
        cand = [i for i, v in enumerate(id_list) if self.marker_id < 0 or v == self.marker_id]
        if not cand:
            return corners, ids, None
        i = max(cand, key=lambda k: cv2.contourArea(corners[k][0]))
        corner = corners[i][0].astype(np.float32)

        # IPPE_SQUARE 의 두 해 중 '앞/뒤 뒤집힘' 이 없는 쪽 (이전 프레임과 가까운 해)
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(self.obj_pts, corner, self.K, self.D,
                                                    flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if n == 0:
            return corners, ids, None
        errs = np.asarray(errs).flatten()
        k = 0
        if n > 1 and self.prev_rvec is not None and errs[1] < 2.0 * errs[0] + 0.5:
            Rp = cv2.Rodrigues(self.prev_rvec)[0]
            k = int(np.argmin([np.linalg.norm(cv2.Rodrigues(rv)[0] - Rp) for rv in rvecs]))
        rvec, tvec = rvecs[k], tvecs[k]
        if errs[k] > self.max_reproj or tvec[2, 0] <= 0:
            return corners, ids, None
        self.prev_rvec = rvec
        return corners, ids, (rvec, tvec, id_list[i], corner)

    def image_cb(self, msg):
        if self.K is None:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        corners, ids, res = self.detect_pose(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        text, color = 'NO MARKER', (0, 0, 255)
        if res is not None:
            rvec, tvec, mid, corner = res
            R_opt = cv2.Rodrigues(rvec)[0]
            p_opt = tvec.flatten()
            self.on_marker(p_opt, R_opt, Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)
            cv2.drawFrameAxes(frame, self.K, self.D, rvec, tvec, self.marker_length * 0.6)
            c = corner.mean(axis=0)
            cv2.line(frame, (int(self.K[0, 2]), int(self.K[1, 2])), (int(c[0]), int(c[1])),
                     (0, 255, 255), 2)
            b, d, y = self.err
            text = (f'id {mid}  Z {p_opt[2]:.3f} m ({d * 100:+.1f} cm)  '
                    f'center {math.degrees(b):+.1f}  parallel {math.degrees(y):+.1f} deg')
            color = (0, 255, 0)
        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        if self.img_pub.get_subscription_count() > 0:
            h, w = frame.shape[:2]
            cv2.drawMarker(frame, (int(self.K[0, 2]), int(self.K[1, 2])), (255, 255, 255),
                           cv2.MARKER_CROSS, 30, 2)
            cv2.rectangle(frame, (0, 0), (w, 28), (0, 0, 0), -1)
            cv2.putText(frame, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1,
                        cv2.LINE_AA)
            out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            out.header = msg.header
            self.img_pub.publish(out)

    # ------------------------------------------------------------ 2) 좌표 변환 + 필터
    def on_marker(self, p_opt, R_opt, t_img):
        """카메라 기준 마커 포즈 -> base_link 기준, 필터링."""
        n = R_opt[:, 2]                                   # 마커 앞면 법선 (카메라 쪽)
        self.err = (math.atan2(p_opt[0], p_opt[2]),       # 영상 중앙에서 좌우각
                    p_opt[2] - self.target_distance,      # 거리 오차
                    math.atan2(n[0], -n[2]))              # 평행 오차
        if self.q_meas is None:
            return
        q = self.q_at(t_img)
        p_c, R_c = self.kin.camera_pose(q[0], q[1])
        p_b = p_c + R_c @ p_opt
        R_b = R_c @ R_opt
        nb = R_b[:, 2]
        facing = math.atan2(-nb[1], -nb[0]) if math.hypot(nb[0], nb[1]) > 0.3 else None

        now = self.now_s()
        if self.m_pos is None or now - self.m_time > self.timeout:
            self.m_pos, self.m_facing, self.outliers = p_b, facing, 0   # 처음/재발견
        else:
            if np.linalg.norm(p_b[:2] - self.m_pos[:2]) > self.outlier_jump and self.outliers < 3:
                self.outliers += 1             # 순간 오검출 무시 (3회 연속이면 실제 이동)
                return
            self.outliers = 0
            self.m_pos = (1 - self.alpha_pos) * self.m_pos + self.alpha_pos * p_b
            if facing is not None:
                self.m_facing = facing if self.m_facing is None else float(
                    wrap(self.m_facing + self.alpha_yaw * wrap(facing - self.m_facing)))
        self.m_R = R_b
        self.m_time = now

    def marker_fresh(self):
        return self.m_time is not None and self.now_s() - self.m_time < self.timeout

    # ------------------------------------------------------------ 3), 4) 역기구학 + 명령
    def control_step(self):
        if self.q_meas is None:
            return
        if self.q_cmd is None or not self.enabled:
            self.q_cmd, self.v_cmd = self.q_meas.copy(), np.zeros(2)   # 현재 자세에서 시작
            if not self.enabled:
                return

        target = self.q_cmd
        self.goal = None
        if self.marker_fresh():
            sol = self.kin.solve(self.m_pos[:2], self.m_facing, self.q_cmd,
                                 self.target_distance, self.w_dist, self.w_par,
                                 self.w_reg, self.window)
            if sol is not None:
                self.goal = sol
                target = np.array(sol[:2])

        # 속도/가속도 제한 P 추종 -> 부드러운 움직임
        e = target - self.q_cmd
        v_des = np.clip(self.kp * e, -self.max_vel, self.max_vel)
        v_des[np.abs(e) < self.deadband] = 0.0
        self.v_cmd = self.v_cmd + np.clip(v_des - self.v_cmd,
                                          -self.max_acc * self.dt, self.max_acc * self.dt)
        q_new = self.q_cmd + self.v_cmd * self.dt
        q_new = np.clip(q_new, self.q_meas - self.max_lead, self.q_meas + self.max_lead)
        q_new[0] = np.clip(q_new[0], *self.kin.q1_lim)
        q_new[1] = np.clip(q_new[1], *self.kin.q2_lim)
        self.v_cmd = (q_new - self.q_cmd) / self.dt
        self.q_cmd = q_new

        msg = CMD()
        msg.q1des = float(self.q_cmd[0])
        msg.q2des = float(self.q_cmd[1])
        self.cmd_pub.publish(msg)

    # ------------------------------------------------------------ 시각화
    def publish_viz(self):
        if self.q_meas is None:
            return
        stamp = self.get_clock().now().to_msg()
        fresh = self.marker_fresh()
        p_cam, R_cam = self.kin.camera_pose(*self.q_meas)
        if not self.trail or np.linalg.norm(p_cam - self.trail[-1]) > 0.002:
            self.trail.append(p_cam)

        def pt(v):
            return Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))

        def mk(mid, mtype, rgba, scale, points=None):
            m = Marker()
            m.header.frame_id = 'base_link'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = 'marker_follow', mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
            m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in rgba)
            if points is not None:
                m.points = [pt(v) for v in points]
            return m

        arr = MarkerArray()
        if self.m_pos is not None:
            m = mk(0, Marker.CUBE, (0.1, 0.9, 0.2, 0.9) if fresh else (0.5, 0.5, 0.5, 0.5),
                   (0.06, 0.06, 0.004))                                   # 인식된 마커
            m.pose.position = pt(self.m_pos)
            o = m.pose.orientation
            o.x, o.y, o.z, o.w = rot_to_quat(self.m_R)
            arr.markers.append(m)
            arr.markers.append(mk(1, Marker.LINE_STRIP, (0.2, 0.6, 1.0, 0.9 if fresh else 0.3),
                                  (0.003, 0, 0), [p_cam, self.m_pos]))    # 시선
            d, h = self.target_distance, self.kin.h
            arr.markers.append(mk(2, Marker.LINE_STRIP, (1, 1, 1, 0.35), (0.0015, 0, 0),
                                  [(self.m_pos[0] + d * math.cos(a), self.m_pos[1]
                                    + d * math.sin(a), h)
                                   for a in np.linspace(0, 2 * math.pi, 73)]))  # 목표 거리 원
        arr.markers.append(mk(3, Marker.ARROW, (0.2, 0.6, 1.0, 1.0), (0.006, 0.012, 0.015),
                              [p_cam, p_cam + 0.07 * R_cam[:, 2]]))       # 현재 카메라 방향
        if self.goal is not None:
            pg, Rg = self.kin.camera_pose(self.goal[0], self.goal[1])
            arr.markers.append(mk(4, Marker.ARROW, (1.0, 0.55, 0.0, 0.9),
                                  (0.006, 0.012, 0.015),
                                  [pg, pg + 0.07 * Rg[:, 2]]))            # IK 목표 자세
        arr.markers.append(mk(5, Marker.LINE_STRIP, (1.0, 0.85, 0.2, 0.8), (0.002, 0, 0),
                              list(self.trail) if len(self.trail) > 1
                              else [p_cam, p_cam]))                        # 카메라 궤적
        t = mk(6, Marker.TEXT_VIEW_FACING, (1, 1, 1, 1), (0, 0, 0.018))
        t.pose.position = pt((0.0, 0.0, self.kin.h + 0.18))
        if fresh and self.err is not None:
            b, dd, y = self.err
            t.text = (f'TRACKING  dist err {dd * 100:+.1f} cm\n'
                      f'center {math.degrees(b):+.1f} deg  parallel {math.degrees(y):+.1f} deg')
        else:
            t.text = 'MARKER LOST - holding'
        arr.markers.append(t)
        self.viz_pub.publish(arr)

        if fresh and self.err is not None:
            e = Vector3Stamped()
            e.header.stamp = stamp
            e.vector.x = math.degrees(self.err[0])
            e.vector.y = float(self.err[1])
            e.vector.z = math.degrees(self.err[2])
            self.err_pub.publish(e)

    def log_status(self):
        if self.q_meas is None:
            self.get_logger().info('Waiting for robot_state... (serial_node 실행 확인)')
        elif self.K is None:
            self.get_logger().info('Waiting for camera_info... (카메라 실행 / 토픽 확인)')
        elif not self.marker_fresh():
            self.get_logger().info('Waiting for marker...')
        else:
            b, d, y = self.err
            self.get_logger().info(
                f'q=({self.q_meas[0]:+.3f},{self.q_meas[1]:+.3f}) '
                f'cmd=({self.q_cmd[0]:+.3f},{self.q_cmd[1]:+.3f}) | '
                f'center {math.degrees(b):+.1f}deg dist {d * 100:+.1f}cm '
                f'parallel {math.degrees(y):+.1f}deg')


def main():
    rclpy.init()
    node = MarkerFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
