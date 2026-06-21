#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import json

from numpy.lib.function_base import angle
import cv2
import base64
import requests
import re
import glob
import argparse
import time
import numpy as np
import rclpy
import math
from rclpy.node import Node
from collections import deque
from copy import deepcopy
from sensor_msgs.msg import Image, CompressedImage
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import String, Int32, Float32MultiArray, Float32, Float64
import websocket
import threading
from datetime import datetime
from pathlib import Path as FilePath

class InferenceNode(Node):
    def __init__(self):
        super().__init__('inference_node')
        self.cmd_subscriber = self.create_subscription(
            String,
            '/inference/cmd',
            self.process_cmd,
            10
        )
        self.remote_message_publisher = self.create_publisher(
            String,
            '/robot/remote_message_input',
            10
        )
        # 防止自己publish的response_text又触发订阅回调，形成死循环
        self._ignore_remote_message_input = False
        # 兜底：记录最近一次从推理服务器回来的response_text，避免回环
        self._last_response_text = ""
        self._last_response_ts = 0.0  # time.monotonic()
        self._response_filter_window_s = 3.0  # 1~5秒都可，根据实际回包节奏调整
        # 注意：/robot/remote_message_input 仅用于“推理服务器回包→扬声器/显示”输出通道；
        # 问路/推理入口统一走 /inference/cmd (self.cmd_subscriber -> process_cmd)。
        self.front_1_filter_publisher = self.create_publisher(
            CompressedImage,
            '/front_1_filter/image_raw/compressed',
            10
        )
        self.camera_1_filter_publisher = self.create_publisher(
            CompressedImage,
            '/camera_1_filter/image_raw/compressed',
            10
        )
        self.camera_2_filter_publisher = self.create_publisher(
            CompressedImage,
            '/camera_2_filter/image_raw/compressed',
            10
        )
        self.camera_3_filter_publisher = self.create_publisher(
            CompressedImage,
            '/camera_3_filter/image_raw/compressed',
            10
        )
        self.camera_4_filter_publisher = self.create_publisher(
            CompressedImage,
            '/camera_4_filter/image_raw/compressed',
            10
        )
        self.pixel_target_publisher = self.create_publisher(
            String,
            '/robot/pixel_target',
            10
        )
        self.stitch_filter_publisher = self.create_publisher(
            CompressedImage,
            '/stitch/image_raw/compressed',
            10
        )
        self.camera_pubmap = {}
        self.camera_pubmap['front_1'] = self.front_1_filter_publisher
        self.camera_pubmap['camera_1'] = self.camera_1_filter_publisher
        self.camera_pubmap['camera_2'] = self.camera_2_filter_publisher
        self.camera_pubmap['camera_3'] = self.camera_3_filter_publisher
        self.camera_pubmap['camera_4'] = self.camera_4_filter_publisher
        self.front_1_image_subscriber = self.create_subscription(
            CompressedImage,
            '/front_1/image_raw/compressed',
            self.process_image,
            10
        )
        self.stitch_image_subscriber = self.create_subscription(
            Image,
            '/stitch/image_raw',
            self.process_raw_image,
            10
        )
        self.camera_1_image_subscriber = self.create_subscription(
            CompressedImage,
            '/camera_1/image_raw/compressed',
            self.process_image,
            10
        )
        self.camera_2_image_subscriber = self.create_subscription(
            CompressedImage,
            '/camera_2/image_raw/compressed',
            self.process_image,
            10
        )
        self.camera_3_image_subscriber = self.create_subscription(
            CompressedImage,
            '/camera_3/image_raw/compressed',
            self.process_image,
            10
        )
        self.camera_4_image_subscriber = self.create_subscription(
            CompressedImage,
            '/camera_4/image_raw/compressed',
            self.process_image,
            10
        )
        self.navi_image_subscriber = self.create_subscription(
            CompressedImage,
            '/robot/navi_screenshot/compressed',
            self.process_image,
            10
        )
        self.odom_subscriber = self.create_subscription(
            Odometry,
            '/robot/odom',
            self.process_odom,
            10
        )
        self.inference_result_publisher = self.create_publisher(
            String,
            '/inference/result',
            10
        )
        self.remote_angle_publisher = self.create_publisher(
            Int32,
            '/robot/remote_angle',
            10
        )
        self.remote_point_publisher = self.create_publisher(
            PoseStamped,
            '/robot/remote_goal',
            10
        )
        self.request_id_publisher = self.create_publisher(
            String,
            '/robot/request_id',
            10
        )
        self.action_done_subscriber = self.create_subscription(
            Int32,
            '/robot/action_done',
            self.process_action_done,
            10
        )
        self.magnetic_subscriber = self.create_subscription(
            Float32MultiArray,
            '/imu/euler',
            self.process_magnetic,
            10
        )
        self.test_magnetic_pitch_subscriber = self.create_subscription(
            Float32,
            '/robot/test_magnetic_pitch',
            self.test_magnetic_pitch,
            10
        )
        self.magnetic_pitch = 0.0
        self.robot_id = os.getenv('ROBOT_ID')
        self.image_map = {}
        self.image_map['front_1'] = None
        self.image_map['camera_1'] = None
        self.image_map['camera_2'] = None
        self.image_map['camera_3'] = None
        self.image_map['camera_4'] = None
        self.image_map['navi'] = None
        self.image_timestamps = {}  # 存储图像时间戳
        # odom_deque stores tuples: (odom_msg, recv_mono)
        # recv_mono is local receive time from time.monotonic(), used for freshness gating
        self.odom_deque = deque(maxlen=5000)
        self.odom_lock = threading.Lock()  # 保护 odom_deque 的锁
        self.odom_fresh_timeout_s = float(os.getenv("INFERENCE_ODOM_FRESH_TIMEOUT_S", "0.5"))

        # =========================
        # Local replay (manual trigger)
        # =========================
        self.replay_running = False
        self.replay_stop_flag = False
        self.replay_thread = None
        self.replay_default_file = os.getenv("INFERENCE_REPLAY_FILE", "/home/nvidia/work/robot-jetson-orin/robot-web/scripts/inference_replay.jsonl")
        self.ws = None
        self.ws_url = "ws://10.24.99.217:9527"
        # self.ws_url = "ws://127.0.0.1:1300"
        self.ws_thread = None
        self.task_status = 'idle'
        self._motion_plan = deque()
        self._motion_plan_lock = threading.Lock()
        self._motion_plan_active = False
        self._replay_anchor = None
        self._replay_accumulated_yaw = 0.0
        self._replay_action_done_event = threading.Event()
        # 统一开关：是否允许继续向上层发起“自动续环”请求
        self.allow_request = False
        self.request_in_flight = False
        self.request_in_flight_lock = threading.Lock()
        self.action_done_timeout_s = float(os.getenv("INFERENCE_ACTION_DONE_TIMEOUT_S", "10.0"))
        self._motion_wait_lock = threading.Lock()
        self._motion_wait_seq = 0
        self._atomic_lock = threading.Lock()
        self._current_atomic_step = None
        self._cached_next_steps = None
        self._cached_next_info = None
        self._supervision_thread = None
        self._supervision_stop = threading.Event()
        self._supervision_bad_count = 0
        self._supervision_poll_s = float(os.getenv("INFERENCE_SUPERVISION_POLL_S", "0.1"))
        self._supervision_far_request_interval_s = float(os.getenv("INFERENCE_SUPERVISION_FAR_REQUEST_INTERVAL_S", "0.45"))
        self._supervision_near_request_interval_s = float(os.getenv("INFERENCE_SUPERVISION_NEAR_REQUEST_INTERVAL_S", "0.12"))
        self._supervision_near_end_distance_m = float(os.getenv("INFERENCE_SUPERVISION_NEAR_END_DISTANCE_M", "0.85"))
        self._supervision_request_retry_delay_s = float(os.getenv("INFERENCE_SUPERVISION_REQUEST_RETRY_DELAY_S", "0.18"))
        self._supervision_request_retry_count = int(os.getenv("INFERENCE_SUPERVISION_REQUEST_RETRY_COUNT", "6"))
        self._supervision_abort_replan_delay_s = float(os.getenv("INFERENCE_SUPERVISION_ABORT_REPLAN_DELAY_S", "0.25"))
        self._supervision_cache_deg = float(os.getenv("INFERENCE_SUPERVISION_CACHE_DEG", "25.0"))
        self._supervision_soft_deg = float(os.getenv("INFERENCE_SUPERVISION_SOFT_DEG", "50.0"))
        self._supervision_hard_deg = float(os.getenv("INFERENCE_SUPERVISION_HARD_DEG", "70.0"))
        self._supervision_confirm_required = int(os.getenv("INFERENCE_SUPERVISION_CONFIRM_REQUIRED", "2"))
        self._last_vla_request_mono = 0.0
        # 运动总开关：True 时禁止下发运动相关指令
        self.block_motion = False
        # 当前上层请求 id（用于和 ctrl_node 输出对齐）
        self._current_request_id = None

        # =========================
        # Trace logging (JSONL)
        # =========================
        self._trace_lock = threading.Lock()
        self._trace_seq = 0
        self._trace_last_emit = {}
        self._trace_odom_hz = float(os.getenv("INFERENCE_TRACE_ODOM_HZ", "10"))
        self._trace_ctrl_hz = float(os.getenv("INFERENCE_TRACE_CTRL_HZ", "50"))
        self._trace_path_hz = float(os.getenv("INFERENCE_TRACE_PATH_HZ", "2"))
        self._trace_enable = os.getenv("INFERENCE_TRACE_ENABLE", "1") not in ("0", "false", "False")
        trace_dir = os.getenv("INFERENCE_TRACE_DIR", "/tmp")
        try:
            FilePath(trace_dir).mkdir(parents=True, exist_ok=True)
        except Exception:
            trace_dir = "/tmp"
        trace_name = f"inference_trace_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jsonl"
        self._trace_path = str(FilePath(trace_dir) / trace_name)
        self._trace_fp = None
        if self._trace_enable:
            try:
                self._trace_fp = open(self._trace_path, "a", encoding="utf-8", buffering=1)
                self.get_logger().info(f"Trace logging enabled: {self._trace_path}")
            except Exception as e:
                self.get_logger().error(f"Failed to open trace log: {e}")
                self._trace_fp = None

        # Subscribe for observability (do not affect control)
        self._trace_remote_goal_sub = self.create_subscription(
            PoseStamped, '/robot/remote_goal', self._trace_on_remote_goal, 10
        )
        self._trace_remote_angle_sub = self.create_subscription(
            Int32, '/robot/remote_angle', self._trace_on_remote_angle, 10
        )
        self._trace_pixel_target_sub = self.create_subscription(
            String, '/robot/pixel_target', self._trace_on_pixel_target, 10
        )
        self._trace_ctrl_twist_sub = self.create_subscription(
            TwistStamped, '/ctrl/twist_cmd', self._trace_on_ctrl_twist, 10
        )
        self._trace_ctrl_twist_trace_sub = self.create_subscription(
            String, '/ctrl/twist_cmd_trace', self._trace_on_ctrl_twist_trace, 10
        )
        self._trace_path_sub = self.create_subscription(
            Path, '/planner/path', self._trace_on_planner_path, 10
        )
        # Note: /robot/odom already subscribed via self.odom_subscriber; we log inside process_odom.

        self.connect_websocket()

    def _now_ros_ns(self) -> int:
        try:
            return int(self.get_clock().now().nanoseconds)
        except Exception:
            return 0

    def _header_to_ns(self, header) -> int:
        try:
            return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)
        except Exception:
            return 0

    def _trace_should_emit(self, key: str, hz: float) -> bool:
        if hz <= 0:
            return True
        now = time.monotonic()
        last = self._trace_last_emit.get(key, 0.0)
        if (now - last) >= (1.0 / hz):
            self._trace_last_emit[key] = now
            return True
        return False

    def _trace_event(self, event: str, data: dict, header=None, throttle_key: str = None, throttle_hz: float = 0.0):
        if not self._trace_fp:
            return
        if throttle_key is not None and not self._trace_should_emit(throttle_key, throttle_hz):
            return
        rec = {
            "seq": None,
            "event": event,
            "t_wall_ns": time.time_ns(),
            "t_ros_ns": self._now_ros_ns(),
        }
        if header is not None:
            rec["header_ns"] = self._header_to_ns(header)
            try:
                rec["frame_id"] = header.frame_id
            except Exception:
                pass
        rec.update(data or {})
        with self._trace_lock:
            self._trace_seq += 1
            rec["seq"] = self._trace_seq
            try:
                self._trace_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
            except Exception:
                # Best-effort logging; never crash control
                pass

    def _trace_on_remote_goal(self, msg: PoseStamped):
        self._trace_event(
            "remote_goal",
            {"x": float(msg.pose.position.x), "y": float(msg.pose.position.y), "z": float(msg.pose.position.z)},
            header=msg.header,
        )

    def _publish_remote_goal_with_source(
        self,
        *,
        source: str,
        header,
        x: float,
        y: float,
        z: float,
        pts=None,
        request_id=None,
        rel_x=None,
        rel_y=None,
        base_x=None,
        base_y=None,
        base_yaw=None,
        ref_yaw=None,
        yaw_goal=None,
    ):
        pose_msg = PoseStamped()
        pose_msg.header.stamp = header.stamp
        pose_msg.header.frame_id = 'world'
        pose_msg.pose.position.x = float(x)
        pose_msg.pose.position.y = float(y)
        pose_msg.pose.position.z = float(z)

        self.get_logger().info(
            '[goal-pub] '
            f'source={source} '
            f'pts={pts} '
            f'request_id={request_id} '
            f'goal=({float(x):.3f},{float(y):.3f},{float(z):.3f}) '
            f'rel=({None if rel_x is None else round(float(rel_x), 3)},{None if rel_y is None else round(float(rel_y), 3)}) '
            f'base=({None if base_x is None else round(float(base_x), 3)},{None if base_y is None else round(float(base_y), 3)},{None if base_yaw is None else round(float(base_yaw), 3)}) '
            f'ref_yaw={None if ref_yaw is None else round(float(ref_yaw), 3)} '
            f'yaw_goal={None if yaw_goal is None else round(float(yaw_goal), 3)}'
        )
        self._trace_event(
            "remote_goal_publish",
            {
                "source": source,
                "pts": pts,
                "request_id": request_id,
                "x": float(x),
                "y": float(y),
                "z": float(z),
                "rel_x": None if rel_x is None else float(rel_x),
                "rel_y": None if rel_y is None else float(rel_y),
                "base_x": None if base_x is None else float(base_x),
                "base_y": None if base_y is None else float(base_y),
                "base_yaw": None if base_yaw is None else float(base_yaw),
                "ref_yaw": None if ref_yaw is None else float(ref_yaw),
                "yaw_goal": None if yaw_goal is None else float(yaw_goal),
            },
            header=header,
        )
        self.remote_point_publisher.publish(pose_msg)

    def _trace_on_remote_angle(self, msg: Int32):
        self._trace_event("remote_angle", {"deg": int(msg.data)}, throttle_key="remote_angle", throttle_hz=0)

    def _trace_on_pixel_target(self, msg: String):
        pts = None
        x = None
        y = None
        try:
            j = json.loads(msg.data)
            pts = j.get("pts")
            x = j.get("x")
            y = j.get("y")
        except Exception:
            pass
        self._trace_event("pixel_target", {"pts": pts, "x": x, "y": y, "raw": msg.data[:256]})

    def _trace_on_planner_path(self, msg: Path):
        poses = msg.poses or []
        n = len(poses)

        max_points = int(os.getenv("INFERENCE_TRACE_PATH_MAX_POINTS", "50"))
        max_points = max(1, max_points)
        step = max(1, (n // max_points)) if n > 0 else 1

        sampled = []
        for i in range(0, n, step):
            p = poses[i].pose.position
            sampled.append({"i": i, "x": float(p.x), "y": float(p.y), "z": float(p.z)})
            if len(sampled) >= max_points:
                break

        head = None
        tail = None
        if n > 0:
            p0 = poses[0].pose.position
            p1 = poses[-1].pose.position
            head = {"x": float(p0.x), "y": float(p0.y), "z": float(p0.z)}
            tail = {"x": float(p1.x), "y": float(p1.y), "z": float(p1.z)}

        self._trace_event(
            "planner_path",
            {
                "n": n,
                "sample_step": step,
                "head": head,
                "tail": tail,
                "waypoints": sampled,
            },
            header=msg.header,
            throttle_key="planner_path",
            throttle_hz=self._trace_path_hz,
        )

    def _trace_on_ctrl_twist(self, msg: TwistStamped):
        rid = ""
        try:
            rid = str(msg.header.frame_id or "")
        except Exception:
            rid = ""
        self._trace_event(
            "ctrl_twist",
            {
                "request_id": rid,
                "x": float(msg.twist.linear.x),
                "z": float(msg.twist.angular.z),
            },
            header=msg.header,
            throttle_key="ctrl_twist",
            throttle_hz=self._trace_ctrl_hz,
        )

    def _trace_on_ctrl_twist_trace(self, msg: String):
        raw = msg.data
        try:
            j = json.loads(raw)
        except Exception:
            self._trace_event("ctrl_twist_trace", {"raw": raw[:512]}, throttle_key="ctrl_twist_trace", throttle_hz=self._trace_ctrl_hz)
            return
        self._trace_event(
            "ctrl_twist_trace",
            j,
            throttle_key="ctrl_twist_trace",
            throttle_hz=self._trace_ctrl_hz,
        )

    def process_magnetic(self, msg):
        """处理磁力计数据"""
        self.magnetic_pitch = msg.data[2]
    def connect_websocket(self):
        """连接 WebSocket 并在独立线程中运行"""
        try:
            # 如果已有连接，先关闭
            if self.ws:
                try:
                    self.ws.close()
                except Exception:
                    pass

            self.ws = websocket.WebSocketApp(
                self.ws_url,
                on_message=self.ws_on_message,
                on_error=self.ws_on_error,
                on_close=self.ws_on_close,
                on_open=self.ws_on_open
            )
            # 在独立线程中运行 WebSocket
            if self.ws_thread and self.ws_thread.is_alive():
                # 如果线程还在运行，等待它结束
                pass
            self.ws_thread = threading.Thread(target=self.ws.run_forever, daemon=True)
            self.ws_thread.start()
            self.get_logger().info(f'Websocket连接线程已启动: {self.ws_url}')
        except Exception as e:
            self.get_logger().error(f'Websocket连接失败: {str(e)}')

    def _normalize_angle(self, angle: float) -> float:
        return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi

    def _get_latest_odom_snapshot(self):
        with self.odom_lock:
            if len(self.odom_deque) == 0:
                return None, None
            odom_msg, recv_mono = self.odom_deque[-1]
        return deepcopy(odom_msg), float(recv_mono)

    def _make_anchor_from_odom(self, odom_msg, recv_mono: float):
        q = odom_msg.pose.pose.orientation
        base_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return {
            "base_x": float(odom_msg.pose.pose.position.x),
            "base_y": float(odom_msg.pose.pose.position.y),
            "base_z": float(odom_msg.pose.pose.position.z),
            "base_yaw": float(base_yaw),
            "header": odom_msg.header,
            "recv_mono": float(recv_mono),
        }

    def _reset_replay_anchor(self):
        self._replay_anchor = None
        self._replay_accumulated_yaw = 0.0
        self._replay_action_done_event.clear()

    def _wait_replay_action_done(self, timeout_s: float = 20.0) -> bool:
        if not self.replay_running:
            return True
        self.get_logger().info(f"[replay] waiting action_done timeout={timeout_s:.1f}s")
        ok = self._replay_action_done_event.wait(timeout_s)
        self._replay_action_done_event.clear()
        if ok:
            self.get_logger().info("[replay] got action_done")
        if (not ok) and (not self.replay_stop_flag):
            self.get_logger().warn(f"replay wait action_done timeout: {timeout_s}s")
        return ok

    def _ensure_replay_anchor(self):
        if self._replay_anchor is not None:
            return self._replay_anchor
        odom_msg, recv_mono = self._get_latest_odom_snapshot()
        if odom_msg is None or recv_mono is None:
            return None
        anchor = self._make_anchor_from_odom(odom_msg, recv_mono)
        self._replay_anchor = anchor
        self._replay_accumulated_yaw = 0.0
        return anchor

    def _build_replay_xy_step(self, x: float, y: float, yaw: float, pts: int):
        anchor = self._ensure_replay_anchor()
        if anchor is None:
            self.show_txt('No valid odom found for replay anchor')
            return None
        if x < 0:
            self._trace_event(
                "send_action_skip",
                {"reason": "rel_x_negative", "pts": pts, "timesec": float(pts) / 1000.0, "rel_x": float(x), "rel_y": float(y)},
            )
            return None
        ref_yaw = self._normalize_angle(anchor["base_yaw"] + self._replay_accumulated_yaw)
        abs_x = anchor["base_x"] + math.cos(ref_yaw) * x - math.sin(ref_yaw) * y
        abs_y = anchor["base_y"] + math.sin(ref_yaw) * x + math.cos(ref_yaw) * y
        yaw_goal = math.atan2(abs_y - anchor["base_y"], abs_x - anchor["base_x"])
        delta_yaw = self._normalize_angle(yaw_goal - ref_yaw)
        step = {
            "type": "xy",
            "pts": int(pts),
            "rel_x": float(x),
            "rel_y": float(y),
            "yaw": float(yaw),
            "anchor_base_x": float(anchor["base_x"]),
            "anchor_base_y": float(anchor["base_y"]),
            "anchor_base_yaw": float(anchor["base_yaw"]),
            "base_z": float(anchor["base_z"]),
            "ref_yaw": float(ref_yaw),
            "abs_x": float(abs_x),
            "abs_y": float(abs_y),
            "yaw_goal": float(yaw_goal),
            "delta_yaw": float(delta_yaw),
            "header": anchor["header"],
            "odom_recv_mono": float(anchor["recv_mono"]),
        }
        anchor["base_x"] = float(abs_x)
        anchor["base_y"] = float(abs_y)
        return step

    def _publish_yaw_step(self, yaw: float, pts: int):
        yaw_wrapped = self._normalize_angle(yaw)
        angle = yaw_wrapped * 180.0 / math.pi
        self.get_logger().info(
            f"[replay] publish yaw pts={pts} yaw_rad={yaw_wrapped:.3f} angle_deg={angle:.1f} req={self._current_request_id}"
        )
        self._trace_event(
            "send_action_yaw_only",
            {"pts": pts, "request_id": self._current_request_id, "yaw_rad": float(yaw), "angle_deg": float(angle)},
        )
        self.remote_angle_publisher.publish(Int32(data=int(angle)))

    def _publish_xy_step(self, step: dict):
        now_mono = time.monotonic()
        self.get_logger().info(
            "[replay] publish xy "
            f"pts={step['pts']} rel=({step['rel_x']:.3f},{step['rel_y']:.3f}) "
            f"goal=({step['abs_x']:.3f},{step['abs_y']:.3f}) ref_yaw={step['ref_yaw']:.3f} req={self._current_request_id}"
        )
        self._trace_event(
            "send_action_xy",
            {
                "pts": step["pts"],
                "request_id": self._current_request_id,
                "timesec": float(step["pts"]) / 1000.0,
                "now_mono": float(now_mono),
                "odom_recv_mono": float(step["odom_recv_mono"]),
                "odom_age_s": float(now_mono - step["odom_recv_mono"]),
                "rel_x": float(step["rel_x"]),
                "rel_y": float(step["rel_y"]),
                "yaw_rad": float(step["yaw"]),
                "base_x": float(step["anchor_base_x"]),
                "base_y": float(step["anchor_base_y"]),
                "base_yaw": float(step["anchor_base_yaw"]),
                "ref_yaw": float(step["ref_yaw"]),
                "abs_x": float(step["abs_x"]),
                "abs_y": float(step["abs_y"]),
                "yaw_goal": float(step["yaw_goal"]),
                "delta_yaw": float(step["delta_yaw"]),
                "delta_yaw_deg": float(step["delta_yaw"] * 180.0 / math.pi),
            },
            header=step["header"],
        )
        self._publish_remote_goal_with_source(
            source="motion_plan_xy",
            header=step["header"],
            x=float(step["abs_x"]),
            y=float(step["abs_y"]),
            z=float(step["base_z"]),
            pts=step["pts"],
            request_id=self._current_request_id,
            rel_x=step["rel_x"],
            rel_y=step["rel_y"],
            base_x=step["anchor_base_x"],
            base_y=step["anchor_base_y"],
            base_yaw=step["anchor_base_yaw"],
            ref_yaw=step["ref_yaw"],
            yaw_goal=step["yaw_goal"],
        )
        self.show_txt(f'Goal sent: ({step["abs_x"]:.2f}, {step["abs_y"]:.2f})')

    def _step_local_direction(self, step: dict):
        if not step:
            return None
        if step.get("type") == "xy":
            return math.atan2(float(step.get("rel_y", 0.0)), float(step.get("rel_x", 0.0)))
        if step.get("type") == "yaw":
            return self._normalize_angle(float(step.get("yaw", 0.0)))
        return None

    def _extract_first_action_info(self, action_array):
        if not action_array:
            return None
        try:
            action = action_array[0]
            x = float(action[0])
            y = float(action[1])
            yaw = float(action[2])
        except Exception:
            return None
        if abs(x) < 1e-6 and abs(y) < 1e-6:
            direction = self._normalize_angle(yaw)
        else:
            direction = math.atan2(y, x)
        return {
            "x": x,
            "y": y,
            "yaw": yaw,
            "direction": self._normalize_angle(direction),
            "direction_deg": self._normalize_angle(direction) * 180.0 / math.pi,
        }

    def _is_atomic_active(self):
        with self._atomic_lock:
            return self._current_atomic_step is not None

    def _set_current_atomic_step(self, step: dict):
        with self._atomic_lock:
            if step and step.get("type") == "xy":
                self._current_atomic_step = deepcopy(step)
                self._supervision_bad_count = 0
            else:
                self._current_atomic_step = None
                self._supervision_bad_count = 0
        if step and step.get("type") == "xy":
            self._start_supervision_loop()

    def _clear_current_atomic(self):
        with self._atomic_lock:
            self._current_atomic_step = None
            self._supervision_bad_count = 0

    def _clear_cached_next(self):
        with self._atomic_lock:
            self._cached_next_steps = None
            self._cached_next_info = None

    def _cache_next_motion(self, steps, info, reason: str):
        if not steps:
            return
        with self._atomic_lock:
            self._cached_next_steps = deepcopy(steps)
            self._cached_next_info = deepcopy(info)
        self.get_logger().info(
            f"[supervision] cache next action reason={reason} "
            f"dir={info.get('direction_deg'):.1f} x={info.get('x'):.3f} y={info.get('y'):.3f}"
        )
        self._trace_event("supervision_cache", {"reason": reason, "info": info})

    def _dispatch_cached_next_motion(self, reason: str) -> bool:
        with self._atomic_lock:
            steps = self._cached_next_steps
            info = self._cached_next_info
            self._cached_next_steps = None
            self._cached_next_info = None
        if not steps:
            return False
        self.get_logger().info(f"[supervision] dispatch cached next reason={reason}")
        self._trace_event("supervision_dispatch_cached", {"reason": reason, "info": info})
        self._replace_motion_plan(steps)
        return self._dispatch_next_motion_step()

    def _near_end_current_atomic(self) -> bool:
        with self._atomic_lock:
            current = deepcopy(self._current_atomic_step)
            has_cached = self._cached_next_steps is not None
        if current is None or current.get("type") != "xy":
            return False
        odom_msg, _ = self._get_latest_odom_snapshot()
        if odom_msg is None:
            return False
        try:
            dx = float(current["abs_x"]) - float(odom_msg.pose.pose.position.x)
            dy = float(current["abs_y"]) - float(odom_msg.pose.pose.position.y)
            remain_dist = math.hypot(dx, dy)
        except Exception:
            return False
        return bool(remain_dist <= float(self._supervision_near_end_distance_m) or has_cached)

    def _should_issue_supervision_request(self) -> bool:
        if not self._is_atomic_active():
            return False
        with self.request_in_flight_lock:
            if self.request_in_flight:
                return False
        near_end = self._near_end_current_atomic()
        with self._atomic_lock:
            has_cached = self._cached_next_steps is not None
        if has_cached and not near_end:
            return False
        interval_s = (
            float(self._supervision_near_request_interval_s)
            if near_end else
            float(self._supervision_far_request_interval_s)
        )
        return (time.monotonic() - float(self._last_vla_request_mono)) >= interval_s

    def _request_next_vla_with_retry(self, reason: str, retries: int = None, delay_s: float = None):
        if retries is None:
            retries = int(self._supervision_request_retry_count)
        if delay_s is None:
            delay_s = float(self._supervision_request_retry_delay_s)

        def worker():
            attempts_left = int(retries)
            while attempts_left > 0:
                result = self._request_next_vla(reason)
                if result in ("success", "blocked_task_end"):
                    return
                if result not in ("blocked_in_flight", "waiting_for_image", "error"):
                    return
                attempts_left -= 1
                if attempts_left <= 0:
                    return
                time.sleep(delay_s)

        threading.Thread(target=worker, daemon=True).start()

    def _start_supervision_loop(self):
        if self._supervision_thread and self._supervision_thread.is_alive():
            return
        self._supervision_stop.clear()

        def loop():
            while not self._supervision_stop.wait(max(0.02, float(self._supervision_poll_s))):
                if not self._is_atomic_active():
                    return
                if not self._should_issue_supervision_request():
                    continue
                self._request_next_vla("supervision")

        self._supervision_thread = threading.Thread(target=loop, daemon=True)
        self._supervision_thread.start()

    def _publish_stop_at_current_odom(self, reason: str):
        odom_msg, _ = self._get_latest_odom_snapshot()
        if odom_msg is None:
            self.get_logger().warn(f"[supervision] abort requested but no odom: {reason}")
            return
        p = odom_msg.pose.pose.position
        pose_msg = PoseStamped()
        pose_msg.header.stamp = odom_msg.header.stamp
        pose_msg.header.frame_id = 'stop_goal'
        pose_msg.pose.position.x = float(p.x)
        pose_msg.pose.position.y = float(p.y)
        pose_msg.pose.position.z = float(p.z)
        self.get_logger().info(
            f"[goal-pub] source=supervision_abort_stop request_id={self._current_request_id} "
            f"goal=({float(p.x):.3f},{float(p.y):.3f},{float(p.z):.3f}) frame_id=stop_goal"
        )
        self._trace_event(
            "remote_goal_publish",
            {
                "source": "supervision_abort_stop",
                "request_id": self._current_request_id,
                "x": float(p.x),
                "y": float(p.y),
                "z": float(p.z),
                "frame_id": "stop_goal",
            },
            header=pose_msg.header,
        )
        self.remote_point_publisher.publish(pose_msg)

    def _abort_current_motion(self, reason: str):
        with self._motion_plan_lock:
            self._motion_plan.clear()
            self._motion_plan_active = False
        with self._motion_wait_lock:
            self._motion_wait_seq += 1
        self._clear_current_atomic()
        self._clear_cached_next()
        self.get_logger().warn(f"[supervision] abort current motion: {reason}")
        self.show_txt(f"supervision abort: {reason}")
        self._trace_event("supervision_abort", {"reason": reason})
        self._publish_stop_at_current_odom(reason)

        def replan_later():
            time.sleep(max(0.0, float(self._supervision_abort_replan_delay_s)))
            self._request_next_vla_with_retry("supervision abort replan")
        threading.Thread(target=replan_later, daemon=True).start()

    def _handle_supervision_action(self, action_info, plan_steps) -> bool:
        with self._atomic_lock:
            current = deepcopy(self._current_atomic_step)
        if current is None:
            return False
        if action_info is None:
            return True
        if action_info["x"] < 0.0:
            self._abort_current_motion("new action points backward")
            return True

        cur_dir = self._step_local_direction(current)
        if cur_dir is None:
            return True
        new_dir = action_info["direction"]
        delta = abs(self._normalize_angle(new_dir - cur_dir))
        delta_deg = delta * 180.0 / math.pi
        cur_deg = cur_dir * 180.0 / math.pi
        new_deg = new_dir * 180.0 / math.pi
        self.get_logger().info(
            f"[supervision] current_dir={cur_deg:.1f} new_dir={new_deg:.1f} "
            f"delta={delta_deg:.1f} x={action_info['x']:.3f} y={action_info['y']:.3f}"
        )
        self._trace_event(
            "supervision_action",
            {"current_dir_deg": cur_deg, "new_dir_deg": new_deg, "delta_deg": delta_deg, "info": action_info},
        )

        if abs(cur_deg) <= 45.0 and abs(new_deg) >= self._supervision_hard_deg:
            self._abort_current_motion(f"large side turn {new_deg:.1f}deg while current is forward")
            return True

        if delta_deg <= self._supervision_cache_deg:
            with self._atomic_lock:
                self._supervision_bad_count = 0
            self.get_logger().info(
                f"[supervision] aligned delta={delta_deg:.1f}deg, keep current atomic"
            )
            return True

        if delta_deg <= self._supervision_soft_deg:
            with self._atomic_lock:
                self._supervision_bad_count = 0
            self.get_logger().info(f"[supervision] soft mismatch delta={delta_deg:.1f}deg, ignore")
            return True

        if delta_deg <= self._supervision_hard_deg:
            with self._atomic_lock:
                self._supervision_bad_count += 1
                bad_count = self._supervision_bad_count
            if bad_count >= self._supervision_confirm_required:
                self._abort_current_motion(f"confirmed mismatch delta={delta_deg:.1f}deg count={bad_count}")
            else:
                self.get_logger().warn(f"[supervision] suspicious mismatch delta={delta_deg:.1f}deg count={bad_count}")
            return True

        self._abort_current_motion(f"hard mismatch delta={delta_deg:.1f}deg")
        return True

    def _dispatch_next_motion_step(self) -> bool:
        with self._motion_plan_lock:
            if len(self._motion_plan) == 0:
                self._motion_plan_active = False
                return False
            step = self._motion_plan.popleft()
            self._motion_plan_active = len(self._motion_plan) > 0
        dispatched = False
        if step["type"] == "yaw":
            self._clear_current_atomic()
            self._publish_yaw_step(step["yaw"], step["pts"])
            dispatched = True
        elif step["type"] == "xy":
            self._publish_xy_step(step)
            self._set_current_atomic_step(step)
            dispatched = True
        if dispatched:
            self._arm_action_done_timeout(step)
        return dispatched

    def _arm_action_done_timeout(self, step: dict):
        timeout_s = float(self.action_done_timeout_s)
        if timeout_s <= 0.0:
            return
        with self._motion_wait_lock:
            self._motion_wait_seq += 1
            wait_seq = self._motion_wait_seq

        def watchdog():
            time.sleep(timeout_s)
            with self._motion_wait_lock:
                if wait_seq != self._motion_wait_seq:
                    return
            with self._motion_plan_lock:
                self._motion_plan.clear()
                self._motion_plan_active = False
            self.get_logger().warn(
                f"action_done timeout after {timeout_s:.1f}s, request next vla; step={step.get('type')}"
            )
            self.show_txt('action_done timeout')
            result = self._request_next_vla('action_done timeout')
            if result != "success":
                self._request_next_vla_with_retry('action_done timeout retry')

        threading.Thread(target=watchdog, daemon=True).start()

    def _request_next_vla(self, reason: str):
        if not self.allow_request:
            return "blocked_task_end"
        if self.task_status != 'executing':
            return "blocked_task_end"
        with self.request_in_flight_lock:
            if self.request_in_flight:
                self.get_logger().info("request blocked: request already in flight")
                return "blocked_in_flight"
        self.show_txt(reason)
        images = self._collect_vla_images()
        if images is None:
            return "waiting_for_image"
        result = self.process_vla('None', images)
        if result == "success":
            self._last_vla_request_mono = time.monotonic()
        self.show_txt(json.dumps(result))
        return result

    def _replace_motion_plan(self, steps):
        with self._motion_plan_lock:
            self._motion_plan = deque(steps)
            self._motion_plan_active = len(self._motion_plan) > 0

    def _build_action_plan(self, action_array, pts: int):
        odom_msg, recv_mono = self._get_latest_odom_snapshot()
        if odom_msg is None or recv_mono is None:
            self.show_txt('No valid odom found for action plan')
            return []

        now_mono = time.monotonic()
        odom_age_s = float(now_mono - recv_mono)
        if odom_age_s > float(self.odom_fresh_timeout_s):
            self.show_txt('odom timestamp is too old')
            self._trace_event(
                "send_action_skip",
                {
                    "reason": "odom_too_old_plan",
                    "pts": pts,
                    "timesec": float(pts) / 1000.0,
                    "now_mono": float(now_mono),
                    "odom_recv_mono": float(recv_mono),
                    "odom_age_s": float(odom_age_s),
                    "odom_timeout_s": float(self.odom_fresh_timeout_s),
                    "odom_header_ns": self._header_to_ns(odom_msg.header),
                },
            )
            return []

        anchor = self._make_anchor_from_odom(odom_msg, recv_mono)
        accumulated_yaw = 0.0
        steps = []
        for action in action_array:
            x = float(action[0])
            y = float(action[1])
            yaw = float(action[2])
            if abs(x) < 1e-6 and abs(y) < 1e-6:
                if abs(yaw) < 1e-6:
                    continue
                yaw_step = self._normalize_angle(yaw)
                steps.append({"type": "yaw", "yaw": float(yaw_step), "pts": int(pts)})
                accumulated_yaw = self._normalize_angle(accumulated_yaw + yaw_step)
                continue
            if x < 0:
                self._trace_event(
                    "send_action_skip",
                    {"reason": "rel_x_negative", "pts": pts, "timesec": float(pts) / 1000.0, "rel_x": float(x), "rel_y": float(y)},
                )
                continue
            ref_yaw = self._normalize_angle(anchor["base_yaw"] + accumulated_yaw)
            abs_x = anchor["base_x"] + math.cos(ref_yaw) * x - math.sin(ref_yaw) * y
            abs_y = anchor["base_y"] + math.sin(ref_yaw) * x + math.cos(ref_yaw) * y
            yaw_goal = math.atan2(abs_y - anchor["base_y"], abs_x - anchor["base_x"])
            delta_yaw = self._normalize_angle(yaw_goal - ref_yaw)
            steps.append(
                {
                    "type": "xy",
                    "pts": int(pts),
                    "rel_x": float(x),
                    "rel_y": float(y),
                    "yaw": float(yaw),
                    "anchor_base_x": float(anchor["base_x"]),
                    "anchor_base_y": float(anchor["base_y"]),
                    "anchor_base_yaw": float(anchor["base_yaw"]),
                    "base_z": float(anchor["base_z"]),
                    "ref_yaw": float(ref_yaw),
                    "abs_x": float(abs_x),
                    "abs_y": float(abs_y),
                    "yaw_goal": float(yaw_goal),
                    "delta_yaw": float(delta_yaw),
                    "header": anchor["header"],
                    "odom_recv_mono": float(anchor["recv_mono"]),
                }
            )
        return steps

    def process_action_done(self, msg):
        if msg.data != 1:
            return
        self.get_logger().info(f"[replay] action_done req={self._current_request_id}")
        self._replay_action_done_event.set()
        with self._motion_wait_lock:
            self._motion_wait_seq += 1
        self._clear_current_atomic()
        self._clear_cached_next()
        if self._dispatch_next_motion_step():
            self.show_txt('action done -> next step')
            return
        result = self._request_next_vla('action done')
        if result != "success":
            self._request_next_vla_with_retry('action done retry')

    def test_magnetic_pitch(self, msg):
        angle = msg.data
        gap = self.gap_angle(angle)
        last_magnetic_pitch = self.magnetic_pitch
        while abs(gap) > 10:
            self.get_logger().info(f"gap: {-gap}, magnetic_pitch: {self.magnetic_pitch}")
            self.remote_angle_publisher.publish(Int32(data=int(-gap)))
            time.sleep(1)
            if self.magnetic_pitch == last_magnetic_pitch:
                self.get_logger().error(f"no magnetic pitch change, gap: {gap}")
                return
            last_magnetic_pitch = self.magnetic_pitch
            gap = self.gap_angle(angle)

    def gap_angle(self, angle):
        """计算与磁力计角度的差距"""
        gap = angle - self.magnetic_pitch
        if gap > 180.0:
            gap = 360.0 - gap
        elif gap < -180.0:
            gap = 360.0 + gap
        return gap
    # ws接收回调
    def ws_on_message(self, ws, message):
        # 回调处理ws接收到的消息
        self.show_txt('handle message')
        with self.request_in_flight_lock:
            self.request_in_flight = False
        try:
            recv_json = json.loads(message)
            if "response_text" in recv_json:
                response_text = str(recv_json["response_text"] or "").strip()
                self._last_response_text = response_text
                self._last_response_ts = time.monotonic()
                self._ignore_remote_message_input = True
                try:
                    # 给扬声器/显示用：必须是纯文本
                    self.remote_message_publisher.publish(String(data=response_text))
                finally:
                    self._ignore_remote_message_input = False
            if recv_json.get('status') != 'success':
                raise Exception(recv_json.get('message', message))
            if recv_json.get('id') != self.robot_id:
                raise Exception('wrong id: ' + recv_json.get('id'))
            pts = recv_json.get('pts')
            # 用 pts 生成 request_id，并发布给 ctrl_node 以便标记下游 twist 输出
            try:
                if pts is not None:
                    self._current_request_id = f"pts@{int(pts)}"
                    self.request_id_publisher.publish(String(data=self._current_request_id))
                    self._trace_event(
                        "request_id",
                        {"pts": int(pts), "request_id": self._current_request_id},
                        throttle_key="request_id",
                        throttle_hz=0,
                    )
            except Exception:
                self._current_request_id = None
            self._trace_event(
                "ws_rx",
                {
                    "id": recv_json.get("id"),
                    "pts": pts,
                    "task_status": recv_json.get("task_status"),
                    "angle": recv_json.get("angle", None),
                    "pixel_target": recv_json.get("pixel_target", None),
                    "action": recv_json.get("action", None),
                    "request_id": self._current_request_id,
                },
                throttle_key="ws_rx",
                throttle_hz=0,
            )
            continue_action = False
            motion_dispatched = False
            supervision_handled = False

            # 1) angle block (keep behavior; independent from pixel_target/action)
            try:
                angle = recv_json.get('angle')
                angle = float(angle)
                gap = self.gap_angle(angle)
                last_magnetic_pitch = self.magnetic_pitch
                while abs(gap) > 10:
                    self.get_logger().info(f"gap: {-gap}, magnetic_pitch: {self.magnetic_pitch}")
                    self.remote_angle_publisher.publish(Int32(data=int(-gap)))
                    time.sleep(1)
                    if self.magnetic_pitch == last_magnetic_pitch:
                        self.get_logger().error(f"no magnetic pitch change, gap: {gap}")
                        return
                    last_magnetic_pitch = self.magnetic_pitch
                    gap = self.gap_angle(angle)
            except Exception:
                angle = None

            # 2) pixel_target block (independent)
            pixel_target = recv_json.get('pixel_target')
            if pixel_target is not None and pts is not None:
                try:
                    json_send = {
                        'pts': int(pts),
                        'x': float(pixel_target[0]),
                        'y': float(pixel_target[1])
                    }
                    self.pixel_target_publisher.publish(String(data=json.dumps(json_send)))
                    continue_action = True
                except Exception as e:
                    self.get_logger().info(f'pixel_target error: {e}')

            # 3) action block (independent; do NOT rely on exceptions)
            action_array = recv_json.get('action')
            if action_array is not None and pts is not None:
                try:
                    action_info = self._extract_first_action_info(action_array)
                    if self._is_atomic_active():
                        plan_steps = []
                        if action_info is None or action_info.get('x', 0.0) >= 0.0:
                            plan_steps = self._build_action_plan(action_array, int(pts))
                        self._handle_supervision_action(action_info, plan_steps)
                        continue_action = True
                        supervision_handled = True
                    else:
                        plan_steps = self._build_action_plan(action_array, int(pts))
                        if len(plan_steps) > 0:
                            self._replace_motion_plan(plan_steps)
                            self._dispatch_next_motion_step()
                            continue_action = True
                            motion_dispatched = True
                except Exception as e:
                    self.get_logger().info(f'action error: {e}')
            self.task_status = recv_json.get('task_status')
            if self.task_status == 'executing':
                self.allow_request = True
            else:
                self.allow_request = False
                self._clear_current_atomic()
                self._clear_cached_next()

            if (not self.allow_request) or self.task_status != 'executing' or (not continue_action):
                return

            if supervision_handled:
                return

            if motion_dispatched:
                return

            if self.task_status == 'executing' and continue_action:
                with self._motion_plan_lock:
                    has_pending_motion = self._motion_plan_active or len(self._motion_plan) > 0
                if has_pending_motion:
                    return
                result = self._request_next_vla("ws continue")
                if result != "success":
                    self._request_next_vla_with_retry("ws continue retry")
            self.get_logger().info(f"Websocket成功接收: {message}")
        except Exception as e:
            self.show_txt('error: ' + str(e))
            self.get_logger().error(f"ws_on_message解析异常: {str(e)}, 原始消息: {message}")

    def ws_on_error(self, ws, error):
        with self.request_in_flight_lock:
            self.request_in_flight = False
        self.get_logger().error(f"Websocket发生错误: {str(error)}")

    def ws_on_close(self, ws, close_status_code, close_msg):
        with self.request_in_flight_lock:
            self.request_in_flight = False
        self.get_logger().warn(f"Websocket已关闭 close_status={close_status_code}, close_msg={close_msg}")
        # 在独立线程中延迟重连，避免阻塞
        def reconnect():
            time.sleep(2)  # 等待2秒后重连
            if not (self.ws and self.ws.sock and self.ws.sock.connected):
                self.get_logger().info("尝试重新连接 WebSocket...")
                self.connect_websocket()
        threading.Thread(target=reconnect, daemon=True).start()

    def ws_on_open(self, ws):
        self.get_logger().info("Websocket已连接(open)")

    def send_action(self, x: float, y: float, yaw: float, pts: int):
        if self.block_motion:
            self.get_logger().info(
                f"motion blocked: x={x}, y={y}, yaw={yaw}, pts={pts}"
            )
            return
        if abs(x) < 1e-6 and abs(y) < 1e-6:
            if abs(yaw) < 1e-6:
                return
            # 统一语义：/robot/remote_angle 发布“有符号相对旋转角(度)”，范围 [-180, 180]
            yaw_wrapped = (float(yaw) + math.pi) % (2.0 * math.pi) - math.pi
            angle = yaw_wrapped * 180.0 / math.pi
            self._trace_event(
                "send_action_yaw_only",
                {"pts": pts, "request_id": self._current_request_id, "yaw_rad": float(yaw), "angle_deg": float(angle)},
            )
            self.remote_angle_publisher.publish(Int32(data=int(angle)))
        else:
            # Keep pts/timesec only for trace correlation; do NOT use it for odom freshness gating.
            timesec = float(pts) / 1000.0
            lastest_odom = None
            lastest_odom_recv_mono = None
            now_mono = time.monotonic()

            # Prefer latest odom; avoid cross-timebase "odom_time <= timesec" matching.
            with self.odom_lock:
                if len(self.odom_deque) > 0:
                    lastest_odom, lastest_odom_recv_mono = self.odom_deque[-1]

            if lastest_odom is None or lastest_odom_recv_mono is None:
                self.show_txt('No valid odom found for time')
                self._trace_event(
                    "send_action_skip",
                    {
                        "reason": "no_valid_odom",
                        "pts": pts,
                        "timesec": float(timesec),
                        "now_mono": float(now_mono),
                        "odom_recv_mono": None,
                    },
                )
                return

            odom_age_s = float(now_mono - float(lastest_odom_recv_mono))
            if odom_age_s > float(self.odom_fresh_timeout_s):
                self.show_txt('odom timestamp is too old')
                self._trace_event(
                    "send_action_skip",
                    {
                        "reason": "odom_too_old",
                        "pts": pts,
                        "timesec": float(timesec),
                        "now_mono": float(now_mono),
                        "odom_recv_mono": float(lastest_odom_recv_mono),
                        "odom_age_s": float(odom_age_s),
                        "odom_timeout_s": float(self.odom_fresh_timeout_s),
                        "odom_header_ns": self._header_to_ns(lastest_odom.header) if lastest_odom else None,
                    },
                )
                return

            if lastest_odom is not None:
                base_x = lastest_odom.pose.pose.position.x
                base_y = lastest_odom.pose.pose.position.y
                q = lastest_odom.pose.pose.orientation
                # 从四元数计算 yaw 角
                # 使用公式: yaw = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2))
                base_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                rel_x = x
                rel_y = y
                if rel_x < 0:
                    print(f'rel_x: {rel_x}, rel_y: {rel_y}', 'point at back of robot skip')
                    self._trace_event(
                        "send_action_skip",
                        {"reason": "rel_x_negative", "pts": pts, "timesec": float(timesec), "rel_x": float(rel_x), "rel_y": float(rel_y)},
                    )
                    return
                abs_x = base_x + np.cos(base_yaw) * rel_x - np.sin(base_yaw) * rel_y
                abs_y = base_y + np.sin(base_yaw) * rel_x + np.cos(base_yaw) * rel_y
                yaw_goal = math.atan2(abs_y - base_y, abs_x - base_x)
                delta_yaw = yaw_goal - base_yaw
                # wrap to [-pi, pi]
                delta_yaw = (delta_yaw + math.pi) % (2.0 * math.pi) - math.pi
                self._trace_event(
                    "send_action_xy",
                    {
                        "pts": pts,
                        "request_id": self._current_request_id,
                        "timesec": float(timesec),
                        "now_mono": float(now_mono),
                        "odom_recv_mono": float(lastest_odom_recv_mono),
                        "odom_age_s": float(odom_age_s),
                        "rel_x": float(rel_x),
                        "rel_y": float(rel_y),
                        "yaw_rad": float(yaw),
                        "base_x": float(base_x),
                        "base_y": float(base_y),
                        "base_yaw": float(base_yaw),
                        "abs_x": float(abs_x),
                        "abs_y": float(abs_y),
                        "yaw_goal": float(yaw_goal),
                        "delta_yaw": float(delta_yaw),
                        "delta_yaw_deg": float(delta_yaw * 180.0 / math.pi),
                    },
                    header=lastest_odom.header,
                )

                self._publish_remote_goal_with_source(
                    source="send_action_xy",
                    header=lastest_odom.header,
                    x=abs_x,
                    y=abs_y,
                    z=lastest_odom.pose.pose.position.z,
                    pts=pts,
                    request_id=self._current_request_id,
                    rel_x=rel_x,
                    rel_y=rel_y,
                    base_x=base_x,
                    base_y=base_y,
                    base_yaw=base_yaw,
                    ref_yaw=base_yaw,
                    yaw_goal=yaw_goal,
                )
                self.show_txt(f'Goal sent: ({abs_x:.2f}, {abs_y:.2f})')

    def call_api(self, task, images):
        # 调用API进行推理
        with self.request_in_flight_lock:
            if self.request_in_flight:
                self.get_logger().info("request blocked: request already in flight")
                return "blocked_in_flight"
        maxtime = max(self.image_timestamps.values()) if self.image_timestamps else 0
        try:
            # 构建请求数据
            data = {
                'id': self.robot_id,
                'task': task,
                'pts': int(maxtime * 1000),
                'images': {}
            }
            for key, value in images.items():
                data['images'][key] = base64.b64encode(value).decode('utf-8')
            # 将数据转换为JSON字符串
            json_data = json.dumps(data)
            # 发送数据
            try:
                if self.ws and self.ws.sock and self.ws.sock.connected:
                    self.ws.send(json_data)
                    with self.request_in_flight_lock:
                        self.request_in_flight = True
                    return "success"
                else:
                    self.get_logger().warn('Websocket未连接，尝试重连')
                    self.connect_websocket()
                    time.sleep(0.5)
                    if self.ws and self.ws.sock and self.ws.sock.connected:
                        self.ws.send(json_data)
                        with self.request_in_flight_lock:
                            self.request_in_flight = True
                        return "success"
                    else:
                        return "error"
            except Exception as e:
                # 如果连接断开，尝试重连一次
                self.get_logger().warn(f'Websocket连接断开，尝试重连: {str(e)}')
                try:
                    if self.ws:
                        self.ws.close()
                except Exception:
                    pass
                # 重新连接
                self.connect_websocket()
                # 等待连接建立
                time.sleep(0.5)
                if self.ws and self.ws.sock and self.ws.sock.connected:
                    self.ws.send(json_data)
                    with self.request_in_flight_lock:
                        self.request_in_flight = True
                    return "success"
                else:
                    self.get_logger().error('Websocket重连失败')
                    return "error"
        except Exception as e:
            self.get_logger().error(f'调用API失败: {str(e)}')
            return "error"

    def show_txt(self, txt):
        self.inference_result_publisher.publish(String(data=txt))

    def process_vla(self, task, images):
        # 保险：自动续环请求(task == 'None')必须受 allow_request 统一开关控制
        if (not self.allow_request) and task == 'None':
            self.get_logger().info("request blocked: task ended")
            return "blocked"
        if len(task) == 0:
            return self.call_api('None', images)
        else:
            return self.call_api(task, images)

    def _collect_vla_images(self):
        keys = ['front_1', 'camera_1', 'camera_2', 'camera_3', 'camera_4']
        if any(self.image_map.get(k) is None for k in keys):
            self.show_txt('waiting for image')
            return None
        return {
            'front_1': self.image_map['front_1'],
            'camera_1': self.image_map['camera_1'],
            'camera_2': self.image_map['camera_2'],
            'camera_3': self.image_map['camera_3'],
            'camera_4': self.image_map['camera_4']
        }

    def on_remote_message_input(self, msg: String):
        # 忽略本节点从ws_on_message里publish出来的response_text，避免循环
        if self._ignore_remote_message_input:
            return

        task = (msg.data or "").strip()
        if not task:
            return
        # 兜底：如果这条就是刚刚服务器回的response_text（且在时间窗内），直接忽略，避免回环
        now = time.monotonic()
        if self._last_response_text and task == self._last_response_text and (now - self._last_response_ts) < self._response_filter_window_s:
            return

        images = self._collect_vla_images()
        if images is None:
            return

        # 用topic里收到的文本当task，触发一次推理请求（最终走call_api）
        result = self.process_vla(task, images)
        self.show_txt(json.dumps(result))

    def process_cmd(self, msg):
        print(f"收到命令: {msg.data}")
        self.show_txt('handle command')
        try:
            if msg.data.split(':')[0] == 'vla':
                keys = ['front_1', 'camera_1', 'camera_2', 'camera_3', 'camera_4']
                if any(self.image_map.get(k) is None for k in keys):
                    self.show_txt('waiting for image')
                    return
                images = {
                    'front_1': self.image_map['front_1'],
                    'camera_1': self.image_map['camera_1'],
                    'camera_2': self.image_map['camera_2'],
                    'camera_3': self.image_map['camera_3'],
                    'camera_4': self.image_map['camera_4']
                }
                result = self.process_vla(msg.data.split(':')[1], images)
                self.show_txt(json.dumps(result))
            elif msg.data.split(':')[0] == 'stop':
                keys = ['front_1', 'camera_1', 'camera_2', 'camera_3', 'camera_4']
                if any(self.image_map.get(k) is None for k in keys):
                    self.show_txt('waiting for image')
                    return
                images = {
                    'front_1': self.image_map['front_1'],
                    'camera_1': self.image_map['camera_1'],
                    'camera_2': self.image_map['camera_2'],
                    'camera_3': self.image_map['camera_3'],
                    'camera_4': self.image_map['camera_4']
                }
                result = self.process_vla('stop', images)
                self.show_txt(json.dumps(result))
            elif msg.data.split(':')[0] == 'test':
                self.send_action(1.0, -0.2, 0.0, int(self.image_timestamps['camera_1'] * 1000))
                self.send_action(2.0, -0.4, 0.0, int(self.image_timestamps['camera_1'] * 1000))
                self.send_action(3.0, -0.6, 0.0, int(self.image_timestamps['camera_1'] * 1000))
            elif msg.data.split(':')[0] == 'replay_stop':
                self.stop_local_replay()
                self.show_txt('replay_stop')
            elif msg.data.split(':')[0] == 'replay':
                file_path = self.replay_default_file
                if len(msg.data.split(':')) > 1 and msg.data.split(':')[1]:
                    file_path = msg.data.split(':', 1)[1].strip()
                self.start_local_replay(file_path)
                self.show_txt(f'replay:{file_path}')
            else:
                self.show_txt('error')
        except Exception as e:
            self.get_logger().error(f'处理命令失败: {str(e)}')
            self.show_txt('error')

    def start_local_replay(self, file_path: str):
        try:
            file_path = (file_path or "").strip()
            if not file_path:
                self.get_logger().error("replay file path is empty")
                return
            # Reset ws-related request state to avoid interference with local replay.
            self.allow_request = False
            self.task_status = 'idle'
            with self.request_in_flight_lock:
                self.request_in_flight = False

            if self.replay_running:
                self.stop_local_replay()

            self.replay_running = True
            self.replay_stop_flag = False
            self._reset_replay_anchor()

            def _replay_worker():
                try:
                    with open(file_path, 'r', encoding='utf-8') as f:
                        for line in f:
                            if self.replay_stop_flag:
                                break
                            line = line.strip()
                            if not line:
                                continue
                            try:
                                step = json.loads(line)
                            except Exception:
                                continue
                            pts = int(step.get("pts", 0))
                            self._execute_replay_step(step, pts)
                except Exception as e:
                    self.get_logger().error(f"[replay] worker error: {e}")
                finally:
                    self.replay_running = False
                    self.get_logger().info("[replay] worker finished")

            self.replay_thread = threading.Thread(target=_replay_worker, daemon=True)
            self.replay_thread.start()
            self.get_logger().info(f"[replay] started file={file_path}")
        except Exception as e:
            self.get_logger().error(f"start_local_replay error: {e}")

    def stop_local_replay(self):
        self.replay_stop_flag = True
        self.replay_running = False
        self.get_logger().info("[replay] stop requested")

    def _execute_replay_step(self, step, pts):
        t = step.get("type")
        self.get_logger().info(f"[replay] step pts={pts} step={json.dumps(step, ensure_ascii=False)}")

        if t == "sleep":
            dt = float(step.get("dt", 0.0))
            if dt <= 0.0:
                return
            self.get_logger().info(f"[replay] sleep dt={dt:.3f}s")
            end = time.monotonic() + dt
            while time.monotonic() < end:
                if self.replay_stop_flag:
                    return
                time.sleep(min(0.1, max(0.0, end - time.monotonic())))
            return

        if t == "yaw":
            yaw = float(step.get("yaw", 0.0))
            self._ensure_replay_anchor()
            yaw_step = self._normalize_angle(yaw)
            self._replay_accumulated_yaw = self._normalize_angle(self._replay_accumulated_yaw + yaw_step)
            self._replay_action_done_event.clear()
            self._publish_yaw_step(yaw_step, pts)
            self._wait_replay_action_done()
            return

        if t == "xy":
            x = float(step.get("x", 0.0))
            y = float(step.get("y", 0.0))
            yaw = float(step.get("yaw", 0.0))
            xy_step = self._build_replay_xy_step(x, y, yaw, pts)
            if xy_step is not None:
                self._replay_action_done_event.clear()
                self._publish_xy_step(xy_step)
                self._wait_replay_action_done()
            return

        self.get_logger().warn(f"unknown replay step type: {t}")

    def process_raw_image(self, msg):
        if msg.header.frame_id == 'stitch':
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            _, encoded_img = cv2.imencode('.jpg', img)
            self.image_map['front_1'] = encoded_img.tobytes()
            if self.image_timestamps.get('front_1') is not None and msg.header.stamp.sec != int(self.image_timestamps['front_1']):
                self.stitch_filter_publisher.publish(CompressedImage(data=encoded_img.tobytes(), header=msg.header))
            self.image_timestamps['front_1'] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def process_image(self, msg):
        if msg.header.frame_id == 'front_1':
            return
        if 'camera' in msg.header.frame_id or 'front' in msg.header.frame_id:
            self.image_map[msg.header.frame_id] = msg.data
            # 存储时间戳
            if self.image_timestamps.get(msg.header.frame_id) is not None and msg.header.stamp.sec != int(self.image_timestamps[msg.header.frame_id]):
                self.camera_pubmap[msg.header.frame_id].publish(msg)
            self.image_timestamps[msg.header.frame_id] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        else:
            self.image_map['navi'] = msg.data
            # 存储导航图像时间戳
            self.image_timestamps['navi'] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def process_odom(self, msg):
        recv_mono = time.monotonic()
        with self.odom_lock:
            self.odom_deque.append((msg, recv_mono))
        # Log odom at a reduced rate (default 10Hz)
        try:
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        except Exception:
            yaw = None
        self._trace_event(
            "odom",
            {
                "x": float(msg.pose.pose.position.x),
                "y": float(msg.pose.pose.position.y),
                "z": float(msg.pose.pose.position.z),
                "yaw": float(yaw) if yaw is not None else None,
                "vx": float(msg.twist.twist.linear.x),
                "vy": float(msg.twist.twist.linear.y),
                "wz": float(msg.twist.twist.angular.z),
                "recv_mono": float(recv_mono),
            },
            header=msg.header,
            throttle_key="odom",
            throttle_hz=self._trace_odom_hz,
        )

def main():
    # 初始化ROS2节点
    rclpy.init()
    node = InferenceNode()
    rclpy.spin(node)

if __name__ == "__main__":
    main()
