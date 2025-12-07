#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
第 1 部分：ROS1 → ZMQ
- 订阅 Realman AIO 的各个 ROS1 topic
- 把解码后的 numpy 向量 / 图像通过 ZMQ PUB 发出去
- 不依赖 robot.py，也不依赖新的 ZMQ Node 类
"""

import time
from typing import Dict

import cv2
import numpy as np
import zmq
import pickle
import rospy

from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry

import logging_mp
from robodriver_robot_realman_aio_ros1.node import NODE_CONFIG

logger = logging_mp.get_logger(__name__)

CONNECT_TIMEOUT_FRAME = 10


class RealmanRos1ZmqBridge:
    def __init__(
        self,
        zmq_endpoint: str = "tcp://*:6000",
        zmq_bind: bool = True,
        leader_joint_topics: Dict[str, Dict[str, str]] = NODE_CONFIG["leader_joint_topics"],
        follower_joint_topics: Dict[str, Dict[str, str]] = NODE_CONFIG["follower_joint_topics"],
        camera_topics: Dict[str, Dict[str, str]] = NODE_CONFIG["camera_topics"],
    ):

        self.ctx = zmq.Context.instance()
        self.socket = self.ctx.socket(zmq.PUB)

        if zmq_bind:
            self.socket.bind(zmq_endpoint)
            logger.info(f"[ZMQ Bridge] PUB bind at {zmq_endpoint}")
        else:
            self.socket.connect(zmq_endpoint)
            logger.info(f"[ZMQ Bridge] PUB connect to {zmq_endpoint}")


        rospy.init_node("realman_ros1_zmq_bridge", anonymous=False)

        self.leader_joint_cfgs = leader_joint_topics or {}
        self.follower_joint_cfgs = follower_joint_topics or {}
        self.camera_cfgs = camera_topics or {}

        if not self.leader_joint_cfgs:
            raise RuntimeError("leader_joint_topics is empty")
        if not self.follower_joint_cfgs:
            raise RuntimeError("follower_joint_topics is empty")

 
        self.recv_images = {}
        self.recv_follower = {}
        self.recv_leader = {}

        for comp_name, cfg in self.follower_joint_cfgs.items():
            topic = cfg["topic"]
            msg_name = cfg.get("msg", "JointState")

            if msg_name == "JointState":
                msg_cls = JointState
                cb = lambda msg, cname=comp_name: self._joint_callback_follower(cname, msg)
            elif msg_name == "Pose":
                msg_cls = Pose
                cb = lambda msg, cname=comp_name: self._pose_callback_follower(cname, msg)
            elif msg_name == "PoseStamped":
                msg_cls = PoseStamped
                cb = lambda msg, cname=comp_name: self._pose_stamped_callback_follower(cname, msg)
            elif msg_name == "Odometry":
                msg_cls = Odometry
                cb = lambda msg, cname=comp_name: self._odom_callback_follower(cname, msg)
            else:
                raise RuntimeError(f"Unsupported follower msg type: {msg_name}")

            rospy.Subscriber(topic, msg_cls, cb, queue_size=10)
            logger.info(f"[Bridge] Follower sub '{comp_name}' @ {topic} ({msg_name})")


        for comp_name, cfg in self.leader_joint_cfgs.items():
            topic = cfg["topic"]
            msg_name = cfg.get("msg", "JointState")

            if msg_name == "JointState":
                msg_cls = JointState
                cb = lambda msg, cname=comp_name: self._joint_callback_leader(cname, msg)
            elif msg_name == "Pose":
                msg_cls = Pose
                cb = lambda msg, cname=comp_name: self._pose_callback_leader(cname, msg)
            elif msg_name == "PoseStamped":
                msg_cls = PoseStamped
                cb = lambda msg, cname=comp_name: self._pose_stamped_callback_leader(cname, msg)
            elif msg_name == "Odometry":
                msg_cls = Odometry
                cb = lambda msg, cname=comp_name: self._odom_callback_leader(cname, msg)
            else:
                raise RuntimeError(f"Unsupported leader msg type: {msg_name}")

            rospy.Subscriber(topic, msg_cls, cb, queue_size=10)
            logger.info(f"[Bridge] Leader sub '{comp_name}' @ {topic} ({msg_name})")


        for cam_name, cfg in self.camera_cfgs.items():
            topic = cfg["topic"]
            msg_name = cfg.get("msg", "Image")

            if msg_name != "Image":
                raise RuntimeError(f"Unsupported camera msg type: {msg_name}")

            rospy.Subscriber(
                topic,
                Image,
                lambda msg, cname=cam_name: self._image_callback(cname, msg),
                queue_size=10,
            )
            logger.info(f"[Bridge] Camera '{cam_name}' @ {topic} ({msg_name})")

        logger.info("[Bridge] ROS1 → ZMQ READY")


    def _send_zmq(self, topic: str, payload: dict):
        try:
            wire = pickle.dumps(payload, protocol=pickle.HIGHEST_PROTOCOL)
            self.socket.send_multipart([topic.encode("utf-8"), wire])
        except Exception as e:
            logger.error(f"[Bridge] ZMQ send error on topic={topic}: {e}")

    @staticmethod
    def _stamp_to_sec(msg):
        header = getattr(msg, "header", None)
        stamp = getattr(header, "stamp", None)
        if stamp is None:
            return time.time()
        return stamp.secs + stamp.nsecs * 1e-9

    def _image_callback(self, cam_name: str, msg: Image):
        try:
            data = np.frombuffer(msg.data, dtype=np.uint8)
            h, w = msg.height, msg.width
            encoding = msg.encoding.lower()

            frame = None
            try:
                if encoding == "bgr8":
                    frame = data.reshape((h, w, 3))
                    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                elif encoding == "rgb8":
                    frame = data.reshape((h, w, 3))
                elif encoding in ["jpeg", "jpg", "png", "bmp", "webp"]:
                    frame = cv2.imdecode(data, cv2.IMREAD_COLOR)
            except Exception as e:
                logger.error(f"[Bridge] Image decode error ({encoding}): {e}")

            if frame is None:
                return

            # 调试缓存
            self.recv_images[cam_name] = frame

            payload = {
                "kind": "camera",
                "name": cam_name,
                "timestamp": self._stamp_to_sec(msg),
                "frame": frame,
            }
            topic = f"camera/{cam_name}"
            self._send_zmq(topic, payload)

        except Exception as e:
            logger.error(f"[Bridge] Image callback error ({cam_name}): {e}")


    def _joint_callback_follower(self, comp_name: str, msg: JointState):
        try:
            vec = np.array(msg.position, dtype=float)
            self.recv_follower[comp_name] = vec
            payload = {
                "kind": "follower_joint",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"follower/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] Joint callback error (follower:{comp_name}): {e}")

    def _joint_callback_leader(self, comp_name: str, msg: JointState):
        try:
            vec = np.array(msg.position, dtype=float)
            self.recv_leader[comp_name] = vec
            payload = {
                "kind": "leader_joint",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"leader/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] Joint callback error (leader:{comp_name}): {e}")



    def _pose_to_vec(self, pose: Pose):
        return np.array(
            [
                pose.position.x,
                pose.position.y,
                pose.position.z,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ],
            dtype=float,
        )

    def _pose_callback_follower(self, comp_name: str, msg: Pose):
        try:
            vec = self._pose_to_vec(msg)
            self.recv_follower[comp_name] = vec
            payload = {
                "kind": "follower_pose",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"follower/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] Pose callback error (follower:{comp_name}): {e}")

    def _pose_callback_leader(self, comp_name: str, msg: Pose):
        try:
            vec = self._pose_to_vec(msg)
            self.recv_leader[comp_name] = vec
            payload = {
                "kind": "leader_pose",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"leader/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] Pose callback error (leader:{comp_name}): {e}")

    def _pose_stamped_callback_follower(self, comp_name: str, msg: PoseStamped):
        try:
            vec = self._pose_to_vec(msg.pose)
            self.recv_follower[comp_name] = vec
            payload = {
                "kind": "follower_pose",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"follower/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] PoseStamped callback error (follower:{comp_name}): {e}")

    def _pose_stamped_callback_leader(self, comp_name: str, msg: PoseStamped):
        try:
            vec = self._pose_to_vec(msg.pose)
            self.recv_leader[comp_name] = vec
            payload = {
                "kind": "leader_pose",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"leader/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] PoseStamped callback error (leader:{comp_name}): {e}")



    def _odom_to_vec(self, msg: Odometry):
        return np.array(
            [
                # position
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z,
                # orientation
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w,
                # linear velocity
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y,
                msg.twist.twist.linear.z,
                # angular velocity
                msg.twist.twist.angular.x,
                msg.twist.twist.angular.y,
                msg.twist.twist.angular.z,
            ],
            dtype=float,
        )

    def _odom_callback_follower(self, comp_name: str, msg: Odometry):
        try:
            vec = self._odom_to_vec(msg)
            self.recv_follower[comp_name] = vec
            payload = {
                "kind": "follower_odom",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"follower/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] Odometry callback error (follower:{comp_name}): {e}")

    def _odom_callback_leader(self, comp_name: str, msg: Odometry):
        try:
            vec = self._odom_to_vec(msg)
            self.recv_leader[comp_name] = vec
            payload = {
                "kind": "leader_odom",
                "name": comp_name,
                "timestamp": self._stamp_to_sec(msg),
                "values": vec,
            }
            topic = f"leader/{comp_name}"
            self._send_zmq(topic, payload)
        except Exception as e:
            logger.error(f"[Bridge] Odometry callback error (leader:{comp_name}): {e}")


def main():
    bridge = RealmanRos1ZmqBridge()
    logger.info("RealmanRos1ZmqBridge running ...")
    rospy.spin()
    logger.info("RealmanRos1ZmqBridge stopped.")


if __name__ == "__main__":
    main()
