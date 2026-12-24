#!/usr/bin/env python3
"""Minimal MAVROS position-control bridge for running Air Bumper in PX4 SITL.

The upstream air_bumper repository leaves the PX4 flight-controller bridge as a
user-supplied slot ("# your_own_px4_control_module"). This helper bridges:
  - Service  <ns>/engage          (std_srvs/Empty)        -> takeoff trigger
  - Sub      <ns>/move_act        (air_bumper/activity_pose)
  - Pub      <ns>/action_confrim  (air_bumper/confirmation) [upstream spelling]
  - Pub      <ns>/mavros/setpoint_position/local (geometry_msgs/PoseStamped)
"""

import math
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ParamValue, State
from mavros_msgs.srv import ParamSet
from std_srvs.srv import Empty, EmptyResponse
from air_bumper.msg import activity_pose, confirmation


class MavrosBridge:
    def __init__(self):
        self.takeoff_alt = rospy.get_param("~takeoff_alt", 1.5)
        self.goal_tol = rospy.get_param("~goal_tol", 0.30)

        self.state = State()
        self.local_pose = None
        self.engaged = False
        self.takeoff_done = False

        self.target_pose = PoseStamped()
        self.target_pose.header.frame_id = "map"
        self.target_pose.pose.position.z = self.takeoff_alt
        self.target_pose.pose.orientation.w = 1.0

        self.active_cmd = None
        self.active_key = None
        self.confirmed_key = None
        self.params_configured = False

        self.state_sub = rospy.Subscriber("mavros/state", State, self.state_cb, queue_size=1)
        self.pose_sub = rospy.Subscriber(
            "mavros/local_position/pose", PoseStamped, self.pose_cb, queue_size=1
        )
        self.move_sub = rospy.Subscriber("move_act", activity_pose, self.move_cb, queue_size=2)

        self.sp_pub = rospy.Publisher("mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.confirm_pub = rospy.Publisher("action_confrim", confirmation, queue_size=5)
        self.engage_srv = rospy.Service("engage", Empty, self.engage_cb)

    def state_cb(self, msg):
        self.state = msg

    def pose_cb(self, msg):
        self.local_pose = msg

    def engage_cb(self, _req):
        if not self.engaged:
            rospy.loginfo("mavros_bridge: engage received, climbing to %.2f m", self.takeoff_alt)
            self.engaged = True
            if self.local_pose is not None:
                self.target_pose.pose.position.x = self.local_pose.pose.position.x
                self.target_pose.pose.position.y = self.local_pose.pose.position.y
            self.target_pose.pose.position.z = self.takeoff_alt
        return EmptyResponse()

    def move_cb(self, msg):
        p = msg.tgt_pose.pose.position
        key = (msg.header, msg.type, round(p.x, 2), round(p.y, 2), round(p.z, 2))
        if key != self.active_key:
            rospy.loginfo(
                "mavros_bridge: new target #%d (%s) -> (%.2f, %.2f, %.2f)",
                msg.header,
                msg.type,
                p.x,
                p.y,
                p.z,
            )
            self.active_key = key
            self.active_cmd = msg

    def configure_px4_params(self):
        try:
            rospy.wait_for_service("mavros/param/set", timeout=2.0)
            set_param = rospy.ServiceProxy("mavros/param/set", ParamSet)
            for name, val in (("COM_RCL_EXCEPT", 4), ("NAV_RCL_ACT", 0)):
                res = set_param(param_id=name, value=ParamValue(integer=val, real=0.0))
                rospy.loginfo("mavros_bridge: set %s=%d (success=%s)", name, val, res.success)
            self.params_configured = True
        except Exception as exc:
            rospy.logwarn_throttle(5.0, "mavros_bridge: waiting to set PX4 params: %s", exc)

    def distance_to_target(self):
        if self.local_pose is None:
            return float("inf")
        cur = self.local_pose.pose.position
        tgt = self.target_pose.pose.position
        return math.sqrt(
            (cur.x - tgt.x) ** 2 + (cur.y - tgt.y) ** 2 + (cur.z - tgt.z) ** 2
        )

    def spin(self):
        rate = rospy.Rate(20.0)
        rospy.loginfo("mavros_bridge: started in namespace %s", rospy.get_namespace())

        while not rospy.is_shutdown():
            if self.state.connected and not self.params_configured:
                self.configure_px4_params()

            if not self.engaged:
                if self.local_pose is not None:
                    self.target_pose.pose.position.x = self.local_pose.pose.position.x
                    self.target_pose.pose.position.y = self.local_pose.pose.position.y
                    self.target_pose.pose.position.z = self.takeoff_alt
            elif not self.takeoff_done:
                if self.local_pose is not None and self.local_pose.pose.position.z >= self.takeoff_alt - 0.25:
                    rospy.loginfo("mavros_bridge: takeoff altitude reached, accepting move_act targets")
                    self.takeoff_done = True
            elif self.active_cmd is not None:
                p = self.active_cmd.tgt_pose.pose.position
                self.target_pose.pose.position.x = p.x
                self.target_pose.pose.position.y = p.y
                self.target_pose.pose.position.z = p.z

                if (
                    self.active_key != self.confirmed_key
                    and self.distance_to_target() <= self.goal_tol
                ):
                    ack = confirmation()
                    ack.confheader = self.active_cmd.header
                    ack.name = self.active_cmd.type
                    ack.done = 1
                    ack.info = "reached"
                    self.confirm_pub.publish(ack)
                    self.confirmed_key = self.active_key
                    rospy.loginfo(
                        "mavros_bridge: confirmed target #%d (%s)",
                        ack.confheader,
                        ack.name,
                    )

            self.target_pose.header.stamp = rospy.Time.now()
            self.sp_pub.publish(self.target_pose)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("mavros_bridge")
    MavrosBridge().spin()
