#!/usr/bin/env python3
"""Minimal PX4 control module for the original Air Bumper SITL demo (ROS 1).

Air Bumper's README leaves "your own PX4 control module" to the user (e.g. px4ctrl).
This node is our small stand-in. It is NOT part of the upstream code.

Interface expected by air_bumper_node (all in the vehicle namespace, e.g. /iris_0):
  - sub  move_act        (air_bumper/activity_pose): target position + type
                          ("pass_by" = waypoint, "crash" = collision reaction)
  - pub  action_confrim  (air_bumper/confirmation): sent ONCE when a target is reached,
                          with confheader = the command's header (air_bumper_node resets
                          its counters to 0 on every crash, so headers are not monotonic)
  - srv  engage          (std_srvs/Empty): air_bumper_node calls it after OFFBOARD + arm

Behaviour:
  - Streams mavros/setpoint_position/local from startup, so PX4 accepts OFFBOARD
    (air_bumper_node switches mode and arms by itself when sim_flg = true).
  - engage -> take off to ~takeoff_alt above the start point.
  - "pass_by": the setpoint moves toward the target at ~cruise_speed (at most
    ~max_lead metres ahead of the drone), so impacts happen at a known speed.
  - "crash": the setpoint jumps straight to the reaction position (the paper sends
    the recovery position directly to the PX4 position controller, Sec. V-A).
  - Yaw is held at ~yaw (default 0). imu_detection publishes the collision direction
    in the body frame and air_bumper_node uses it as a world direction, which is only
    correct while yaw = 0.
"""
import math

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ParamValue, State
from mavros_msgs.srv import ParamSet
from std_srvs.srv import Empty, EmptyResponse

from air_bumper.msg import activity_pose, confirmation

IDLE, TAKEOFF, FOLLOW = "IDLE", "TAKEOFF", "FOLLOW"


class Px4Bridge:
    def __init__(self):
        self.rate_hz = rospy.get_param("~rate", 30.0)
        self.takeoff_alt = rospy.get_param("~takeoff_alt", 1.5)
        self.takeoff_speed = rospy.get_param("~takeoff_speed", 0.8)
        self.cruise_speed = rospy.get_param("~cruise_speed", 1.0)
        self.max_lead = rospy.get_param("~max_lead", 1.0)
        self.reach_tol = rospy.get_param("~reach_tol", 0.15)
        self.yaw = rospy.get_param("~yaw", 0.0)
        # PX4 parameters for flying SITL without an RC transmitter or a GCS
        self.px4_params = rospy.get_param(
            "~px4_params", {"NAV_RCL_ACT": 0, "COM_RCL_EXCEPT": 4, "NAV_DLL_ACT": 0})

        self.state = State()
        self.pos = None                 # np.array([x, y, z]) from local_position/pose
        self.carrot = None              # current setpoint
        self.mode = IDLE
        self.latest_cmd = None          # last activity_pose with a non-empty type
        self.active_key = None          # (header, type, x, y, z) of the command being flown
        self.active_target = None
        self.active_type = None
        self.confirmed = False

        self.sp_pub = rospy.Publisher("mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.conf_pub = rospy.Publisher("action_confrim", confirmation, queue_size=10)
        rospy.Subscriber("mavros/state", State, self.state_cb, queue_size=1)
        rospy.Subscriber("mavros/local_position/pose", PoseStamped, self.pose_cb, queue_size=1)
        rospy.Subscriber("move_act", activity_pose, self.cmd_cb, queue_size=10)
        rospy.Service("engage", Empty, self.engage_cb)

    # ---------------------------------------------------------------- callbacks
    def state_cb(self, msg):
        self.state = msg

    def pose_cb(self, msg):
        p = msg.pose.position
        self.pos = np.array([p.x, p.y, p.z])

    def cmd_cb(self, msg):
        if msg.type:                    # air_bumper_node publishes an empty default first
            self.latest_cmd = msg

    def engage_cb(self, _req):
        if self.mode == IDLE and self.pos is not None:
            self.takeoff_target = np.array([self.pos[0], self.pos[1], self.takeoff_alt])
            self.mode = TAKEOFF
            rospy.loginfo("[bridge] engage -> take off to %.2f m", self.takeoff_alt)
        return EmptyResponse()

    # ---------------------------------------------------------------- helpers
    def set_px4_params(self):
        try:
            rospy.wait_for_service("mavros/param/set", timeout=30.0)
        except rospy.ROSException:
            rospy.logwarn("[bridge] mavros/param/set not available; PX4 params not set")
            return
        srv = rospy.ServiceProxy("mavros/param/set", ParamSet)
        for name, value in self.px4_params.items():
            val = ParamValue(integer=int(value)) if isinstance(value, int) else ParamValue(real=float(value))
            for _ in range(5):          # PX4 may still be loading its params
                try:
                    if srv(param_id=name, value=val).success:
                        rospy.loginfo("[bridge] PX4 param %s = %s", name, value)
                        break
                except rospy.ServiceException:
                    pass
                rospy.sleep(1.0)
            else:
                rospy.logwarn("[bridge] could not set PX4 param %s", name)

    def move_carrot(self, target, speed, dt):
        """Move the setpoint toward target at speed, at most max_lead ahead of the drone."""
        step = target - self.carrot
        dist = np.linalg.norm(step)
        if dist > 1e-6:
            self.carrot = self.carrot + step / dist * min(speed * dt, dist)
        lead = self.carrot - self.pos
        if np.linalg.norm(lead) > self.max_lead:
            self.carrot = self.pos + lead / np.linalg.norm(lead) * self.max_lead

    def publish_setpoint(self):
        sp = PoseStamped()
        sp.header.stamp = rospy.Time.now()
        sp.header.frame_id = "map"
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = self.carrot
        sp.pose.orientation.z = math.sin(self.yaw / 2.0)
        sp.pose.orientation.w = math.cos(self.yaw / 2.0)
        self.sp_pub.publish(sp)

    def start_new_command(self, cmd):
        p = cmd.tgt_pose.pose.position
        self.active_key = (cmd.header, cmd.type, p.x, p.y, p.z)
        self.active_target = np.array([p.x, p.y, p.z])
        self.active_type = cmd.type
        self.confirmed = False
        if cmd.type == "crash":         # rapid reaction: jump the setpoint (paper Sec. V-A)
            self.carrot = self.active_target.copy()
            rospy.logwarn("[bridge] REACTION #%d -> (%.2f, %.2f, %.2f)", cmd.header, p.x, p.y, p.z)
        else:
            rospy.loginfo("[bridge] waypoint #%d (%s) -> (%.2f, %.2f, %.2f)",
                          cmd.header, cmd.type, p.x, p.y, p.z)

    # ---------------------------------------------------------------- main loop
    def run(self):
        rate = rospy.Rate(self.rate_hz)
        dt = 1.0 / self.rate_hz
        rospy.loginfo("[bridge] waiting for FCU connection and local position ...")
        while not rospy.is_shutdown() and (not self.state.connected or self.pos is None):
            rate.sleep()
        self.set_px4_params()
        self.carrot = self.pos.copy()
        rospy.loginfo("[bridge] streaming setpoints; waiting for air_bumper_node to arm and engage")

        while not rospy.is_shutdown():
            if self.mode == IDLE:
                if not self.state.armed:
                    self.carrot = self.pos.copy()   # hold where we are on the ground
            elif self.mode == TAKEOFF:
                self.move_carrot(self.takeoff_target, self.takeoff_speed, dt)
                if abs(self.pos[2] - self.takeoff_alt) < self.reach_tol:
                    rospy.loginfo("[bridge] take-off done, following Air Bumper commands")
                    self.mode = FOLLOW
            elif self.mode == FOLLOW:
                cmd = self.latest_cmd
                if cmd is not None:
                    p = cmd.tgt_pose.pose.position
                    if (cmd.header, cmd.type, p.x, p.y, p.z) != self.active_key:
                        self.start_new_command(cmd)
                if self.active_target is not None:
                    if self.active_type != "crash":
                        self.move_carrot(self.active_target, self.cruise_speed, dt)
                    reached = np.linalg.norm(self.pos - self.active_target) < self.reach_tol
                    if reached and not self.confirmed:
                        conf = confirmation()
                        conf.confheader = self.active_key[0]
                        conf.name = self.active_type
                        conf.done = 1
                        conf.info = "reached"
                        self.conf_pub.publish(conf)
                        self.confirmed = True
                        rospy.loginfo("[bridge] reached #%d (%s), confirmation sent",
                                      self.active_key[0], self.active_type)
            self.publish_setpoint()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("px4_bridge")
    Px4Bridge().run()
