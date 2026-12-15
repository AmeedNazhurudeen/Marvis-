"""Semi-autonomy node. Position = SLAM-corrected (TF map->base_link) when available, else the autopilot's odometry.
In: /amrov/ui_cmd (JSON actions from the GUI), /amrov/manual (operator axes). Out: /amrov/cmd_vel, /amrov/fc_cmd, /amrov/guidance."""
import json
import math
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener
from amrov_nav import frames, planner
from amrov_nav.guidance import Guidance, guard, implausible
from amrov_nav.nodes.util import jmsg, now_s, run


class GuidanceNode(Node):
    def __init__(self):
        super().__init__("guidance_node")
        self.use_slam = self.declare_parameter("use_slam", True).value
        self.g = Guidance(speed=self.declare_parameter("speed", 0.45).value)
        self.odom, self.odom_t, self.veh, self.veh_t, self.dvl_ok_t = None, 0.0, {}, 0.0, 0.0
        self.manual, self.manual_t, self.ui_t, self.points, self.msg = None, 0.0, 0.0, [], ""
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, "/amrov/odom", self.on_odom, 10)
        self.create_subscription(String, "/amrov/vehicle", self.on_vehicle, 10)
        self.create_subscription(String, "/amrov/dvl", self.on_dvl, 10)
        self.create_subscription(Float32MultiArray, "/amrov/sonar/points", lambda m: setattr(self, "points", list(zip(m.data[::3], m.data[1::3], m.data[2::3]))), 10)
        self.create_subscription(Twist, "/amrov/manual", self.on_manual, 10)
        self.create_subscription(String, "/amrov/ui_cmd", self.on_ui, 10)
        self.p_cmd, self.p_fc = self.create_publisher(Twist, "/amrov/cmd_vel", 10), self.create_publisher(String, "/amrov/fc_cmd", 10)
        self.p_state = self.create_publisher(String, "/amrov/guidance", 10)
        self.last_map = None
        self.grid, self.clearance = None, self.declare_parameter("clearance", 0.7).value     # planned routes keep this far from the map
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/amrov/map3d", self.on_map, latched)
        self.bad, self.tripped, self.prev = "", False, None
        self.altitude, self.alt_t = -1.0, 0.0
        self.floor_depth, self.floor_t = 0.0, -1e9
        self.guard_on, self.guarding = True, False
        self.g.max_depth = self.declare_parameter("max_depth_m", 45.0).value      # pressure housing is rated 50 m
        self.depth_limit = self.g.max_depth
        self.guard_cfg = dict(keep=0.55, stop=0.8, slow=1.6)
        self.servo = {k: int(self.declare_parameter(k + "_servo", 0).value) for k in ("lights", "tilt", "gripper")}   # 0 = not fitted
        self.aux = dict(lights=0, tilt=0, gripper=0)
        self.grip_t = 0.0
        self.mission = None                                         # dict(points=[(x, y, depth)], i, loop)
        self.n = 0
        self.create_timer(0.05, self.tick)

    def on_map(self, m):
        self.last_map = json.loads(m.data)
        self.grid = planner.Grid3D.from_dict(self.last_map, clearance=self.clearance)

    def route(self, start, goal, extra=None):
        """start, goal = (x, y, depth). -> (route of (x, y, depth), message); route None = no safe route"""
        if self.grid is None:                                        # no map yet: go straight (the sonar still stops it)
            return [goal], ""
        if extra is None:                                            # live echoes too: the map can lag behind the sonar
            extra = self.live_points()
        up = lambda p: (p[0], p[1], -p[2])
        path, why = planner.plan(self.grid, up(start), up(goal), [up(p) for p in extra])
        return None if path is None else [up(p) for p in path], why

    def live_points(self):
        """recent sonar echoes as (x, y, depth) in the map frame"""
        m = self.map_to_odom()
        return [(*(self.apply(m, x, y) if m else (x, y)), -z) for x, y, z in self.points]

    def replan(self, pose, depth, points):
        """while travelling: if the map or the sonar now shows something on the route, find another way"""
        if self.grid is None or (self.g.alt_target is not None and self.g.climb < 2.5):
            return                                                   # following the bottom: climb over first, re-route if that fails
        full = lambda w: (w[0], w[1], w[2] if len(w) > 2 else self.g.depth_target)
        rest = [(pose[0], pose[1], -depth)] + [(w[0], w[1], -full(w)[2]) for w in self.g.wps[self.g.i:]]
        if not self.g.blocked and planner.clear(self.grid, rest):
            return
        near = [p for p in points if math.hypot(p[0] - pose[0], p[1] - pose[1]) < 3.0] if self.g.blocked else ()
        goal = full(self.g.wps[-1])
        path, why = self.route((pose[0], pose[1], depth), goal, near)
        if path is None:
            self.g.hold(pose, depth, reason=f"stopped: {why}")
        else:
            if math.dist(path[-1], goal) > 0.01:
                self.get_logger().info("re-plan moved the goal (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f)" % (*goal, *path[-1]))
            self.g.reroute(path)

    def on_odom(self, o):
        p, v, now = o.pose.pose.position, o.twist.twist.linear, now_s(self)
        jump = math.dist(self.prev, (p.x, p.y, p.z)) if self.prev and now - self.odom_t < 0.5 else 0.0
        self.prev = (p.x, p.y, p.z)
        why = implausible(math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2), -p.z, jump)
        if why:                                                      # latched until the operator disarms
            self.bad = f"position estimate is not believable ({why})"
        self.odom, self.odom_t = o, now

    def on_vehicle(self, m):
        self.veh, self.veh_t = json.loads(m.data), now_s(self)

    def on_dvl(self, m):
        d = json.loads(m.data)
        if d.get("valid"):
            self.dvl_ok_t = now_s(self)
            if d.get("altitude", -1) > 0:
                self.altitude, self.alt_t = d["altitude"], now_s(self)

    def deepest(self, depth):
        """lowest depth the autonomy may command: the DVL (underneath) stays 0.45 m above the bottom. The last known bottom is
        remembered for 30 s, because the DVL stops reading when it gets too close"""
        now = now_s(self)
        if now - self.alt_t < 1.0:
            self.floor_depth, self.floor_t = depth + self.altitude, now
        return self.floor_depth - 0.45 if now - self.floor_t < 30.0 else None

    def on_manual(self, t):
        self.manual = dict(surge=t.linear.x, sway=t.linear.y, heave=t.linear.z, yaw=t.angular.z)
        self.manual_t = self.ui_t = now_s(self)

    def odom_pose(self):
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return (p.x, p.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w)), -p.z

    def map_to_odom(self):
        if not self.use_slam:
            return None
        try:
            t = self.tf.lookup_transform("map", "odom", Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w)

    @staticmethod
    def apply(tf, x, y):
        c, s = math.cos(tf[2]), math.sin(tf[2])
        return tf[0] + c * x - s * y, tf[1] + s * x + c * y

    def current(self):
        """(pose in the map frame, depth, map->odom or None)"""
        pose, depth = self.odom_pose()
        m = self.map_to_odom()
        if m:
            x, y = self.apply(m, pose[0], pose[1])
            pose = (x, y, frames.wrap(pose[2] + m[2]))
        return pose, depth, m

    def fc(self, **d):
        self.p_fc.publish(jmsg(d))

    def ready(self):
        now = now_s(self)
        if self.bad:
            return self.bad + ": disarm, then check DVL and autopilot"
        if not self.veh.get("link") or now - self.veh_t > 2:
            return "no autopilot link"
        if not self.veh.get("armed"):
            return "arm the vehicle first"
        if self.odom is None or now - self.odom_t > 1.0:
            return "no position estimate"
        if now - self.dvl_ok_t > 2.0:
            return "DVL has no bottom lock"
        return ""

    def on_ui(self, msg):
        d = json.loads(msg.data)
        a = d.get("action")
        self.ui_t = now_s(self)
        self.msg = ""
        if a == "heartbeat":
            return
        self.get_logger().info(f"screen command: {msg.data}")
        if a in ("limits", "aux", "home"):
            return getattr(self, "on_" + a)(d)
        if a in ("arm", "disarm", "mode", "cancel", "hold", "stop", "goto", "survey", "scan", "return", "heading", "turn", "step", "mission"):
            self.mission = None                                      # any new movement order replaces the mission
        if a == "altitude":
            v = d.get("value")
            if v is not None:
                why = self.ready() or ("" if now_s(self) - self.alt_t < 2.0 else "no DVL height above the bottom")
                if why:
                    self.msg = why
                    return
                self.g.alt_target = min(10.0, max(0.5, float(v)))
                if self.g.mode == "idle":
                    pose, depth, _ = self.current()
                    self.fc(mode="ALT_HOLD")
                    self.g.hold(pose, depth)
            else:
                self.g.alt_target = None
            self.g.climb = 0.0
            return
        if a == "guard":
            self.guard_on = bool(d.get("value"))
        elif a in ("arm", "disarm"):
            if a == "disarm":
                self.bad, self.tripped = "", False
            self.g.cancel()
            self.fc(arm=(a == "arm"))
        elif a == "mode":
            self.g.cancel()
            self.fc(mode={"manual": "MANUAL", "stabilize": "STABILIZE", "depth_hold": "ALT_HOLD", "position_hold": "POSHOLD"}.get(d.get("value"), "ALT_HOLD"))
        elif a == "cancel":
            self.g.cancel("cancelled by operator")
        elif a == "resume":
            self.g.resume()
        elif a == "depth":
            self.g.alt_target = None
            if self.g.mode != "idle":
                self.g.set_depth(float(d["value"]))
                if not self.ready():                                 # e.g. after a DVL drop-out: the new order restarts it
                    self.g.paused = False
            else:
                why = self.ready()
                if why:
                    self.msg = why
                    return
                pose, depth, _ = self.current()
                self.fc(mode="ALT_HOLD")
                self.g.hold(pose, float(d["value"]))
        elif a in ("heading", "turn", "step", "mission"):
            why = self.ready()
            if why:
                self.msg = why
                return
            getattr(self, "on_" + a)(d)
        elif a in ("hold", "stop", "goto", "survey", "scan", "return"):
            why = self.ready()
            if why:
                self.msg = why
                return
            pose, depth, _ = self.current()
            target = self.g.depth_target if self.g.mode != "idle" else depth
            self.fc(mode="ALT_HOLD")
            if a in ("hold", "stop"):
                self.g.hold(pose, target)
            elif a == "goto":
                goal = (float(d["x"]), float(d["y"]), depth if self.g.alt_target is not None else min(self.g.max_depth, max(0.2, float(d.get("depth", target)))))
                # following the bottom: head straight there and climb over what rises (re-routed only if climbing is not enough)
                path, why = ([goal], "") if self.g.alt_target is not None else self.route((pose[0], pose[1], depth), goal)
                if path is None:
                    self.msg = why
                    return
                self.msg = why
                if self.g.alt_target is not None:
                    path = [w[:2] for w in path]
                self.g.goto(pose, target, *path[-1][:2], path=path)
            elif a == "survey":
                self.g.survey(pose, target, min(30.0, max(1.0, float(d.get("length", 3)))), min(30.0, max(0.5, float(d.get("width", 2)))), min(10.0, max(0.3, float(d.get("spacing", 1)))))
            elif a == "scan":
                if now_s(self) - self.alt_t > 2.0:
                    self.msg = "3D scan needs the DVL altitude"
                    return
                bottom = min(depth + self.altitude - 0.6, self.g.max_depth)      # scan the 5 m above the bottom: that is where the reef is
                top = max(0.5, bottom - 5.0)
                count = max(1, int((bottom - top) / 0.5) + 1)
                levels = [top + (bottom - top) * k / (count - 1) for k in range(count)] if count > 1 else [max(0.3, depth)]
                self.g.scan(pose, target, levels)
            else:
                path, why = self.route((pose[0], pose[1], depth), (*self.g.home, target))
                if path is None:
                    self.msg = why
                    return
                self.g.go_home(pose, target, path=path)

    # ---- further operator orders ----
    def turn_to(self, yaw_map):
        """hold here and face this way"""
        pose, depth, _ = self.current()
        target = self.g.depth_target if self.g.mode != "idle" else depth
        self.fc(mode="ALT_HOLD")
        self.g.hold(pose, target)
        self.g.yaw_target = frames.wrap(yaw_map)

    def on_heading(self, d):                                         # compass degrees, as shown on the screen
        _, _, m = self.current()
        self.turn_to(math.radians(90.0 - float(d["value"])) + (m[2] if m else 0.0))

    def on_turn(self, d):                                            # degrees, positive = to the right
        pose, _, _ = self.current()
        base = self.g.yaw_target if self.g.mode == "hold" else pose[2]
        self.turn_to(base - math.radians(max(-180.0, min(180.0, float(d["value"])))))

    def on_step(self, d):                                            # a short move relative to where the vehicle faces
        pose, depth, _ = self.current()
        f, r = (max(-10.0, min(10.0, float(d.get(k, 0.0)))) for k in ("forward", "right"))
        x = pose[0] + f * math.cos(pose[2]) + r * math.sin(pose[2])
        y = pose[1] + f * math.sin(pose[2]) - r * math.cos(pose[2])
        why = self.go(x, y, self.g.depth_target if self.g.mode != "idle" else depth)
        if why is None:
            self.g.yaw_target = pose[2]

    def go(self, x, y, target):
        """start travelling to (x, y, depth). -> None, or why there is no safe route (also left in self.msg)"""
        pose, depth, _ = self.current()
        now = self.g.depth_target if self.g.mode != "idle" else depth
        goal = (x, y, depth if self.g.alt_target is not None else min(self.g.max_depth, max(0.2, target)))
        path, why = ([goal], "") if self.g.alt_target is not None else self.route((pose[0], pose[1], depth), goal)
        self.msg = why
        if path is None:
            return why
        self.fc(mode="ALT_HOLD")
        if self.g.alt_target is not None:
            path = [w[:2] for w in path]
        self.g.goto(pose, now, *path[-1][:2], path=path)
        return None

    def on_mission(self, d):
        points = [(float(p["x"]), float(p["y"]), float(p["depth"])) for p in list(d.get("points", []))[:200]]
        start = max(0, int(d.get("start", 0)))
        if not (start < len(points) and all(math.isfinite(v) for p in points for v in p)):
            self.msg = "the mission has no usable points"
            return
        self.mission = dict(points=points, i=start, loop=bool(d.get("loop")))
        self.leg_of_mission()

    def leg_of_mission(self):
        why = self.go(*self.mission["points"][self.mission["i"]])
        if why is not None:
            self.msg = f"mission point {self.mission['i'] + 1}: {why}"
            pose, depth, _ = self.current()
            self.g.hold(pose, depth, reason=self.msg)
            self.mission = None

    def follow_mission(self):
        """one 'go to' per point; anything else that changes the mode ends the mission"""
        if self.mission is None:
            return
        if self.g.mode == "hold" and self.g.reason == "goto complete":
            self.mission["i"] += 1
            if self.mission["i"] >= len(self.mission["points"]):
                if not self.mission["loop"]:
                    self.mission, self.g.reason = None, "mission complete"
                    return
                self.mission["i"] = 0
            self.leg_of_mission()
        elif self.g.mode != "goto":
            self.mission = None

    def on_limits(self, d):
        clamp = lambda k, lo, hi, now: max(lo, min(hi, float(d[k]))) if k in d else now
        self.g.speed = clamp("speed", 0.1, 0.7, self.g.speed)
        self.g.max_depth = clamp("max_depth", 1.0, self.depth_limit, self.g.max_depth)    # never past the housing limit
        self.clearance = clamp("clearance", 0.45, 1.5, self.clearance)
        if self.grid is not None:
            self.grid = None if self.last_map is None else planner.Grid3D.from_dict(self.last_map, clearance=self.clearance)
        self.guard_cfg["keep"] = clamp("keep", 0.4, 1.5, self.guard_cfg["keep"])
        self.guard_cfg["stop"] = clamp("stop", self.guard_cfg["keep"], 2.5, max(self.guard_cfg["keep"], self.guard_cfg["stop"]))
        self.guard_cfg["slow"] = clamp("slow", self.guard_cfg["stop"] + 0.3, 5.0, max(self.guard_cfg["stop"] + 0.3, self.guard_cfg["slow"]))

    def on_home(self, d):
        if "x" in d and "y" in d:
            x, y = float(d["x"]), float(d["y"])
        elif self.odom is not None:
            x, y = self.current()[0][:2]
        else:
            self.msg = "no position estimate"
            return
        if math.isfinite(x + y):
            self.g.home = (x, y)

    def on_aux(self, d):
        """lights 0..100 %, camera tilt -45..45 degrees, gripper -1 close / 0 stop / 1 open"""
        what = d.get("what")
        if what not in self.servo or not self.servo[what]:
            self.msg = f"{what}: no output is set up for this on the vehicle"
            return
        v = float(d.get("value", 0))
        if what == "lights":
            v = max(0.0, min(100.0, v))
            pwm = 1100 + 8 * v
        elif what == "tilt":
            v = max(-45.0, min(45.0, v))
            pwm = 1500 + v * 400 / 45
        else:
            v = max(-1.0, min(1.0, round(v)))
            pwm, self.grip_t = 1500 + 400 * v, now_s(self)
        self.aux[what] = v
        self.fc(servo=self.servo[what], pwm=int(pwm))

    def tick(self):
        self.n += 1
        now = now_s(self)
        manual = self.manual if now - self.manual_t < 0.4 else None
        pose, depth, m, axes, src = None, None, None, None, "none"
        if self.odom is not None:
            pose, depth, m = self.current()
        if self.bad and self.veh.get("armed") and not self.tripped:     # no autonomy and no depth hold on a wrong estimate
            self.tripped = True
            self.g.cancel(self.bad + ": MANUAL, thrusters neutral")
            self.fc(mode="MANUAL")
        if self.g.mode != "idle":                                    # failsafes
            why = self.ready()
            if why and why != "DVL has no bottom lock":
                self.g.cancel(why)
            elif why and not (self.g.mode == "hold" and self.g.reason == "DVL lost: holding depth only"):
                self.g.reason = "DVL lost: holding depth only"
                if 0.0 < self.altitude < 0.6 and depth is not None:      # lost because the bottom is too close: lift off
                    self.g.depth_target = max(0.3, depth - 0.6)
                self.g.mode, self.g.paused = "hold", True
            elif now - self.ui_t > 5.0 and self.g.mode != "hold":
                self.g.hold(pose, self.g.depth_target, reason="operator screen lost: holding position")
        if pose is not None:
            vel = (self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y)
            pts = self.live_points()
            if self.n % 20 == 0 and self.g.mode in ("goto", "return") and not self.g.paused:
                self.replan(pose, depth, pts)
            level = [(x, y) for x, y, z in pts if abs(z - (depth - 0.148)) < 0.35]        # only echoes at the vehicle's own depth
            axes, src = self.g.update(pose, vel, depth, manual, level, self.deepest(depth), self.altitude if now - self.alt_t < 2.0 else None)
            self.follow_mission()
        elif manual:
            axes, src = manual, "operator"
        self.guarding = False
        if pose is not None and self.guard_on and axes is not None and src != "none":
            axes, self.guarding = guard(axes, pose, level, brake=src == "operator", **self.guard_cfg)
        if axes is not None and (src != "none" or self.g.mode != "idle"):
            t = Twist()
            t.linear.x, t.linear.y, t.linear.z, t.angular.z = axes["surge"], axes["sway"], axes["heave"], axes["yaw"]
            self.p_cmd.publish(t)
        if self.aux["gripper"] and now - self.grip_t > 0.6:        # the button was let go or the screen vanished
            self.aux["gripper"] = 0
            self.fc(servo=self.servo["gripper"], pwm=1500)
        if self.n % 4 == 0:
            self.p_state.publish(jmsg(dict(
                guard=self.guard_on, guarding=self.guarding, alt_target=self.g.alt_target, mode=self.g.mode, paused=self.g.paused, blocked=self.g.blocked, reason=self.g.reason, message=self.msg, source=src,
                mission=None if self.mission is None else dict(i=self.mission["i"], n=len(self.mission["points"]), loop=self.mission["loop"]),
                home=self.g.home, aux=self.aux, fitted={k: bool(v) for k, v in self.servo.items()},
                limits=dict(self.guard_cfg, speed=self.g.speed, max_depth=self.g.max_depth, clearance=self.clearance, depth_limit=self.depth_limit),
                waypoints=self.g.wps, index=self.g.i, depth_target=self.g.depth_target, nearest=self.g.nearest,
                slam=m is not None, map_to_odom=m, pose=None if pose is None else [pose[0], pose[1], pose[2]], depth=depth)))


def main():
    run(GuidanceNode)
