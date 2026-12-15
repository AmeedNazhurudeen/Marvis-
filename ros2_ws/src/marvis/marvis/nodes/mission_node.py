"""MARVIS mission planner and executor. It does not drive the thrusters: it gives AMROV's guidance node ordinary orders
(go to, hold this height) so every AMROV safety rule still applies (DVL lost, screen lost, obstacle guard, operator override).

In:  /marvis/cmd (JSON from the screen), /amrov/guidance, /amrov/dvl, /amrov/vehicle, /marvis/fix (launch point and drift correction)
Out: /amrov/ui_cmd (orders), /marvis/mission (status, latched)
Stages: idle -> transit -> descend -> check -> survey -> return -> surface -> done, plus paused and dive_done."""
import json
import math
import os
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from marvis import survey
from amrov_nav.nodes.util import jmsg, now_s, run

DESCEND_RATE = 0.08              # m/s
ACTIVE = ("transit", "descend", "check", "survey", "return", "surface")
MOVES = ("stop", "hold", "cancel", "disarm", "goto", "mission", "survey", "scan", "return", "depth", "altitude", "heading", "turn", "step")
SURFACE_DEPTH = 0.4


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        data = os.environ.get("MARVIS_DATA") or os.path.expanduser("~/marvis_data")
        os.makedirs(data, exist_ok=True)
        self.state_file = os.path.join(data, "survey_state.json")
        self.g, self.g_t, self.alt, self.alt_t, self.armed = {}, 0.0, None, 0.0, False
        self.offset = (0.0, 0.0)             # true position = vehicle's own estimate + offset
        self.stage, self.note, self.plan, self.index = "idle", "", None, 0
        self.spot, self.home, self.goal, self.sent_t = None, [0.0, 0.0], None, 0.0
        self.set_height, self.ramp, self.dive, self.dive_t, self.paused_from = 0.8, None, 0, None, None
        self.check_t, self.coral_seen = 0.0, None
        self.auto = False                    # auto: go straight from descend into the survey
        self.goal_depth = None
        self.load()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_ui = self.create_publisher(String, "/amrov/ui_cmd", 20)
        self.p_state = self.create_publisher(String, "/marvis/mission", latched)
        self.create_subscription(String, "/marvis/cmd", self.on_cmd, 20)
        self.create_subscription(String, "/amrov/ui_cmd", self.on_operator, 20)
        self.create_subscription(String, "/amrov/guidance", self.on_guidance, 10)
        self.create_subscription(String, "/amrov/dvl", self.on_dvl, 10)
        self.create_subscription(String, "/amrov/vehicle", lambda m: setattr(self, "armed", bool(json.loads(m.data).get("armed"))), 10)
        self.create_subscription(String, "/marvis/fix", self.on_fix, QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/marvis/coral_now", self.on_coral_now, 10)
        self.create_timer(0.25, self.tick)

    # ---- saved progress, so a large area can be finished over several dives ----
    def load(self):
        try:
            with open(self.state_file) as f:
                d = json.load(f)
            self.plan, self.index, self.dive = d["plan"], d["index"], d["dive"]
            if self.plan and self.index < len(self.plan["waypoints"]):
                self.stage, self.note = "dive_done", "unfinished survey found: press Resume"
        except (OSError, ValueError, KeyError):
            pass

    def save(self):
        with open(self.state_file + ".tmp", "w") as f:
            json.dump(dict(plan=self.plan, index=self.index, dive=self.dive), f)
        os.replace(self.state_file + ".tmp", self.state_file)

    # ---- inputs ----
    def on_guidance(self, m):
        self.g, self.g_t = json.loads(m.data), now_s(self)

    def on_dvl(self, m):
        d = json.loads(m.data)
        if d.get("valid") and (d.get("altitude") or -1) > 0:
            self.alt, self.alt_t = d["altitude"], now_s(self)

    def on_fix(self, m):
        d = json.loads(m.data)
        moved = math.hypot(d["dx"] - self.offset[0], d["dy"] - self.offset[1])
        self.offset = (d["dx"], d["dy"])
        if d.get("home"):
            self.home = list(d["home"])             # where the boat launched, in the site's frame
        if moved > 0.15 and self.goal and self.stage in ("transit", "survey", "return"):
            self.goto(*self.goal, depth=self.goal_depth)        # the same place, by the corrected position

    def on_coral_now(self, m):
        self.coral_seen = (json.loads(m.data).get("coral", 0), now_s(self))

    def on_operator(self, m):
        """STOP, or any other order from the operator, takes over from the mission"""
        d = json.loads(m.data)
        if d.get("from") != "mission" and d.get("action") in MOVES and self.stage in ACTIVE:
            self.paused_from = self.stage
            self.set_stage("paused", f"you gave the order '{d['action']}': press Resume to continue")

    def pose(self):
        """vehicle position with the drift correction, or None"""
        p = self.g.get("pose")
        if not p or now_s(self) - self.g_t > 1.0:
            return None
        return p[0] + self.offset[0], p[1] + self.offset[1], p[2]

    def altitude(self):
        return self.alt if self.alt is not None and now_s(self) - self.alt_t < 2.0 else None

    # ---- orders to guidance ----
    def order(self, action, **kw):
        self.p_ui.publish(jmsg({"action": action, "from": "mission", **kw}))

    def goto(self, x, y, depth=None):
        self.goal, self.goal_depth = (x, y), depth
        kw = dict(x=round(x - self.offset[0], 3), y=round(y - self.offset[1], 3))
        if depth is not None:
            kw["depth"] = depth
        self.sent_t = now_s(self)
        self.order("goto", **kw)

    def arrived(self):
        return self.goal is not None and now_s(self) - self.sent_t > 1.0 and self.g.get("mode") == "hold" and self.g.get("reason") == "goto complete"

    def hold_height(self, h):
        self.order("altitude", value=round(max(0.5, h), 3))

    def set_stage(self, stage, note=""):
        self.stage, self.note, self.goal = stage, note, None
        self.get_logger().info(f"stage {stage} {note}")

    # ---- the operator ----
    def on_cmd(self, m):
        d = json.loads(m.data)
        a = d.get("action")
        try:
            getattr(self, "cmd_" + a)(d)
        except AttributeError:
            self.note = f"unknown order {a}"
        except (ValueError, TypeError, KeyError) as e:
            self.note = f"order not understood: {e}"

    def ready(self):
        if not self.armed:
            self.note = "arm the vehicle first"
        elif self.pose() is None:
            self.note = "no position estimate yet"
        elif self.altitude() is None:
            self.note = "no DVL bottom lock yet"
        else:
            return True
        return False

    def cmd_plan(self, d):
        """make (but do not start) a survey. The starting corner is the given x, y, else the marked spot, else here"""
        if self.stage in ("survey", "transit", "descend", "return", "surface"):
            self.note = "stop the running mission first"
            return
        p = survey.clean(d.get("params"))
        here = self.pose()
        origin = (p["x"], p["y"]) if "x" in p else tuple(self.spot) if self.spot else tuple(self.home)          # default: the launch point
        self.plan = survey.plan(p, origin)
        self.index, self.dive, self.stage, self.note = 0, 0, "idle", "survey planned: press Start"
        self.set_height = p["height"]
        self.save()

    def cmd_mark(self, d):
        x, y = float(d["x"]), float(d["y"])
        if not math.isfinite(x + y):
            raise ValueError("spot")
        self.spot, self.note = [x, y], f"spot marked at {x:.1f}, {y:.1f}"

    def cmd_descend(self, d):
        if not self.ready():
            return
        self.set_height = max(0.5, min(5.0, float(d.get("height", self.set_height))))
        self.auto = False
        here = self.pose()
        spot = self.spot or [here[0], here[1]]
        self.order("altitude", value=None)
        self.set_stage("transit", "going to the marked spot")
        self.goto(*spot)

    def cmd_start(self, d):
        """run the planned survey from where it stopped: transit, slow descent, then the lanes"""
        if not self.plan:
            self.note = "plan a survey first"
            return
        if self.index >= len(self.plan["waypoints"]):
            self.note = "this survey is finished: plan a new one"
            return
        if not self.ready():
            return
        p = self.plan["params"]
        self.set_height, self.auto = p["height"], True
        self.dive += 1
        self.dive_t = now_s(self)
        self.order("limits", speed=p["speed"])
        self.order("altitude", value=None)
        self.set_stage("transit", "going to the start of the lanes" if self.index == 0 else "going back to where the last dive stopped")
        self.goto(*self.plan["waypoints"][self.index])

    cmd_resume_dive = cmd_start

    def cmd_pause(self, d):
        if self.stage not in ("idle", "done", "dive_done", "paused"):
            self.paused_from = self.stage
            self.order("hold")
            self.set_stage("paused", "paused by operator")

    def cmd_resume(self, d):
        if self.stage == "dive_done":
            return self.cmd_start(d)
        if self.stage != "paused" or not self.ready():
            return
        stage = self.paused_from or "survey"
        if stage in ("survey", "transit"):
            self.set_stage("transit", "resuming")
            self.auto = True
            self.goto(*self.plan["waypoints"][min(self.index, len(self.plan["waypoints"]) - 1)])
        elif stage == "return":
            self.start_return("resuming")
        else:
            self.set_stage("descend", "resuming")
            self.ramp = None

    def cmd_stop(self, d):
        self.order("stop")
        self.auto = False
        self.set_stage("idle", "stopped by operator")

    def cmd_return(self, d):
        if self.ready():
            self.start_return("called back by operator")

    def cmd_reset(self, d):
        self.plan, self.index, self.dive, self.spot = None, 0, 0, None
        self.set_stage("idle", "survey cleared")
        self.save()

    def start_return(self, why):
        """back over the launch point at survey height, so that the first pictures are seen again and the drift shows"""
        self.set_stage("return", why)
        alt = self.altitude()
        if alt is not None and alt <= 2.0:
            self.hold_height(self.set_height)
            self.goto(*self.home)
        else:
            self.order("altitude", value=None)
            self.goto(*self.home, depth=max(0.5, (self.g.get("depth") or 1.0) - 0.5))

    # ---- the stages ----
    def tick(self):
        now = now_s(self)
        # anything outside the mission (STOP button, DVL lost, screen lost, disarm) pauses it
        if self.stage in ("transit", "descend", "survey", "return", "surface"):
            mode, reason = self.g.get("mode"), self.g.get("reason") or ""
            if not self.armed:
                self.paused_from = self.stage
                self.set_stage("paused", "vehicle disarmed")
            elif "DVL lost" in reason or "screen lost" in reason:
                self.paused_from = self.stage
                self.set_stage("paused", reason)
            elif mode == "idle" and now - self.sent_t > 1.5 and self.g_t > self.sent_t:
                self.paused_from = self.stage
                self.set_stage("paused", reason or "guidance stopped")
            elif self.g.get("paused"):
                self.note = "you are driving: release the controls and press Resume"
                self.paused_from = self.stage
                self.set_stage("paused", self.note)

        if self.stage == "transit":
            if self.arrived():
                self.set_stage("descend", "going down slowly")
                self.ramp = None
        elif self.stage == "descend":
            alt = self.altitude()
            if alt is None:
                self.note = "waiting for the DVL"
            elif self.ramp is None:
                self.ramp = (now, alt)
            else:
                target = max(self.set_height, self.ramp[1] - DESCEND_RATE * (now - self.ramp[0]))
                if now - self.sent_t > 0.5:
                    self.sent_t = now
                    if self.plan and self.auto and self.plan["params"]["mode"] == "depth":
                        self.order("depth", value=self.plan["params"]["depth"])
                    else:
                        self.hold_height(target)
                done = abs(alt - self.set_height) < 0.1
                if self.plan and self.auto and self.plan["params"]["mode"] == "depth":
                    done = abs((self.g.get("depth") or 0) - self.plan["params"]["depth"]) < 0.15
                if done:
                    self.set_stage("check", "looking for coral")
                    self.check_t, self.coral_seen = now, None
        elif self.stage == "check":
            fresh = self.coral_seen and self.coral_seen[1] > self.check_t + 1.0
            if self.auto and now - self.check_t > 3.0:
                seen = "coral in view" if fresh and self.coral_seen[0] else "no coral in view yet"
                self.set_stage("survey", seen)
                self.next_leg()
            elif not self.auto and fresh:
                self.note = "coral in view: press Start" if self.coral_seen[0] else "no coral in view: move the spot, or press Start anyway"
        elif self.stage == "survey":
            if self.plan["params"]["dive_minutes"] * 60.0 < now - self.dive_t:
                self.save()
                self.start_return("dive time is used up: progress saved")
            elif self.arrived():
                self.index += 1
                self.save()
                if self.index >= len(self.plan["waypoints"]):
                    self.start_return("area complete")
                else:
                    self.next_leg()
            elif self.goal and now - self.sent_t > 3.0 and self.g.get("mode") == "hold" and self.g.get("reason") != "goto complete":
                self.note = self.g.get("reason") or self.g.get("message") or self.note
        elif self.stage == "return":
            if self.arrived():
                self.set_stage("surface", "coming up")
                self.sent_t = now
                self.order("altitude", value=None)
                self.order("depth", value=SURFACE_DEPTH)
        elif self.stage == "surface":
            if abs((self.g.get("depth") or 9) - SURFACE_DEPTH) < 0.2:
                finished = not self.plan or not self.auto or self.index >= len(self.plan["waypoints"])
                self.set_stage("done" if finished else "dive_done", "at the surface" if finished else "change the battery, then press Resume")
                self.save()
        self.publish()

    def next_leg(self):
        p = self.plan["params"]
        x, y = self.plan["waypoints"][self.index]
        if p["mode"] == "depth":
            self.goto(x, y, depth=p["depth"])
        else:
            self.goto(x, y)

    def publish(self):
        n = len(self.plan["waypoints"]) if self.plan else 0
        remaining = None
        if self.plan and n:
            remaining = round(self.plan["estimate"]["seconds"] * (1 - self.index / n))
        self.p_state.publish(jmsg(dict(stage=self.stage, note=self.note, index=self.index, total=n, dive=self.dive, spot=self.spot, home=self.home,
                                       set_height=self.set_height, offset=self.offset, remaining_s=remaining,
                                       dive_elapsed_s=None if self.dive_t is None else round(now_s(self) - self.dive_t), plan=self.plan)))


def main():
    run(MissionNode)
