#!/usr/bin/env python3
"""watchman_mission.py: the night watchman.

wait -> dive -> swim_out -> look_left -> look_right -> turn_home -> swim_home -> rise -> done
Any state can also go to aborted.

Marty has no position sensor, so he measures the swim with a clock.
"""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from statemachine import StateMachine, State
from pecka_tvmc.msg import SensorData, TargetPoint, Thrust, ControlMode, PidConstants

SURGE, HEAVE, YAW = 0, 2, 5
PATROL_DEPTH = 1.0     # metres, positive = deeper
RISE_DEPTH = 0.4       # where he stops at the end
PUSH = 40.0            # surge thrust, -100..100
PUSH_RAMP = 10.0       # surge thrust added per second: a sudden push lifts him
SWIM_TIME = 18.0       # seconds, the same on the way out and the way home
LOOK_ANGLE = 60.0      # degrees to each side
TURN_RATE = 30.0       # degrees per second: the target slides, it never jumps
DEPTH_RATE = 0.10      # metres per second, for the same reason
TICK = 0.05            # seconds, so 20 times a second
COAST_TIME = 4.0       # seconds to stop gliding after each swim


def wrap(angle):
    """Shortest way round: 350 becomes -10."""
    return (angle + 180.0) % 360.0 - 180.0


# 1. THE PLAN: which states exist, and which arrows join them
class Plan(StateMachine):
    wait = State(initial=True)
    dive = State()
    swim_out = State()
    look_left = State()
    look_right = State()
    turn_home = State()
    swim_home = State()
    rise = State()
    done = State(final=True)
    aborted = State(final=True)

    advance = (wait.to(dive) | dive.to(swim_out) | swim_out.to(look_left)
               | look_left.to(look_right) | look_right.to(turn_home)
               | turn_home.to(swim_home) | swim_home.to(rise) | rise.to(done))
    abort = (wait.to(aborted) | dive.to(aborted) | swim_out.to(aborted)
             | look_left.to(aborted) | look_right.to(aborted) | turn_home.to(aborted)
             | swim_home.to(aborted) | rise.to(aborted))


# 2. THE NODE: hears the robot, talks to pecka
class Watchman(Node):
    def __init__(self):
        super().__init__("watchman_mission")
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(SensorData, "/pecka_tvmc/sensor_data", self.on_sensor, best)
        self.pub_target = self.create_publisher(TargetPoint, "pecka_tvmc/control/target_point", 50)
        self.pub_thrust = self.create_publisher(Thrust, "pecka_tvmc/control/thrust", 50)
        self.pub_mode = self.create_publisher(ControlMode, "pecka_tvmc/control/control_mode", 50)
        self.pub_pid = self.create_publisher(PidConstants, "pecka_tvmc/control/pid_constants", 50)
        self.pub_state = self.create_publisher(String, "/mission/state", 10)   # for the referee

        self.depth = self.yaw = 0.0
        self.last_sensor = None        # when we last heard the robot
        self.good_since = None         # when the depth or heading became good
        self.targets = {}              # dof -> target, sent again every tick
        self.push = 0.0                # surge thrust now, sent again every tick
        self.goal_push = 0.0           # surge thrust we are ramping to
        self.out_yaw = 0.0             # the heading of the way out
        self.goal_yaw = 0.0            # where this turn should end
        self.goal_depth = PATROL_DEPTH
        self.finished = False
        self.plan = Plan()
        self.t0 = time.monotonic()     # when this state began
        self.create_timer(TICK, self.tick)

    def on_sensor(self, msg):
        self.depth, self.yaw = msg.depth, msg.yaw
        self.last_sensor = time.monotonic()

    # 3. SMALL TOOLS
    def close_loop(self, dof, target):
        """Target first, then mode: pecka resets the PID when the mode arrives."""
        self.targets[dof] = target
        self.pub_target.publish(TargetPoint(dof=dof, target=target))
        self.pub_mode.publish(ControlMode(dof=dof, mode=ControlMode.CLOSED_LOOP))

    def let_go(self):
        self.targets, self.push, self.goal_push = {}, 0.0, 0.0
        for dof in (SURGE, HEAVE, YAW):
            self.pub_mode.publish(ControlMode(dof=dof, mode=ControlMode.OPEN_LOOP))

    def go(self, event, why):
        old = self.plan.current_state.id
        self.plan.send(event)
        self.t0, self.good_since = time.monotonic(), None
        self.get_logger().info(f"{old} -> {self.plan.current_state.id}: {why}")

    def give_up(self, why):
        self.let_go()
        self.go("abort", why)

    def steady(self, error, limit, seconds):
        """True once the error has stayed inside the limit for this long."""
        if abs(error) > limit:
            self.good_since = None
        elif self.good_since is None:
            self.good_since = time.monotonic()
        return self.good_since is not None and time.monotonic() - self.good_since > seconds

    def slide(self):
        """Move the push and both targets one small step towards their goals."""
        def step(gap, rate):
            return max(-rate * TICK, min(rate * TICK, gap))
        self.push += step(self.goal_push - self.push, PUSH_RAMP)
        if self.targets:
            self.targets[HEAVE] += step(self.goal_depth - self.targets[HEAVE], DEPTH_RATE)
            self.targets[YAW] = wrap(self.targets[YAW] + step(wrap(self.goal_yaw - self.targets[YAW]), TURN_RATE))

    # 4. THE HEARTBEAT: check, decide, send
    def tick(self):
        now = time.monotonic()
        state, t = self.plan.current_state.id, now - self.t0
        self.pub_state.publish(String(data=state))
        if state in ("done", "aborted"):
            self.finished = t > 1.0        # one second for the last messages, then quit
            return

        if self.last_sensor and now - self.last_sensor > 1.0:
            return self.give_up("sensors went silent")
        if state != "wait" and t > 45.0:
            return self.give_up(f"{state} took too long")

        if state == "wait":
            if self.last_sensor and self.pub_mode.get_subscription_count() and t > 3.0:
                # Gains for the SIMULATOR only. Never copy them to the real robot.
                self.pub_pid.publish(PidConstants(dof=HEAVE, kp=100.0, ki=10.0, kd=60.0, ko=-5.2, acceptable_error=0.02))
                self.pub_pid.publish(PidConstants(dof=YAW, kp=1.0, ki=0.0, kd=1.0, ko=0.0, acceptable_error=0.5))
                self.out_yaw = self.goal_yaw = self.yaw
                self.close_loop(HEAVE, self.depth)      # start here; slide() takes it to 1 m
                self.close_loop(YAW, self.yaw)
                self.go("advance", f"sensors ok, the way out is heading {self.out_yaw:.0f}")

        elif state == "dive":
            if self.steady(PATROL_DEPTH - self.depth, 0.05, 2.0):
                self.goal_push = PUSH
                self.go("advance", f"depth {self.depth:.2f} m, steady for 2 s")

        elif state == "swim_out":
            if t > SWIM_TIME:
                self.goal_push = 0.0       # stop pushing, then glide to a stop
            if t > SWIM_TIME + COAST_TIME:
                self.goal_yaw = wrap(self.out_yaw - LOOK_ANGLE)
                self.go("advance", f"swam {SWIM_TIME:.0f} s, now look to {self.goal_yaw:.0f}")

        elif state == "look_left":
            if self.steady(wrap(self.goal_yaw - self.yaw), 5.0, 2.0):
                self.goal_yaw = wrap(self.out_yaw + LOOK_ANGLE)
                self.go("advance", f"left is clear at {self.yaw:.0f}, now look to {self.goal_yaw:.0f}")

        elif state == "look_right":
            if self.steady(wrap(self.goal_yaw - self.yaw), 5.0, 2.0):
                self.goal_yaw = wrap(self.out_yaw + 180.0)
                self.go("advance", f"right is clear at {self.yaw:.0f}, now turn to {self.goal_yaw:.0f}")

        elif state == "turn_home":
            if self.steady(wrap(self.goal_yaw - self.yaw), 5.0, 2.0):
                self.goal_push = PUSH
                self.go("advance", f"facing home at {self.yaw:.0f}")

        elif state == "swim_home":
            if t > SWIM_TIME:
                self.goal_push = 0.0
            if t > SWIM_TIME + COAST_TIME:
                self.goal_depth = RISE_DEPTH
                self.go("advance", "should be home, rising")

        elif state == "rise":
            if self.steady(RISE_DEPTH - self.depth, 0.05, 2.0):
                self.go("advance", f"patrol complete at {self.depth:.2f} m")

        # pecka goes safe after 2 s of silence, so repeat the orders every tick
        self.slide()
        for dof, target in self.targets.items():
            self.pub_target.publish(TargetPoint(dof=dof, target=target))
        self.pub_thrust.publish(Thrust(dof=SURGE, thrust=self.push))


def main():
    rclpy.init()
    node = Watchman()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        node.let_go()


if __name__ == "__main__":
    main()
