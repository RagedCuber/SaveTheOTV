# navigation.py -- everything that MOVES the OTV. Knows nothing about the fire mission.
#   Navigator.to_mission_site()  stage 1
#   Navigator.to_goal()          stage 3  (back away -> pass 3 obstacles -> limbo/log -> goal zone)
# Both can be run on their own from main.py (see RUN_* flags) or from test_nav.py.
from math import atan2, sqrt, pi
from time import ticks_ms, ticks_diff, sleep_ms
import config as C
from util import wrap_pi, clamp, sign, log


class Navigator:
    def __init__(self, drive, sonar, vision):
        self.drive = drive
        self.sonar = sonar
        self.vision = vision
        self.start_side = None      # "TOP" or "BOTTOM", set by to_mission_site()
        self.site = None

    # ------------------------------------------------------------------ basics
    def stop(self):
        self.drive.stop()

    def pose(self, wait_s=None):
        """Fresh (x, y, theta) of the reference point, or None if the marker isn't visible in time."""
        wait_s = C.POSE_WAIT_S if wait_s is None else wait_s
        t0 = ticks_ms()
        while True:
            self.vision.poll()
            p = self.vision.get_pose()
            if p is not None:
                return p
            if ticks_diff(ticks_ms(), t0) > wait_s * 1000:
                return None
            sleep_ms(5)

    def turn_to(self, target, tol=None, timeout_s=None):
        """Rotate in place to an absolute heading (rad, vision frame; 0 = +x, CCW positive)."""
        tol = C.HEADING_TOL_RAD if tol is None else tol
        timeout_s = C.TURN_TIMEOUT_S if timeout_s is None else timeout_s
        t0 = ticks_ms()
        settled = 0
        while ticks_diff(ticks_ms(), t0) < timeout_s * 1000:
            p = self.pose()
            if p is None:
                self.stop()
                return False
            err = wrap_pi(target - p[2])
            if abs(err) < tol:
                self.stop()
                settled += 1
                if settled >= C.TURN_SETTLE_COUNT:
                    return True
                sleep_ms(60)          # let it coast, then re-check
                continue
            settled = 0
            cmd = clamp(C.KP_TURN * err, -C.TURN_SPEED_MAX, C.TURN_SPEED_MAX)
            if abs(cmd) < C.TURN_SPEED_MIN:
                cmd = sign(err) * C.TURN_SPEED_MIN
            self.drive.drive(-cmd, cmd)        # +err = CCW = left wheel back, right wheel forward
            sleep_ms(C.CONTROL_PERIOD_MS)
        self.stop()
        return False

    def go_to(self, tx, ty, tol=None, avoid=False, front_stop_m=None,
              speed=None, timeout_s=None):
        """Drive to (tx, ty). Returns one of:
           'ARRIVED' | 'BLOCKED' (avoid=True and front sonar < OBSTACLE_FRONT_STOP_M)
           | 'FRONT_STOP' (front sonar <= front_stop_m) | 'LOST' (marker not visible) | 'TIMEOUT'"""
        tol = C.POSITION_TOL_M if tol is None else tol
        speed = C.DRIVE_SPEED if speed is None else speed
        timeout_s = C.DRIVE_TIMEOUT_S if timeout_s is None else timeout_s
        t0 = ticks_ms()
        while ticks_diff(ticks_ms(), t0) < timeout_s * 1000:
            p = self.pose()
            if p is None:
                self.stop()
                return "LOST"
            x, y, th = p
            dx, dy = tx - x, ty - y
            dist = sqrt(dx * dx + dy * dy)
            if dist < tol:
                self.stop()
                return "ARRIVED"
            if avoid or front_stop_m is not None:
                f = self.sonar.read(block=False)[0]
                if avoid and f < C.OBSTACLE_FRONT_STOP_M:
                    self.stop()
                    return "BLOCKED"
                if front_stop_m is not None and f <= front_stop_m:
                    self.stop()
                    return "FRONT_STOP"
            desired = atan2(dy, dx)
            err = wrap_pi(desired - th)
            if abs(err) > C.TURN_IN_PLACE_RAD and dist > C.HEADING_FREEZE_DIST_M:
                self.stop()
                self.turn_to(desired)
                continue
            if dist < C.HEADING_FREEZE_DIST_M:
                err = 0.0
            base = max(C.DRIVE_SPEED_MIN, speed * min(1.0, dist / C.SLOWDOWN_DIST_M))
            steer = C.KP_HEADING * err
            self.drive.drive(base - steer, base + steer)   # +err = target to the left -> right wheel faster
            sleep_ms(C.CONTROL_PERIOD_MS)
        self.stop()
        return "TIMEOUT"

    def reverse_by(self, dist_m, timeout_s=5):
        """Back straight up by dist_m (measured with vision). No rear sensor, so keep it short."""
        p0 = self.pose()
        if p0 is None:
            return False
        t0 = ticks_ms()
        while ticks_diff(ticks_ms(), t0) < timeout_s * 1000:
            p = self.pose()
            if p is None:
                break
            moved = sqrt((p[0] - p0[0]) ** 2 + (p[1] - p0[1]) ** 2)
            if moved >= dist_m:
                self.stop()
                return True
            self.drive.drive(-C.REVERSE_SPEED, -C.REVERSE_SPEED)
            sleep_ms(C.CONTROL_PERIOD_MS)
        self.stop()
        return False

    # ------------------------------------------------------------------ stage 1
    def to_mission_site(self):
        """Start (random pose) -> within MISSION_SITE_STOP_RADIUS_M of the fire site.
        The site is the OTHER landing square (top<->bottom)."""
        p = self.pose(wait_s=5)
        if p is None:
            log("NAV1: no pose, marker not visible")
            return False
        self.start_side = "TOP" if p[1] > C.ARENA_Y_M / 2 else "BOTTOM"
        y_site = C.LANDING_Y_BOTTOM_M if self.start_side == "TOP" else C.LANDING_Y_TOP_M
        self.site = (C.LANDING_X_M, y_site)
        log("NAV1: start", self.start_side, "pose", p, "-> site", self.site)
        res = self.go_to(self.site[0], self.site[1], tol=C.MISSION_SITE_STOP_RADIUS_M,
                         front_stop_m=C.MISSION_FRONT_STOP_M)
        log("NAV1 result:", res)
        return res in ("ARRIVED", "FRONT_STOP")

    # ------------------------------------------------------------------ stage 3
    def crossing_lane_y(self):
        return C.LIMBO_LANE_Y_M if C.CROSSING_CHOICE == "LIMBO" else C.LOG_LANE_Y_M

    def _nearest_row(self, y):
        rows = C.OBSTACLE_ROWS_Y_M
        return min(range(len(rows)), key=lambda i: abs(rows[i] - y))

    def sidestep(self):
        """Blocked while heading +x: shift one row left (+y) or right (-y), preferring the side
        toward the limbo/log lane and requiring side clearance. Returns True if the shift finished."""
        f, r, l = self.sonar.read(block=True)
        p = self.pose()
        if p is None:
            return False
        x, y, _ = p
        idx = self._nearest_row(y)
        target_y = self.crossing_lane_y()
        options = []
        for d, clear in ((+1, l), (-1, r)):          # +1 = left = +y when facing +x
            j = idx + d
            if j < 0 or j >= len(C.OBSTACLE_ROWS_Y_M) or clear < C.SIDE_CLEAR_MIN_M:
                continue
            options.append((abs(C.OBSTACLE_ROWS_Y_M[j] - target_y), -clear, d, j))
        log("NAV3: blocked at", (round(x, 2), round(y, 2)), "sonar F/R/L", (f, r, l), "options", options)
        if not options:
            return False
        _, _, d, j = min(options)
        new_y = C.OBSTACLE_ROWS_Y_M[j]
        if not self.turn_to(d * pi / 2):
            return False
        res = self.go_to(x, new_y, avoid=True)
        log("NAV3: sidestep to row", j, "y=%.2f" % new_y, "->", res)
        return res == "ARRIVED"

    def traverse_obstacles(self):
        """Face +x and drive until x >= OBSTACLES_CLEAR_X_M, sidestepping whenever blocked.
        (Exactly one obstacle per row, so some lane is always open at each column.)"""
        for _ in range(C.MAX_SIDESTEPS + 1):
            if not self.turn_to(0.0):
                return False
            p = self.pose()
            if p is None:
                return False
            if p[0] >= C.OBSTACLES_CLEAR_X_M:
                return True
            lane_y = C.OBSTACLE_ROWS_Y_M[self._nearest_row(p[1])]
            res = self.go_to(C.OBSTACLES_CLEAR_X_M, lane_y, avoid=True)
            if res == "ARRIVED":
                return True
            if res == "BLOCKED":
                if not self.sidestep():
                    return False
                continue
            return False
        return False

    def cross_to_goal(self):
        """Line up with the limbo/log lane, then drive straight through into the goal zone."""
        lane = self.crossing_lane_y()
        approach_x = C.LIMBO_LOG_X_M - C.CROSSING_APPROACH_M
        res = self.go_to(approach_x, lane, avoid=True)
        log("NAV3: line-up", res)
        if res != "ARRIVED":
            return False
        if not self.turn_to(0.0):
            return False
        # No obstacle avoidance here: the bar/walls are not reliably seen by the sonar.
        res = self.go_to(C.GOAL_TARGET_X_M, lane, avoid=False,
                         speed=C.CROSSING_SPEED, timeout_s=C.CROSSING_TIMEOUT_S)
        log("NAV3: crossing", res)
        return res == "ARRIVED"

    def to_goal(self):
        """After the mission: back away from the pedestal, pass obstacles, cross, enter goal zone."""
        log("NAV3: backing away")
        self.reverse_by(C.POST_MISSION_BACKUP_M)
        if not self.traverse_obstacles():
            log("NAV3: failed in obstacle field")
            return False
        return self.cross_to_goal()