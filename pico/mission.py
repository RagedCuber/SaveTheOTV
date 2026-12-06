# mission.py -- the FIRE SUPPRESSION task. Does not move the OTV (no drivetrain access on purpose),
# so it can be tested with the OTV sitting in front of the pedestal.
#
# Order matters: identify topography -> transmit -> count flames -> transmit -> extinguish.
# (Count BEFORE extinguishing; transmit each value exactly once.)
#
# HARDWARE HOOKS you must implement for the real thing are marked  TODO(hardware).
from time import sleep_ms
from machine import ADC, Pin
import config as C
from util import log


class FireMission:
    def __init__(self, vision, servo, sonar):
        self.vision = vision
        self.servo = servo
        self.sonar = sonar
        self.adc = ADC(Pin(C.PIN_FLAME_ADC)) if C.FLAME_SENSING_ENABLED else None

    # ---------------------------------------------------------------- transmit
    def _tx(self, kind, value):
        if not C.SEND_MISSION_TO_VISION:
            log("MISSION: (not sent, SEND_MISSION_TO_VISION=False)", kind, value)
            return True
        ok = self.vision.send_mission(kind, value)
        log("MISSION: sent", kind, value, "acked" if ok else "NO ACK")
        return ok

    # ---------------------------------------------------------------- topography
    def read_topography_profile(self):
        """TODO(hardware): return a list of height samples (mm) across the topography, using whatever
        sensor you choose (e.g. the servo sweeping a distance sensor over it). The list length and
        order must match the TOPO_TEMPLATES you recorded."""
        raise NotImplementedError("implement read_topography_profile() for your sensor")

    def classify_topography(self, profile):
        best, best_err = None, None
        for name, tpl in C.TOPO_TEMPLATES.items():
            if not tpl or len(tpl) != len(profile):
                continue
            err = sum((a - b) ** 2 for a, b in zip(profile, tpl))
            if best_err is None or err < best_err:
                best, best_err = name, err
        if best is None:
            raise ValueError("fill C.TOPO_TEMPLATES with measured profiles first")
        return best

    def identify_topography(self):
        if C.MISSION_USE_MANUAL_VALUES:
            log("MISSION: *** MANUAL topography (not measured) ***", C.MANUAL_TOPOGRAPHY)
            return C.MANUAL_TOPOGRAPHY
        return self.classify_topography(self.read_topography_profile())

    # ---------------------------------------------------------------- flames
    def _flame_intensity(self):
        """0..1, higher = more flame. Averages FLAME_SAMPLES ADC reads.
        TODO(hardware): replace if your flame sensor isn't a simple analog module on PIN_FLAME_ADC."""
        total = 0
        for _ in range(C.FLAME_SAMPLES):
            total += self.adc.read_u16()
        raw = total / C.FLAME_SAMPLES / 65535
        return (1.0 - raw) if C.FLAME_ACTIVE_LOW else raw

    def scan_flames(self):
        """Returns a sorted list of servo angles (deg), one per detected flame (middle flame included)."""
        if C.MISSION_USE_MANUAL_VALUES or not C.FLAME_SENSING_ENABLED:
            log("MISSION: *** MANUAL flame list (not measured) ***", C.MANUAL_FLAME_ANGLES_DEG)
            return sorted(C.MANUAL_FLAME_ANGLES_DEG)[:C.MANUAL_NUM_FLAMES]
        angles, vals = [], []
        a = C.SCAN_MIN_DEG
        self.servo.move(a)
        while a <= C.SCAN_MAX_DEG:
            self.servo.write(a)
            sleep_ms(C.SCAN_SETTLE_MS)
            angles.append(a)
            vals.append(self._flame_intensity())
            a += C.SCAN_STEP_DEG
        # group contiguous above-threshold samples -> centroid angle per flame
        flames, group = [], []
        for ang, v in zip(angles, vals):
            if v >= C.FLAME_THRESHOLD:
                group.append((ang, v))
            elif group:
                flames.append(self._centroid(group))
                group = []
        if group:
            flames.append(self._centroid(group))
        merged = []
        for f in flames:                       # merge flames closer than the min separation
            if merged and f - merged[-1] < C.FLAME_MIN_SEPARATION_DEG:
                merged[-1] = (merged[-1] + f) / 2
            else:
                merged.append(f)
        log("MISSION: flame angles", merged)
        return merged

    @staticmethod
    def _centroid(group):
        w = sum(v for _, v in group)
        return sum(a * v for a, v in group) / w

    # ---------------------------------------------------------------- extinguish
    def extinguish_at(self, angle):
        """TODO(hardware): placeholder dwell + wipe. Replace with your real extinguishing motion.
        Must not leave residue; nothing near a flame may be flammable."""
        self.servo.move(angle)
        sleep_ms(C.EXT_DWELL_MS)
        self.servo.move(angle - C.EXT_WIPE_DEG)
        self.servo.move(angle + C.EXT_WIPE_DEG)
        self.servo.move(angle)

    def run(self):
        """Full mission. Returns a dict summary."""
        if C.MISSION_USE_MANUAL_VALUES:
            log("MISSION: !!! MISSION_USE_MANUAL_VALUES is True -- values below are NOT measured !!!")
        self.servo.move(C.SERVO_REST_DEG)

        topo = self.identify_topography()
        self._tx("TOPOGRAPHY", topo)

        flames = self.scan_flames()
        n = max(1, min(5, len(flames)))          # middle flame is always lit and counts
        self._tx("NUM_CANDLES", n)

        # extinguish everything except the middle flame (the one nearest MIDDLE_CANDLE_ANGLE_DEG)
        targets = []
        if flames:
            mid_i = min(range(len(flames)), key=lambda i: abs(flames[i] - C.MIDDLE_CANDLE_ANGLE_DEG))
            if abs(flames[mid_i] - C.MIDDLE_CANDLE_ANGLE_DEG) > C.MIDDLE_CANDLE_TOL_DEG:
                log("MISSION: WARNING no flame near the middle-candle angle; skipping extinguish")
            else:
                targets = [a for i, a in enumerate(flames) if i != mid_i]
        for a in targets:
            log("MISSION: extinguishing flame at", a)
            self.extinguish_at(a)
        self.servo.move(C.SERVO_REST_DEG)
        return {"topography": topo, "num_flames": n, "extinguished": len(targets)}