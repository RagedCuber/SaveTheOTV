# main.py -- runs the stages selected in config.py (RUN_NAV_TO_MISSION / RUN_MISSION / RUN_NAV_TO_GOAL).
# Save to the Pico as main.py to run automatically at power-up.
from time import sleep, sleep_ms
import config as C
from util import log
from drivers import Drivetrain, Servo, Ultrasonics
from vision_link import VisionLink
from navigation import Navigator
from mission import FireMission


def main():
    drive = Drivetrain()
    servo = Servo()
    sonar = Ultrasonics()
    vision = VisionLink()
    nav = Navigator(drive, sonar, vision)
    mission = FireMission(vision, servo, sonar)
    try:
        log("waiting for ESP32 / vision link...")
        if not vision.wait_for_link(60):
            log("NO LINK from ESP32 -- run test_link_diag.py to find out why. Aborting.")
            return
        log("link OK")

        if C.RUN_VISION_LINK_TEST:
            while True:
                vision.poll()
                log("raw", vision.get_raw_pose(), "ref", vision.get_pose(),
                    "frames", vision.pose_frames, "bad", vision.bad_frames)
                sleep_ms(200)

        servo.write(C.SERVO_REST_DEG)
        log("starting in", C.START_DELAY_S, "s")
        sleep(C.START_DELAY_S)

        stages = (("NAV_TO_MISSION", C.RUN_NAV_TO_MISSION, nav.to_mission_site),
                  ("MISSION", C.RUN_MISSION, mission.run),
                  ("NAV_TO_GOAL", C.RUN_NAV_TO_GOAL, nav.to_goal))
        for name, enabled, fn in stages:
            if not enabled:
                log("--- skipping", name)
                continue
            log("=== stage", name)
            result = fn()
            log("=== stage", name, "->", result)
            if result is False and C.ABORT_ON_STAGE_FAIL:
                log("aborting after failed stage")
                break
        log("done")
    except KeyboardInterrupt:
        log("interrupted")
    finally:
        drive.stop()
        servo.detach()


main()