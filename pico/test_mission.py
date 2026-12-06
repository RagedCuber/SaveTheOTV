# test_mission.py -- runs ONLY the fire mission (OTV does not move). Park it in front of the pedestal.
# While config.MISSION_USE_MANUAL_VALUES is True it transmits the MANUAL_* values.
# Set SEND_MISSION_TO_VISION=False in config.py for a transmit-free dry run.
from drivers import Servo, Ultrasonics
from vision_link import VisionLink
from mission import FireMission

servo, sonar, vision = Servo(), Ultrasonics(), VisionLink()
try:
    assert vision.wait_for_link(60), "no link from ESP32"
    print(FireMission(vision, servo, sonar).run())
finally:
    servo.detach()