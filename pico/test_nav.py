# test_nav.py -- exercises navigation ONLY (no mission code). Pick tests in TESTS.
#   TURN      face heading TURN_TARGET_RAD
#   GOTO      drive to (GOTO_X, GOTO_Y)
#   BACKUP    reverse 0.25 m
#   OBSTACLES face +x and pass the obstacle field (stage 3 part 1)
#   GOAL      full stage 3 (backup + obstacles + limbo/log + goal)
#   SITE      full stage 1 (drive to the fire site)
from math import pi
from drivers import Drivetrain, Ultrasonics
from vision_link import VisionLink
from navigation import Navigator

TESTS = ["TURN"]
TURN_TARGET_RAD = 1.0
GOTO_X, GOTO_Y = 4.0, 1.0

drive, sonar, vision = Drivetrain(), Ultrasonics(), VisionLink()
nav = Navigator(drive, sonar, vision)
try:
    assert vision.wait_for_link(60), "no link from ESP32"
    for t in TESTS:
        print("== test", t)
        if t == "TURN":
            print(nav.turn_to(TURN_TARGET_RAD))
        elif t == "GOTO":
            print(nav.go_to(GOTO_X, GOTO_Y))
        elif t == "BACKUP":
            print(nav.reverse_by(0.25))
        elif t == "OBSTACLES":
            print(nav.traverse_obstacles())
        elif t == "GOAL":
            print(nav.to_goal())
        elif t == "SITE":
            print(nav.to_mission_site())
        print("final pose", nav.pose(), "sonar F/R/L", sonar.read())
finally:
    drive.stop()