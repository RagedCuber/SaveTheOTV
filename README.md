### In light of my groupmembers having suboptimal skills overall
They do not function as proper meatAPIs for ENES100, so I shall replace them all
Fear me, for I have become claude, the replacer of jobs
(yes im taking all these kids jobs)

#### File structure: 
###### /pico
**mainpy:** total integration of all other non-test files (below)\
**config.py:** initialize all constants. (VERIFY) to check irl\
**navigation.py:** general use navigation code segments\
**mission.py:** integrate hardware controls (below) to perform mission duties\
**drivers.py:** general hardware manipulation callable functions\
**vision_link.py:** name\
**util.py:** efficiency code, shared functions for debug/gen. use\
**test_link.py:** testing ESP32/Pico2 UART link\
**test_motors.py:** drivetrain motor re-identification\
**test_ultrasonics.py:** return ultrasonic distance outputs\
**test_servo.py:** slow sweep servo\
**test_nav.py:** configurable step by step instructions for nav\
**test_mission.py:** fire mission executable stationary (non-drivetrain involved) code\

###### /esp32
**main.py:** establish link with vision system, then repeatedly query vision system and relay to pico using UART\
