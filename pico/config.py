# config.py -- EVERY tunable number lives here. Edit this file, not the logic.
#   VERIFY  = placeholder guessed from the arena docs/image. Check against the real arena.
#   MEASURE = you must measure this on your own OTV.
#   TUNE    = starting value for a control gain; adjust during testing.

# ChatGPT has been used in the creation of this config.py file
# soley for the purpose of error checking pins, variable name
# consistency checks, comment writing, and intializing placeholders

from math import pi

# =====================================================================
# 1. WHICH STAGES RUN  (main.py)  -- flip these to test pieces alone
# =====================================================================
RUN_NAV_TO_MISSION = True    # stage 1: drive from start to the fire site
RUN_MISSION        = True    # stage 2: topography + flame count + extinguish
RUN_NAV_TO_GOAL    = True    # stage 3: back away, pass obstacles, cross limbo/log, enter goal zone
ABORT_ON_STAGE_FAIL = False  # True = stop everything if a stage reports failure
START_DELAY_S      = 3       # pause after boot before moving
SEND_MISSION_TO_VISION = True  # False = never transmit mission values (bench testing)
VERBOSE            = True

# =====================================================================
# 2. PICO 2 PINS (GP numbers)
# =====================================================================
UART_ID     = 0
PIN_UART_TX = 0      # GP0 -> ESP32 GPIO18 (U1RXD)
PIN_UART_RX = 1      # GP1 <- ESP32 GPIO17 (U1TXD)
UART_BAUD   = 115200

# Cytron MDD3A (dual-PWM mode: one PWM per input, no direction pin)
PIN_M1A, PIN_M1B = 9, 8
PIN_M2A, PIN_M2B = 7, 6

# HC-SR04P x3, one shared trigger
PIN_US_TRIG       = 18
PIN_US_ECHO_FRONT = 21
PIN_US_ECHO_RIGHT = 20
PIN_US_ECHO_LEFT  = 19

PIN_SERVO     = 15    # DS3218 signal
PIN_FLAME_ADC = 26    # PLACEHOLDER (GP26/ADC0) -- NOT WIRED. Only used if FLAME_SENSING_ENABLED.
RESERVED_PINS = (16, 17)   # occupied, do not use

# =====================================================================
# 3. MOTORS
# =====================================================================
LEFT_MOTOR_CHANNEL = 1   # which MDD3A channel is the LEFT wheel (1 or 2). Find with test_motors.py
INVERT_LEFT   = False    # flip if "forward" spins that wheel backwards
INVERT_RIGHT  = False
MOTOR_PWM_HZ  = 10000
MOTOR_MIN_DUTY = 0.0     # MEASURE: 0..1 stiction compensation added to any non-zero command

# =====================================================================
# 4. SERVO / EXTINGUISHER ARM
# =====================================================================
SERVO_PWM_HZ    = 50
SERVO_MIN_US    = 500     # DS3218: ~500..2500 us. VERIFY on your unit.
SERVO_MAX_US    = 2500
SERVO_RANGE_DEG = 180     # angle that corresponds to SERVO_MAX_US
SERVO_MIN_DEG   = 0       # software limits -- MEASURE so the mechanism never hits a hard stop
SERVO_MAX_DEG   = 180
SERVO_REST_DEG  = 90
SERVO_STEP_DEG       = 2  # slow-move resolution
SERVO_STEP_DELAY_MS  = 15

# =====================================================================
# 5. ULTRASONICS
# =====================================================================
US_SPEED_OF_SOUND_M_S = 343.0
US_TIMEOUT_US   = 12000   # ~2 m max range; raise if you need farther
US_MAX_RANGE_M  = 2.0
US_PING_PERIOD_MS = 60    # HC-SR04 needs >= ~60 ms between pings
US_FILTER_SAMPLES = 3     # rolling median length
# distance from each sensor face to the OTV's outer edge, subtracted from readings (MEASURE)
US_OFFSET_FRONT_M = 0.0
US_OFFSET_RIGHT_M = 0.0
US_OFFSET_LEFT_M  = 0.0

# =====================================================================
# 6. ARUCO MARKER / POSE OFFSETS
# =====================================================================
# Navigation uses a "reference point" on the OTV. Default = marker centre (all zeros).
# Recommended: put the reference point at the OTV NOSE so "within 150 mm of the fire site"
# (and "completely into the goal zone") are measured from the nose / tail correctly.
REF_POINT_FORWARD_OF_MARKER_M = 0.0   # MEASURE: + = reference point is ahead of marker centre
REF_POINT_LEFT_OF_MARKER_M    = 0.0   # MEASURE: + = reference point is to the left of marker centre
MARKER_HEADING_OFFSET_RAD     = 0.0   # MEASURE: add if marker is mounted rotated vs. OTV forward
POSE_STALE_MS = 400                   # pose older than this is treated as "not visible"
POSE_WAIT_S   = 1.0                   # how long a stage waits for a fresh pose before giving up

# =====================================================================
# 7. ARENA GEOMETRY (metres, vision-system frame)   -- ALL VERIFY
# =====================================================================
ARENA_X_M, ARENA_Y_M = 4.0, 2.0
LANDING_X_M        = 0.55    # VERIFY: x of both start/mission squares
LANDING_Y_TOP_M    = 1.45    # VERIFY
LANDING_Y_BOTTOM_M = 0.55    # VERIFY
OBSTACLE_COL_X_M   = (1.5, 2.3)            # from arena doc
OBSTACLE_ROWS_Y_M  = (0.5, 1.0, 1.5)       # VERIFY: ascending y; one obstacle per row
OBSTACLES_CLEAR_X_M = 2.75   # VERIFY: x beyond which the 2nd column is fully behind you
LIMBO_LOG_X_M      = 3.3     # VERIFY: x of the orange limbo/log bar
GOAL_ZONE_X_MIN_M  = 3.5     # VERIFY: goal zone starts here
OTV_LENGTH_M       = 0.25    # MEASURE
GOAL_MARGIN_M      = 0.10
GOAL_TARGET_X_M    = min(GOAL_ZONE_X_MIN_M + OTV_LENGTH_M + GOAL_MARGIN_M, ARENA_X_M - 0.05)
CROSSING_CHOICE    = "LOG"   # "LOG" (drive over, bottom half) or "LIMBO" (drive under, top half)
LOG_LANE_Y_M       = 0.5     # VERIFY
LIMBO_LANE_Y_M     = 1.5     # VERIFY: centre of the passage between the 22 cm side walls
CROSSING_APPROACH_M = 0.35   # line up this far before the bar

# =====================================================================
# 8. NAVIGATION TUNING
# =====================================================================
DRIVE_SPEED      = 0.60   # TUNE cruise (0..1)
DRIVE_SPEED_MIN  = 0.35   # TUNE slowest forward command
TURN_SPEED_MAX   = 0.55   # TUNE
TURN_SPEED_MIN   = 0.35   # TUNE: smallest command that still turns the OTV
KP_TURN          = 0.8    # TUNE speed per radian of heading error
KP_HEADING       = 0.9    # TUNE steering while driving
HEADING_TOL_RAD  = 0.06   # ~3.4 deg
TURN_SETTLE_COUNT = 2
TURN_IN_PLACE_RAD = 0.5   # if heading error is bigger than this, stop and turn first
POSITION_TOL_M   = 0.05
SLOWDOWN_DIST_M  = 0.30
HEADING_FREEZE_DIST_M = 0.08   # stop steering this close to the target
CONTROL_PERIOD_MS = 30
TURN_TIMEOUT_S   = 8
DRIVE_TIMEOUT_S  = 25
REVERSE_SPEED    = 0.45

# Stage 1
MISSION_SITE_STOP_RADIUS_M = 0.150  # spec: within 150 mm of the fire site (CONFIRM what it is measured from)
MISSION_FRONT_STOP_M       = 0.03   # hard stop if front sonar sees the pedestal this close (MEASURE)

# Stage 3
POST_MISSION_BACKUP_M   = 0.25
OBSTACLE_FRONT_STOP_M   = 0.30   # TUNE: front distance that counts as "blocked"
SIDE_CLEAR_MIN_M        = 0.25   # TUNE: side must read at least this to sidestep that way
MAX_SIDESTEPS           = 6
CROSSING_SPEED          = 0.60
CROSSING_TIMEOUT_S      = 15

# =====================================================================
# 9. FIRE MISSION
# =====================================================================
# While the real sensing hardware isn't built, the mission transmits these MANUAL values.
# Set to False once the hooks in mission.py are implemented. LOUD warning is printed when True.
MISSION_USE_MANUAL_VALUES = True
MANUAL_TOPOGRAPHY       = "TOP_A"          # "TOP_A" | "TOP_B" | "TOP_C"
MANUAL_NUM_FLAMES       = 3                # 1..5 (middle flame counts)
MANUAL_FLAME_ANGLES_DEG = (60, 90, 120)    # fake sweep result so the extinguish routine can be tested

# Topography classification: fill each with a measured height profile (list of mm) taken
# with whatever sensor you use in mission.read_topography_profile().
TOPO_TEMPLATES = {"TOP_A": None, "TOP_B": None, "TOP_C": None}

# Flame sweep (only used if you mount an analog flame sensor on the servo arm)
FLAME_SENSING_ENABLED = False
FLAME_ACTIVE_LOW      = True    # most IR flame modules read LOWER when a flame is present
FLAME_THRESHOLD       = 0.25    # TUNE: normalised intensity (0..1) above which = flame
FLAME_SAMPLES         = 5
SCAN_MIN_DEG, SCAN_MAX_DEG, SCAN_STEP_DEG = 40, 140, 2   # MEASURE for your geometry
SCAN_SETTLE_MS        = 60
FLAME_MIN_SEPARATION_DEG = 8
MIDDLE_CANDLE_ANGLE_DEG  = 90   # MEASURE: servo angle that points at the centre candle
MIDDLE_CANDLE_TOL_DEG    = 8

# Extinguish motion (placeholder: dwell + wipe) -- redesign for your mechanism. No residue allowed!
EXT_DWELL_MS = 800
EXT_WIPE_DEG = 10