# test_link.py -- confirms the ESP32 -> Pico UART link and shows live pose.
# Prints the raw marker pose AND the reference-point pose (after your marker offsets).
from time import sleep_ms
from vision_link import VisionLink

v = VisionLink()
print("waiting for ESP32 pose frames...")
if not v.wait_for_link(60):
    raise SystemExit("no frames: check TX/RX crossover, common GND, ESP32 running main.py")
while True:
    v.poll()
    print("raw", v.get_raw_pose(), " ref", v.get_pose(), " frames", v.pose_frames, " bad", v.bad_frames)
    sleep_ms(200)