from machine import Pin
from neopixel import NeoPixel
import time

# Use Pin 48 for most ESP32-S3-DevKitC-1 boards (change to 38 for v1.1 boards)
LED_PIN = 48 

np = NeoPixel(Pin(LED_PIN, Pin.OUT), 1)

while True:
    # Turn LED On (Red at moderate brightness)
    np[0] = (50, 0, 0) 
    np.write()
    time.sleep(0.5)
    
    # Turn LED Off
    np[0] = (0, 0, 0)
    np.write()
    time.sleep(0.5)
