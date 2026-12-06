# Miefmeise – standalone firmware for Raspberry Pi Pico W + Sensirion SCD30 + MG90S (MicroPython)
#
# Wiring (physical pin numbers on the Pico):
#   SCD30 VIN  -> 3V3(OUT) pin 36     SCD30 GND -> GND pin 38
#   SCD30 SDA  -> GP4      pin 6      SCD30 SCL -> GP5 pin 7      SCD30 SEL -> leave open (I2C)
#   Servo red  -> VBUS     pin 40     Servo brown -> GND          Servo orange -> GP15 pin 20
from machine import Pin, I2C, PWM
import time, struct

# ---------- Settings ----------
THRESHOLD  = 1000   # ppm: above this the bird tips over
HYSTERESIS = 100    # ppm: it only stands up again below THRESHOLD - HYSTERESIS
POS_UP     = 60     # servo position -100 .. +100 (same scale as the ESPHome configs) – adjust!
POS_DOWN   = -60
MOVE_TIME  = 1.5    # seconds per movement
INTERVAL   = 5      # SCD30 measurement interval in seconds
# ------------------------------

led = Pin("LED", Pin.OUT)
i2c = I2C(0, sda=Pin(4), scl=Pin(5), freq=50_000)   # SCD30: max. 100 kHz, uses clock stretching
ADDR = 0x61
servo = PWM(Pin(15)); servo.freq(50); servo.duty_u16(0)

def crc8(data):
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc

def cmd(c, arg=None):
    buf = bytes([c >> 8, c & 0xFF])
    if arg is not None:
        a = bytes([arg >> 8, arg & 0xFF])
        buf += a + bytes([crc8(a)])
    i2c.writeto(ADDR, buf)

def read_words(c, n):
    cmd(c); time.sleep_ms(5)
    raw = i2c.readfrom(ADDR, n * 3)
    out = []
    for i in range(n):
        w = raw[i*3:i*3+2]
        if crc8(w) != raw[i*3+2]:
            raise ValueError("CRC")
        out.append(w)
    return out

def scd30_start():
    cmd(0x4600, INTERVAL); time.sleep_ms(10)    # measurement interval
    cmd(0x0010, 0)                              # start continuous measurement (no pressure compensation)

def scd30_read():
    if read_words(0x0202, 1)[0] != b"\x00\x01":  # data ready?
        return None
    w = read_words(0x0300, 6)
    co2, temp, hum = (struct.unpack(">f", w[i] + w[i+1])[0] for i in (0, 2, 4))
    return co2, temp, hum

def pulse(pos):   # -100..100 -> 0.5..2.5 ms at 50 Hz
    return int((1.5 + pos / 100) / 20 * 65535)

current = None
def move(target):
    global current
    start = target if current is None else current
    steps = 40
    for i in range(1, steps + 1):
        servo.duty_u16(pulse(start + (target - start) * i / steps))
        time.sleep(MOVE_TIME / steps)
    time.sleep(0.3)
    servo.duty_u16(0)          # release the servo: no humming, no jitter
    current = target

time.sleep(1)
scd30_start()
down = None
print("Miefmeise running")

while True:
    try:
        m = scd30_read()
    except (OSError, ValueError) as e:
        print("sensor error:", e); m = None
    if m:
        co2, temp, hum = m
        new = down
        if co2 > THRESHOLD:
            new = True
        elif co2 < THRESHOLD - HYSTERESIS or down is None:
            new = False
        print("CO2 %4.0f ppm  %4.1f C  %3.0f %%  -> %s" % (co2, temp, hum, "down" if new else "up"))
        if new != down:
            down = new
            led.value(down)
            move(POS_DOWN if down else POS_UP)
    time.sleep(1)
