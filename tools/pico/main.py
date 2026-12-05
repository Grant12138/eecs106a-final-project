import math
from machine import Pin, PWM

servo = PWM(Pin(0))
servo.freq(50)

# z is the gap between the claw's jaws, in mm: 0 is fully closed, MAX_GAP_MM fully open.
# The servo settings at the two ends (duty_u16 at 50 Hz: 3277 is a 1.0 ms pulse), found with
# tools/pico/calibrate_servo.py on the assembled claw: at DUTY_CLOSED the jaws are closed
# without the servo straining (they first touch at 6977), and at DUTY_OPEN they're
# MAX_GAP_MM apart.
DUTY_CLOSED = 6727
DUTY_OPEN = 3277
MAX_GAP_MM = 70.68


def z_to_duty(z):
  # The gap is MAX_GAP_MM x sin(angle), with the angle 0 (closed) to 90 (open) degrees
  ratio_z = max(0.0, min(1.0, z / MAX_GAP_MM))
  angle_deg = math.degrees(math.asin(ratio_z))
  angle_deg = max(0.0, min(90.0, angle_deg))
  duty = int(DUTY_CLOSED + (angle_deg / 90.0) * (DUTY_OPEN - DUTY_CLOSED))
  return angle_deg, duty


# Start closed, so a restart while holding the box keeps holding it
servo.duty_u16(DUTY_CLOSED)
print("Ready! Enter z:")

while True:
  try:
    text = input()
    z = float(text.strip())
    angle, duty = z_to_duty(z)
    servo.duty_u16(duty)
    print("z =", z, "-> angle =", round(angle, 2), "deg, duty =", duty)
  except ValueError:
    print("Invalid:", text)
  except EOFError:
    break
