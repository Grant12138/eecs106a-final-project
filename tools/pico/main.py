import math
from machine import Pin, PWM

servo = PWM(Pin(0))
servo.freq(50)

DUTY_0_DEG = 3277
DUTY_90_DEG = 4915


def z_to_duty(z):
  ratio_z = max(0.0, min(1.0, z / 70.0))
  angle_deg = math.degrees(math.asin(ratio_z))
  angle_deg = max(0.0, min(90.0, angle_deg))
  duty = int(DUTY_0_DEG + (angle_deg / 90.0) * (DUTY_90_DEG - DUTY_0_DEG))
  return angle_deg, duty


servo.duty_u16(DUTY_0_DEG)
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
