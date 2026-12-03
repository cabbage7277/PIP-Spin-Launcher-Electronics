import time
from machine import Pin, I2C, PWM
from bmp280 import BMP280

# --- Configuration ---
SEA_LEVEL_HPA = 1013.25
LAUNCH_ALT_THRESHOLD = 10.0   # Meters above ground to arm deployment
APOGEE_DROP_THRESHOLD = 2.0   # Meters dropped from peak to confirm apogee
SERVO_LOCKED_ANGLE = 0        # Angle before apogee
SERVO_DEPLOY_ANGLE = 90       # Angle at apogee

# --- Hardware Setup ---
i2c = I2C(0, sda=Pin(0), scl=Pin(1), freq=400000)
bmp = BMP280(i2c)

servo = PWM(Pin(15))
servo.freq(50)

def set_servo_angle(angle):
    # Maps 0-180 degrees to 16-bit duty cycle (approx 0.5ms to 2.5ms pulse)
    min_duty = 1638
    max_duty = 8192
    duty = int(min_duty + (angle / 180) * (max_duty - min_duty))
    servo.duty_u16(duty)

def get_altitude():
    # Calculate altitude in meters from pressure (Pa)
    pressure_hpa = bmp.pressure / 100.0
    return 44330.0 * (1.0 - (pressure_hpa / SEA_LEVEL_HPA) ** (1.0 / 5.255))

# --- Initialization ---
set_servo_angle(SERVO_LOCKED_ANGLE)
time.sleep(2)  # Allow sensor to stabilize

# Calibrate ground level using an average of 20 readings
ground_alt = sum(get_altitude() for _ in range(20)) / 20.0
max_alt = 0.0
armed = False
deployed = False

print(f"Calibrated. Ground Altitude: {ground_alt:.2f} m")

# --- Main Flight Loop ---
while not deployed:
    # Simple 5-sample moving average to filter barometric noise
    current_alt = (sum(get_altitude() for _ in range(5)) / 5.0) - ground_alt

    # 1. Arm the system once the rocket clears the launch threshold
    if not armed and current_alt > LAUNCH_ALT_THRESHOLD:
        armed = True
        print("System ARMED")

    # 2. Track peak altitude
    if current_alt > max_alt:
        max_alt = current_alt

    # 3. Detect Apogee (altitude drops below peak by threshold while armed)
    if armed and (max_alt - current_alt) >= APOGEE_DROP_THRESHOLD:
        print(f"APOGEE DETECTED at {max_alt:.2f} m! Actuating servo...")
        set_servo_angle(SERVO_DEPLOY_ANGLE)
        deployed = True

    time.sleep(0.05)  # 20Hz loop rate
