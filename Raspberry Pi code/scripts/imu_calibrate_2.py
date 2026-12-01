import time
import board
import busio
import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

# Initialize I2C (400kHz recommended on Raspberry Pi)
i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
bno = BNO08X_I2C(i2c)

# Enable dynamic calibration and required reports
bno.begin_calibration()
bno.enable_feature(adafruit_bno08x.BNO_REPORT_MAGNETOMETER)
bno.enable_feature(adafruit_bno08x.BNO_REPORT_GAME_ROTATION_VECTOR)

calibration_good_at = None

while True:
    time.sleep(0.1)
    mag_x, mag_y, mag_z = bno.magnetic
    status = bno.calibration_status
    status_name = adafruit_bno08x.REPORT_ACCURACY_STATUS[status]

    print(f"Mag (uT): X={mag_x:.2f}, Y={mag_y:.2f}, Z={mag_z:.2f} | Status: {status_name} ({status})")

    # Status >= 2 means Medium (2) or High (3) accuracy
    if not calibration_good_at and status >= 2:
        calibration_good_at = time.monotonic()

    # Wait 5 seconds after reaching good accuracy before prompting to save
    if calibration_good_at and (time.monotonic() - calibration_good_at > 5.0):
        choice = input("\nAccuracy stable. Enter 'S' to save to flash, or anything else to continue: ")
        if choice.strip().lower() == "s":
            bno.save_calibration_data()
            print("Calibration saved to sensor flash!")
            break
        calibration_good_at = None