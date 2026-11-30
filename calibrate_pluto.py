from plutocontrol import Pluto
import time

ip = input("Enter Pluto IP address: ").strip()

pluto = Pluto(ip=ip)
pluto.connect()

try:
    time.sleep(2)

    print("Keep the drone stationary and level.")
    input("Press Enter to calibrate accelerometer: ")

    pluto.calibrate_acceleration()
    time.sleep(5)

    print("Roll:", pluto.get_roll())
    print("Pitch:", pluto.get_pitch())

finally:
    pluto.disconnect()
