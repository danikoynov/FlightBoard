import time
import board
import busio
import math
from imu import IMU9250

i2c = busio.I2C(board.SCL, board.SDA)
imu = IMU9250(i2c)

while True:
    acc = imu.get_acceleration()
    gyro = imu.get_gyroscope()
    print(f"Ax: {acc[0]} | Ay: {acc[1]} | Az {acc[2]}")
    print(f"Gx: {gyro[0]} | Gy: {gyro[1]} | Gz {gyro[2]}")
    total_acc = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
    temp = imu.get_temperature()
    print(f"Temp: {temp}")
    time.sleep(1)
    continue
