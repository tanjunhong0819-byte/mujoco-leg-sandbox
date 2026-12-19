import csv
import math
import random
import mujoco

random.seed(42)  # reproducible noise

ACCEL_NOISE_STD = 0.15  # m/s^2
GYRO_NOISE_STD = 0.05   # rad/s

model = mujoco.MjModel.from_xml_path("leg.xml")
data = mujoco.MjData(model)

rows = 0
next_log = 0.0

with open("imu_log.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["time", "hip_q", "knee_q", "ax", "ay", "az", "gx", "gy", "gz"])

    while data.time <= 10.0:
        t = data.time
        data.ctrl[0] = 0.6 * math.sin(2.0 * t)
        data.ctrl[1] = 0.5 * (1.0 - math.cos(2.0 * t))

        mujoco.mj_step(model, data)

        if data.time >= next_log:
            accel = data.sensor("imu_accel").data
            gyro = data.sensor("imu_gyro").data

            ax = accel[0] + random.gauss(0.0, ACCEL_NOISE_STD)
            ay = accel[1] + random.gauss(0.0, ACCEL_NOISE_STD)
            az = accel[2] + random.gauss(0.0, ACCEL_NOISE_STD)
            gx = gyro[0] + random.gauss(0.0, GYRO_NOISE_STD)
            gy = gyro[1] + random.gauss(0.0, GYRO_NOISE_STD)
            gz = gyro[2] + random.gauss(0.0, GYRO_NOISE_STD)

            writer.writerow([
                f"{data.time:.4f}",
                f"{data.qpos[0]:.5f}",
                f"{data.qpos[1]:.5f}",
                f"{ax:.5f}", f"{ay:.5f}", f"{az:.5f}",
                f"{gx:.5f}", f"{gy:.5f}", f"{gz:.5f}",
            ])
            rows += 1
            next_log += 0.01  # 100 Hz

print(f"Saved {rows} rows to imu_log.csv (with Gaussian IMU noise)")
