import csv
import math
import mujoco

model = mujoco.MjModel.from_xml_path("leg.xml")
data = mujoco.MjData(model)

duration = 10.0          # seconds to record
log_period = 0.01        # 0.01 s = 100 Hz
next_log = 0.0
rows = 0

with open("imu_log.csv", "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["time", "hip_q", "knee_q", "ax", "ay", "az", "gx", "gy", "gz"])

    while data.time < duration:
        t = data.time
        data.ctrl[0] = 0.6 * math.sin(2.0 * t)
        data.ctrl[1] = 0.5 * (1.0 - math.cos(2.0 * t))

        mujoco.mj_step(model, data)

        if data.time >= next_log:
            accel = data.sensor("imu_accel").data
            gyro = data.sensor("imu_gyro").data
            writer.writerow([
                f"{data.time:.4f}",
                f"{data.qpos[0]:.5f}", f"{data.qpos[1]:.5f}",
                f"{accel[0]:.5f}", f"{accel[1]:.5f}", f"{accel[2]:.5f}",
                f"{gyro[0]:.5f}", f"{gyro[1]:.5f}", f"{gyro[2]:.5f}",
            ])
            next_log += log_period
            rows += 1

print(f"Saved {rows} rows to imu_log.csv")
