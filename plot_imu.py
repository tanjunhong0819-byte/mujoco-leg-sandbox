import csv
import matplotlib.pyplot as plt

time, hip_q, knee_q, ax, az, gy = [], [], [], [], [], []

with open("imu_log.csv", "r") as f:
    reader = csv.DictReader(f)
    for row in reader:
        time.append(float(row["time"]))
        hip_q.append(float(row["hip_q"]))
        knee_q.append(float(row["knee_q"]))
        ax.append(float(row["ax"]))
        az.append(float(row["az"]))
        gy.append(float(row["gy"]))

fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)

# 1. Joint angles
axes[0].plot(time, hip_q, label="hip_q (rad)")
axes[0].plot(time, knee_q, label="knee_q (rad)")
axes[0].set_ylabel("Angle (rad)")
axes[0].set_title("MuJoCo Leg Joint Angles & Virtual Shin IMU (100 Hz)")
axes[0].legend(loc="upper right")
axes[0].grid(True, alpha=0.3)

# 2. Linear acceleration
axes[1].plot(time, ax, label="ax (m/s²)")
axes[1].plot(time, az, label="az (m/s²)")
axes[1].set_ylabel("Accel (m/s²)")
axes[1].legend(loc="upper right")
axes[1].grid(True, alpha=0.3)

# 3. Angular velocity
axes[2].plot(time, gy, label="gy (rad/s)", color="tab:green")
axes[2].set_ylabel("Gyro (rad/s)")
axes[2].set_xlabel("Time (s)")
axes[2].legend(loc="upper right")
axes[2].grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig("imu_plot.png", dpi=150)
print("Saved imu_plot.png")
