import time
import math
import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("leg.xml")
data = mujoco.MjData(model)

last_print = 0.0

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        step_start = time.time()
        t = data.time

        data.ctrl[0] = 0.6 * math.sin(2.0 * t)
        data.ctrl[1] = 0.5 * (1.0 - math.cos(2.0 * t))

        mujoco.mj_step(model, data)

        # Print IMU readings every 0.5 s
        if t - last_print >= 0.5:
            accel = data.sensor("imu_accel").data
            gyro = data.sensor("imu_gyro").data
            print(
                f"t={t:5.2f}s | "
                f"accel=[{accel[0]:6.2f}, {accel[1]:6.2f}, {accel[2]:6.2f}] m/s² | "
                f"gyro=[{gyro[0]:5.2f}, {gyro[1]:5.2f}, {gyro[2]:5.2f}] rad/s"
            )
            last_print = t

        viewer.sync()

        time_until_next_step = model.opt.timestep - (time.time() - step_start)
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)
