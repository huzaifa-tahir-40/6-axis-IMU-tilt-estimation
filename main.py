import time
import numpy as np
from mpu6050 import IMU
from plotter import RealtimePlot


plot_acc_meas = RealtimePlot(
    num_signals=3,
    window_size=100,
    labels=["Acc X", "Acc Y", "Acc Z"],
    title="Accelerometer Measured",
    ylabel="Acceleration (m/s²)"
)

plot_acc_meas_n = RealtimePlot(
    num_signals=3,
    window_size=100,
    labels=["Acc X", "Acc Y", "Acc Z"],
    title="Accelerometer Noisy Measured",
    ylabel="Acceleration (m/s²)"
)

plot_acc_filt = RealtimePlot(
    num_signals=3,
    window_size=100,
    labels=["Acc X", "Acc Y", "Acc Z"],
    title="Accelerometer Filtered",
    ylabel="Acceleration (m/s²)"
)

plot_acc = RealtimePlot(
    num_signals=3,
    window_size=100,
    labels=["Acc X", "Acc Y", "Acc Z"],
    title="Accelerometer Raw",
    ylabel="Acceleration (m/s²)"
)

plot_gyr = RealtimePlot(
    num_signals=3,
    window_size=100,
    labels=["Gyro X", "Gyro Y", "Gyro Z"],
    title="MPU6050 Gyroscope",
    ylabel="Angular Velocity (rad/s)"
)

def skew(u):
    return np.array([
        [0,      -u[2],  u[1]],
        [u[2],    0,     -u[0]],
        [-u[1],   u[0],   0]
    ])

def Rodrigues_Rotation(u, theta):

    I = np.eye(3)
    u_hat = skew(u)

    return I + np.sin(theta)*u_hat + (1-np.cos(theta))*(u_hat @ u_hat)
    
def get_roll_pitch(R):

    # World Z points down, so "up" in the body frame is -R[2, :]
    roll = np.arctan2(-R[2,1], -R[2,2])
    pitch = np.arcsin(np.clip(R[2,0], -1.0, 1.0))

    return np.degrees(roll), np.degrees(pitch)

def main():

    Ts = 1/1000
    last_time = time.monotonic()

    # Orientation (Body -> World), starts level with world Z pointing down
    R = np.diag([1.0, -1.0, -1.0])

    gravity = np.array([0.0, 0.0, 9.81])

    mpu6050 = IMU()
    mpu6050.setup()

    while True:

        now = time.monotonic()

        if now - last_time >= Ts:

            dt = now - last_time
            last_time = now
            
            ax, ay, az = mpu6050.read_accelerometer()
            gx, gy, gz = mpu6050.read_gyroscope()
            
            Ax, Ay, Az = mpu6050.read_filtered_accelerometer()
            Gx, Gy, Gz = mpu6050.read_filtered_gyroscope()

            A = np.array([Ax, Ay, Az])
            a = np.array([ax, ay, az])
            omega = np.array([Gx, Gy, Gz])

            # Rotation vector over this timestep
            theta_vec = omega * dt

            theta = np.linalg.norm(theta_vec)

            if theta > 1e-12:

                u = omega / np.linalg.norm(omega)

                dR = Rodrigues_Rotation(u, theta)

                # Update orientation
                R = R @ dR
                
                # Re-orthogonalize rotation matrix
                U, _, Vt = np.linalg.svd(R)
                R = U @ Vt

            # Gravity expressed in body frame
            gravity_pred = R.T @ gravity
            gravity_actual = A / np.linalg.norm(A)
            error = np.cross(gravity_pred, gravity_actual)
            K = 0.02
            delta_theta = K*error
            delta_u = delta_theta / np.linalg.norm(delta_theta)
            dR_corr = Rodrigues_Rotation(delta_u, np.linalg.norm(delta_theta))
            R = R @ dR_corr
            
            # Roll and pitch in degrees
            roll, pitch = get_roll_pitch(R)
            print(f"Roll: {roll:.1f}°, Pitch: {pitch:.1f}°")
            
            # Linear acceleration
            a_m = R @ (A - gravity_pred) + [0, 0, 19.55]
            a_mn = R @ (a - gravity_pred) + [0, 0, 19.55]
            
            print(f"{a_m[0]:.01f}, {a_m[1]:.01f}, {a_m[2]:.01f}, {Gx:.01f}, {Gy:.01f}, {Gz:.01f}")
            
            plot_acc.update([ax, ay, az])
            plot_acc_filt.update([Ax, Ay, Az])
            plot_acc_meas.update(a_m.tolist())
            plot_gyr.update([Gx, Gy, Gz])
            plot_acc_meas_n.update(a_mn.tolist())


if __name__ == "__main__":
    main()
