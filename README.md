Note: Implementation and results are my own. This report is then made by Claude.

# MPU6050 Gravity Cancellation and Tilt Estimation on Raspberry Pi

An accelerometer always measures gravity along with any real motion. This project removes the gravity vector from MPU6050 accelerometer readings by fusing the accelerometer and gyroscope to track the sensor's orientation. The same orientation also gives the roll and pitch angles.

With the sensor held still at a tilt of about 29°, the acceleration reading drops from about 9.8 m/s² to between 0.4 and 0.5 m/s² once the filter settles.

| Before: raw accelerometer | After: gravity removed |
|:---:|:---:|
| ![Raw accelerometer](images/fig3_raw_accelerometer.png) | ![Gravity removed](images/fig1_gravity_removed_filtered.png) |

## How it works

Each loop iteration does the following:

1. Read the accelerometer and gyroscope, convert to SI units and correct the bias.
2. Low-pass filter both signals.
3. Integrate the gyroscope to update the orientation.
4. Use the accelerometer to correct the drift in that orientation.
5. Use the orientation to remove gravity from the accelerometer reading.
6. Extract the roll and pitch angles from the orientation.

### Notation

| Symbol | Meaning |
|---|---|
| $`\mathbf{a}`$ | Accelerometer reading in the body frame (m/s²) |
| $`\boldsymbol{\omega}`$ | Gyroscope reading in the body frame (rad/s) |
| $`R`$ | Rotation matrix from body frame to world frame |
| $`\mathbf{g}_W`$ | Gravity vector in the world frame, $`[0,\ 0,\ 9.81]^T`$ m/s² |
| $`\mathbf{g}_B`$ | Gravity vector in the body frame (m/s²) |
| $`\Delta t`$ | Measured time since the last iteration (s) |
| $`[\mathbf{u}]_\times`$ | Skew-symmetric matrix of the vector $`\mathbf{u}`$ |

## Equations

### 1. Sensor conversion

The accelerometer is set to ±4 g (8192 LSB/g) and the gyroscope to ±500 °/s (65.5 LSB/(°/s)):

```math
\mathbf{a} = 9.81\,\frac{\mathbf{a}_{raw}}{8192} + \mathbf{b}_a
\qquad
\boldsymbol{\omega} = \frac{\pi}{180}\,\frac{\boldsymbol{\omega}_{raw}}{65.5} + \mathbf{b}_g
```

The bias corrections $`\mathbf{b}_a`$ and $`\mathbf{b}_g`$ were found for my sensor:

```math
\mathbf{b}_a = \begin{bmatrix} -0.16 \\ 0 \\ -0.04 \end{bmatrix} \text{m/s}^2
\qquad
\mathbf{b}_g = \begin{bmatrix} 0.14 \\ -0.07 \\ 0.05 \end{bmatrix} \text{rad/s}
```

### 2. Low-pass filter

Each axis goes through a first-order IIR filter:

```math
y_k = \alpha\,x_k + (1-\alpha)\,y_{k-1}, \qquad \alpha = 0.1116
```

The cutoff frequency depends on the loop rate $`f_s`$:

```math
f_c \approx \frac{\alpha}{2\pi(1-\alpha)}\,f_s \approx 0.02\,f_s
```

This gives 20 Hz at the 1 kHz target rate. In the steps below, $`\mathbf{a}`$ and $`\boldsymbol{\omega}`$ are the filtered signals.

### 3. Orientation from the gyroscope

The rotation during one time step has the angle and axis

```math
\theta = \lVert\boldsymbol{\omega}\rVert\,\Delta t
\qquad
\mathbf{u} = \frac{\boldsymbol{\omega}}{\lVert\boldsymbol{\omega}\rVert}
```

Rodrigues' formula turns these into a rotation matrix:

```math
\Delta R(\mathbf{u},\theta) = I + \sin\theta\,[\mathbf{u}]_\times + (1-\cos\theta)\,[\mathbf{u}]_\times^2
\qquad
[\mathbf{u}]_\times = \begin{bmatrix} 0 & -u_z & u_y \\ u_z & 0 & -u_x \\ -u_y & u_x & 0 \end{bmatrix}
```

The orientation is then updated with

```math
R \leftarrow R\,\Delta R(\mathbf{u},\theta)
```

Rounding errors slowly stop $`R`$ from being a true rotation matrix, so it is re-orthogonalized with an SVD:

```math
R = U\Sigma V^T \quad\Rightarrow\quad R \leftarrow U V^T
```

### 4. Drift correction from the accelerometer

Integrating the gyroscope also integrates its bias, so the orientation drifts. The accelerometer provides a gravity reference to correct it. First, gravity is predicted in the body frame:

```math
\mathbf{g}_B = R^T\,\mathbf{g}_W
```

The cross product with the normalized accelerometer reading gives the orientation error:

```math
\mathbf{e} = \mathbf{g}_B \times \frac{\mathbf{a}}{\lVert\mathbf{a}\rVert}
```

A small proportional correction is applied on every iteration:

```math
\boldsymbol{\delta} = K\,\mathbf{e}, \quad K = 0.02
\qquad
R \leftarrow R\,\Delta R\!\left(\frac{\boldsymbol{\delta}}{\lVert\boldsymbol{\delta}\rVert},\ \lVert\boldsymbol{\delta}\rVert\right)
```

An accelerometer at rest measures the upward reaction to gravity, not gravity itself. The correction therefore settles with $`\mathbf{g}_B`$ pointing opposite to $`\mathbf{a}`$, which makes the world Z axis point down.

For this reason $`R`$ starts out level with Z pointing down, which avoids a 180° flip at startup:

```math
R_0 = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}
```

### 5. Gravity removal

The linear acceleration in the world frame is

```math
\mathbf{a}_{lin} = R\,(\mathbf{a} - \mathbf{g}_B) + \begin{bmatrix} 0 \\ 0 \\ 19.55 \end{bmatrix}
```

The constant is needed because $`\mathbf{a}`$ and $`\mathbf{g}_B`$ point in opposite directions. At rest, $`R\,\mathbf{a} \approx -\mathbf{g}_W`$, so

```math
R\,(\mathbf{a} - \mathbf{g}_B) = R\,\mathbf{a} - \mathbf{g}_W \approx -2\,\mathbf{g}_W = \begin{bmatrix} 0 \\ 0 \\ -19.62 \end{bmatrix}
```

The offset cancels this $`2g`$ term. It was tuned to 19.55 instead of 19.62 to match my sensor. The result is equivalent to the usual form $`\mathbf{a}_{lin} = R\,\mathbf{a} + \mathbf{g}`$ with $`g = 9.74`$ m/s².

### 6. Roll and pitch

The third row of $`R`$ is the world Z axis seen from the body frame. World Z points down, so the up direction in the body frame is the negative of that row. In terms of roll and pitch it is

```math
-\begin{bmatrix} R_{31} \\ R_{32} \\ R_{33} \end{bmatrix} = \begin{bmatrix} -\sin(\text{pitch}) \\ \sin(\text{roll})\cos(\text{pitch}) \\ \cos(\text{roll})\cos(\text{pitch}) \end{bmatrix}
```

Solving for the two angles gives

```math
\text{roll} = \mathrm{atan2}(-R_{32},\ {-R_{33}})
\qquad
\text{pitch} = \arcsin(R_{31})
```

Both angles are zero when the sensor is level with its Z axis pointing up. They are printed in degrees on every iteration.

## Results

All results are for a stationary, tilted sensor, so the ideal output is zero on every axis. The figures were recorded with an earlier version of the code that started with $`R = I`$. The current starting orientation should make the peaks at the start of Figures 1 and 2 smaller.

The values below are approximate settled values read from the plots, in m/s².

| Axis | Raw accelerometer (Fig. 3) | Gravity removed, filtered (Fig. 1) | Gravity removed, unfiltered (Fig. 2) |
|:---:|:---:|:---:|:---:|
| X | 0.8 | 0.4 | 0.4 |
| Y | 4.7 | -0.2 | -0.3 |
| Z | 8.5 | 0.0 | 0.0 |
| **Magnitude** | **9.8** | **0.4** | **0.5** |

### Gravity removed, using the filtered accelerometer

![Figure 1](images/fig1_gravity_removed_filtered.png)

*Figure 1: Accelerometer with the gravity vector subtracted, using the IIR-filtered accelerometer.*

The peak at the start is the filter converging. In this recording the orientation started as the identity matrix, which does not match the real tilt. All three axes settle near zero after about 30 to 40 samples.

### Gravity removed, using the raw accelerometer

![Figure 2](images/fig2_gravity_removed_raw.png)

*Figure 2: Accelerometer with the gravity vector subtracted, using the raw accelerometer.*

This uses the same orientation estimate as Figure 1, but gravity is removed from the unfiltered reading. It settles to nearly the same values with slightly more noise.

### Raw accelerometer

![Figure 3](images/fig3_raw_accelerometer.png)

*Figure 3: Normally, gravity affects the accelerometer readings.*

The sensor is not moving, but gravity shows up on all three axes because of the tilt. The magnitude is about 9.8 m/s², as expected.

### Gyroscope

![Figure 4](images/fig4_gyroscope.png)

*Figure 4: Noisy gyroscope, in rad/s.*

The gyroscope should read zero at rest. After bias correction and filtering, about 0.005 rad/s remains on X and 0.0125 rad/s on Y. Integrating this alone would make the orientation drift, which is why the accelerometer correction is needed. It also explains the small X and Y offsets left in Figures 1 and 2, because a proportional correction cannot fully cancel a constant bias.

## Running it

### Wiring

| MPU6050 | Raspberry Pi |
|---|---|
| VCC | 3.3 V (pin 1) |
| GND | GND (pin 6) |
| SDA | GPIO 2 (pin 3) |
| SCL | GPIO 3 (pin 5) |

### Setup

Enable I2C in `sudo raspi-config` under Interface Options, then install the dependencies:

```bash
sudo apt install python3-smbus python3-numpy python3-matplotlib i2c-tools
```

Check that the sensor shows up at address `0x68`:

```bash
i2cdetect -y 1
```

Run the program from a desktop session, since it opens live plot windows:

```bash
python3 main.py
```

The bias values in `mpu6050.py` and the 19.55 offset in `main.py` are specific to my sensor. Recalibrate them for yours.

## Files

| File | Purpose |
|---|---|
| `main.py` | Sensor fusion loop, gravity removal, and roll and pitch angles |
| `mpu6050.py` | MPU6050 I2C driver, unit conversion and bias correction |
| `FIR.py` | IIR low-pass filter used by the driver, plus a 41-tap FIR filter that is not currently used |
| `plotter.py` | Real-time Matplotlib plots |
| `Results.docx` | Original result figures |

## Limitations

- **Static tests only.** The results show a stationary sensor. Performance during motion has not been measured.
- **Roll and pitch accuracy.** The angles have only been checked in simulation, not against a known angle on the real sensor. Roll also becomes unreliable as pitch approaches ±90°.
- **Loop rate.** Redrawing five live plots on every iteration keeps the loop well below the 1 kHz target. This also lowers the filter cutoff and gives the gyroscope bias more time to build up between corrections.
- **Yaw drift.** Gravity gives no information about rotation around the vertical axis, so yaw comes from the gyroscope alone and drifts over time.
- **Sustained acceleration.** The correction step assumes the accelerometer mostly measures gravity. Long accelerations will pull the orientation estimate away from the true tilt.
