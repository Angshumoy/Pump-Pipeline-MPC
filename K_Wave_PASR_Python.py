import numpy as np
import matplotlib
matplotlib.use("TkAgg")

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from kwave.kgrid import kWaveGrid
from kwave.kmedium import kWaveMedium
from kwave.ksource import kSource
from kwave.ksensor import kSensor
from kwave.kspaceFirstOrder import kspaceFirstOrder

# ==========================================
# 1. SIMULATION GRID
# ==========================================
Nx = Ny = 128
dx = dy = 0.1e-3

kgrid = kWaveGrid([Nx, Ny], [dx, dy])

# ==========================================
# 2. MEDIUM: WATER
# ==========================================
medium = kWaveMedium(
    sound_speed=1500,
    density=1000
)

# ==========================================
# 3. INITIAL PRESSURE SOURCE
# ==========================================
source = kSource()

p0 = np.zeros((Nx, Ny))
p0[Nx // 2, Ny // 2] = 1.0

source.p0 = p0

# ==========================================
# 4. SENSOR: ENTIRE GRID
# ==========================================
sensor = kSensor(
    mask=np.ones((Nx, Ny), dtype=bool)
)

sensor.record = ["p"]

# ==========================================
# 5. TIME ARRAY
# ==========================================
kgrid.makeTime(1500, 0.2, 10e-6)

# ==========================================
# 6. RUN SIMULATION
# ==========================================
print("Running acoustic simulation...")

data = kspaceFirstOrder(
    kgrid,
    medium,
    source,
    sensor,
    backend="cpp",
    device="cpu"
)

print("Simulation completed!")

# ==========================================
# 7. EXTRACT PRESSURE FIELD
# ==========================================
pressure = data["p"]

# Shape: (Nx, Ny, time_steps)
frames = pressure.T.reshape(Nx, Ny, -1)

# Select frames for animation
step = max(1, frames.shape[2] // 100)
frames = frames[:, :, ::step]

# ==========================================
# 8. PRESSURE VS TIME
# ==========================================
# Select a point near the source
sensor_x = Nx // 2 + 20
sensor_y = Ny // 2

# Extract its pressure signal
pressure_signal = pressure[
    sensor_x * Ny + sensor_y, :
]

time = np.asarray(kgrid.t_array) * 1e6  # microseconds

# ==========================================
# 9. FFT ANALYSIS
# ==========================================
dt = float(kgrid.dt)

fft_values = np.fft.rfft(pressure_signal)
frequencies = np.fft.rfftfreq(
    len(pressure_signal),
    d=dt
)

amplitude = np.abs(fft_values)

# Convert frequency to MHz
frequencies_mhz = frequencies / 1e6

# ==========================================
# 10. CREATE FIGURE
# ==========================================
fig = plt.figure(figsize=(15, 9))

# Acoustic propagation
ax1 = fig.add_subplot(2, 2, 1)

vmax = np.max(np.abs(frames))

im = ax1.imshow(
    frames[:, :, 0],
    cmap="RdBu_r",
    origin="lower",
    extent=[0, Ny * dy * 1e3, 0, Nx * dx * 1e3],
    vmin=-vmax,
    vmax=vmax,
    animated=True
)

ax1.set_title("2D Acoustic Wave Propagation")
ax1.set_xlabel("x (mm)")
ax1.set_ylabel("y (mm)")

fig.colorbar(im, ax=ax1, label="Pressure (Pa)")

# Pressure vs time
ax2 = fig.add_subplot(2, 2, 2)

ax2.plot(time, pressure_signal)
ax2.set_title("Pressure vs Time")
ax2.set_xlabel("Time (µs)")
ax2.set_ylabel("Pressure (Pa)")
ax2.grid(True)

# FFT spectrum
ax3 = fig.add_subplot(2, 2, 3)

ax3.plot(frequencies_mhz, amplitude)
ax3.set_title("Frequency Spectrum (FFT)")
ax3.set_xlabel("Frequency (MHz)")
ax3.set_ylabel("Amplitude")
ax3.grid(True)

plt.tight_layout()

# ==========================================
# 11. ANIMATE ACOUSTIC PROPAGATION
# ==========================================
def update(i):
    im.set_array(frames[:, :, i])
    ax1.set_title(
        f"2D Acoustic Propagation | Frame {i+1}/{len(frames)}"
    )
    return [im]

ani = FuncAnimation(
    fig,
    update,
    frames=len(frames),
    interval=50,
    blit=False
)

plt.show()