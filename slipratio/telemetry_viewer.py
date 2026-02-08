#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# Load data
file1 = r'out_samples_with_fx_and_slip.csv'
df1 = pd.read_csv(file1)

# Extract time column and convert from milliseconds if needed
time_col1 = df1.columns[1]
time1 = df1[time_col1].values
# Convert from milliseconds to seconds if values are too large
if time1.max() > 10000:  # Likely in milliseconds
    time1 = time1 / 1000.0
    print(f'Converted time from ms to seconds (range: {time1.min():.1f} - {time1.max():.1f} s)')

# Create figure with 6 subplots
fig, axes = plt.subplots(6, 1, figsize=(20, 24), sharex=True)

# Plot: Acceleration
ax = axes[0]
try:
    col1 = df1.columns[3]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='ax_g', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for ax_g from file 1')
except Exception as e:
    print('Warning: Could not plot ax_g from file 1:', str(e))
ax.set_ylabel('Acceleration', fontweight='bold')
ax.set_title('Acceleration', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Throttle Position
ax = axes[1]
try:
    col1 = df1.columns[2]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='tps', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for tps from file 1')
except Exception as e:
    print('Warning: Could not plot tps from file 1:', str(e))
ax.set_ylabel('TPS [%]', fontweight='bold')
ax.set_title('Throttle Position', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Slip Ratio
ax = axes[2]
try:
    col1 = df1.columns[6]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='slip_relative', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for slip_relative from file 1')
except Exception as e:
    print('Warning: Could not plot slip_relative from file 1:', str(e))
try:
    col1 = df1.columns[7]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='slip_loaded_radius', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for slip_loaded_radius from file 1')
except Exception as e:
    print('Warning: Could not plot slip_loaded_radius from file 1:', str(e))
ax.set_ylabel('Slip Ratio [-]', fontweight='bold')
ax.set_title('Slip Ratio', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Vertical Load
ax = axes[3]
try:
    col1 = df1.columns[8]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='Fz_front_N', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for Fz_front_N from file 1')
except Exception as e:
    print('Warning: Could not plot Fz_front_N from file 1:', str(e))
try:
    col1 = df1.columns[9]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='Fz_rear_N', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for Fz_rear_N from file 1')
except Exception as e:
    print('Warning: Could not plot Fz_rear_N from file 1:', str(e))
ax.set_ylabel('Fz [N]', fontweight='bold')
ax.set_title('Vertical Load', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Longitudinal Force
ax = axes[4]
try:
    col1 = df1.columns[12]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='F_road_N', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for F_road_N from file 1')
except Exception as e:
    print('Warning: Could not plot F_road_N from file 1:', str(e))
try:
    col1 = df1.columns[13]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='Fx_est_N', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for Fx_est_N from file 1')
except Exception as e:
    print('Warning: Could not plot Fx_est_N from file 1:', str(e))
ax.set_ylabel('Fx [N]', fontweight='bold')
ax.set_title('Longitudinal Force', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Tire Effective Radius
ax = axes[5]
try:
    col1 = df1.columns[10]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='R_eff_front_m', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for R_eff_front_m from file 1')
except Exception as e:
    print('Warning: Could not plot R_eff_front_m from file 1:', str(e))
try:
    col1 = df1.columns[11]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='R_eff_rear_m', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for R_eff_rear_m from file 1')
except Exception as e:
    print('Warning: Could not plot R_eff_rear_m from file 1:', str(e))
ax.set_ylabel('R_eff [m]', fontweight='bold')
ax.set_title('Tire Effective Radius', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Set common X-axis label
axes[-1].set_xlabel('Time [s]', fontweight='bold')

# Main title
fig.suptitle('Telemetry Viewer - out_samples_with_fx_and_slip.csv', fontsize=14, fontweight='bold', y=0.995)

plt.tight_layout(rect=[0, 0, 1, 0.99])
plt.savefig('telemetry_plot.png', dpi=150, bbox_inches='tight')
print('Plot saved as: telemetry_plot.png')
plt.show()
