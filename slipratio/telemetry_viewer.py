#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# Load data
file1 = r'input_files/ar-bl-19-1721_corrected.csv'
df1 = pd.read_csv(file1)

# Extract time column and convert from milliseconds if needed
time_col1 = df1.columns[0]
time1 = df1[time_col1].values
# Convert from milliseconds to seconds if values are too large
if time1.max() > 10000:  # Likely in milliseconds
    time1 = time1 / 1000.0
    print(f'Converted time from ms to seconds (range: {time1.min():.1f} - {time1.max():.1f} s)')

# Create figure with 5 subplots
fig, axes = plt.subplots(5, 1, figsize=(20, 20), sharex=True)

# Plot: Wheel Speeds
ax = axes[0]
try:
    col1 = df1.columns[3]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="front_left_speed", name="front_left_speed"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="front_left_speed", name="front_left_speed"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="front_left_speed", name="front_left_speed"} from file 1:', str(e))
try:
    col1 = df1.columns[4]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="front_right_speed", name="front_right_speed"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="front_right_speed", name="front_right_speed"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="front_right_speed", name="front_right_speed"} from file 1:', str(e))
try:
    col1 = df1.columns[9]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="rear_left_speed", name="rear_left_speed"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="rear_left_speed", name="rear_left_speed"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="rear_left_speed", name="rear_left_speed"} from file 1:', str(e))
try:
    col1 = df1.columns[10]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="rear_right_speed", name="rear_right_speed"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="rear_right_speed", name="rear_right_speed"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="rear_right_speed", name="rear_right_speed"} from file 1:', str(e))
try:
    col1 = df1.columns[12]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="speed_gps", name="speed_gps"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="speed_gps", name="speed_gps"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="speed_gps", name="speed_gps"} from file 1:', str(e))
try:
    col1 = df1.columns[13]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="speed_racebox", name="speed_racebox"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="speed_racebox", name="speed_racebox"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="speed_racebox", name="speed_racebox"} from file 1:', str(e))
ax.set_ylabel('Speed [km/h]', fontweight='bold')
ax.set_title('Wheel Speeds', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Acceleration
ax = axes[1]
try:
    col1 = df1.columns[1]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="accelerometer_racebox_x", name="accelerometer_racebox_x"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="accelerometer_racebox_x", name="accelerometer_racebox_x"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="accelerometer_racebox_x", name="accelerometer_racebox_x"} from file 1:', str(e))
ax.set_ylabel('Acceleration', fontweight='bold')
ax.set_title('Acceleration', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Brake Pressure
ax = axes[2]
try:
    col1 = df1.columns[2]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="front_brake_pressure", name="front_brake_pressure"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="front_brake_pressure", name="front_brake_pressure"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="front_brake_pressure", name="front_brake_pressure"} from file 1:', str(e))
try:
    col1 = df1.columns[8]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="rear_brake_pressure", name="rear_brake_pressure"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="rear_brake_pressure", name="rear_brake_pressure"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="rear_brake_pressure", name="rear_brake_pressure"} from file 1:', str(e))
ax.set_ylabel('Pressure [bar]', fontweight='bold')
ax.set_title('Brake Pressure', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Yaw Rate / Gyroscope
ax = axes[3]
try:
    col1 = df1.columns[7]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="gyroscope_racebox_z", name="gyroscope_racebox_z"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="gyroscope_racebox_z", name="gyroscope_racebox_z"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="gyroscope_racebox_z", name="gyroscope_racebox_z"} from file 1:', str(e))
try:
    col1 = df1.columns[15]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="yaw_rate_front", name="yaw_rate_front"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="yaw_rate_front", name="yaw_rate_front"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="yaw_rate_front", name="yaw_rate_front"} from file 1:', str(e))
try:
    col1 = df1.columns[16]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="yaw_rate_rear", name="yaw_rate_rear"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="yaw_rate_rear", name="yaw_rate_rear"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="yaw_rate_rear", name="yaw_rate_rear"} from file 1:', str(e))
ax.set_ylabel('Angular Velocity', fontweight='bold')
ax.set_title('Yaw Rate / Gyroscope', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Plot: Gear
ax = axes[4]
try:
    col1 = df1.columns[5]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="gear", name="gear"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="gear", name="gear"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="gear", name="gear"} from file 1:', str(e))
try:
    col1 = df1.columns[6]
    data1 = df1[col1].values
    # Filter out NaN and infinite values
    mask1 = np.isfinite(data1)
    if mask1.sum() > 0:  # Only plot if we have valid data
        ax.plot(time1[mask1], data1[mask1], label='value {key="gear_change_time", name="gear_change_time"}', alpha=0.8, linewidth=1.5)
    else:
        print('Warning: No valid data for value {key="gear_change_time", name="gear_change_time"} from file 1')
except Exception as e:
    print('Warning: Could not plot value {key="gear_change_time", name="gear_change_time"} from file 1:', str(e))
ax.set_ylabel('Gear', fontweight='bold')
ax.set_title('Gear', fontsize=10)
ax.grid(True, alpha=0.3)
ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
# Auto-scale y-axis based on actual data
ax.relim()
ax.autoscale_view()

# Set common X-axis label
axes[-1].set_xlabel('Time [s]', fontweight='bold')

# Main title
fig.suptitle('Telemetry Viewer - ar-bl-19-1721_corrected.csv', fontsize=14, fontweight='bold', y=0.995)

plt.tight_layout(rect=[0, 0, 1, 0.99])
plt.savefig('telemetry_plot.png', dpi=150, bbox_inches='tight')
print('Plot saved as: telemetry_plot.png')
plt.show()
