#!/usr/bin/env python3
import matplotlib.pyplot as plt
import numpy as np

# Data
slip_ratio = [0.015, 0.025, 0.035, 0.045, 0.205, 0.235, 0.295, 0.325, 0.375, 0.695, 0.725, 0.745, 0.755, 0.785, 0.795, 0.805, 0.825, 0.835, 0.865, 0.895, 0.905, 0.925, 0.935, 0.995, 1.015, 1.085]

fx_N = [1511.69, 2289.93, 2360.64, 22.6259, 1852.5, 1858.15, -1377.35, -2715.11, -42.4236, 2704.74, 2791, 2705.21, 2692.48, 2777.33, 2658.31, 2687.45, 914.935, 2610.46, 2665.61, 2579.35, 2541.17, 1682.8, 2634.03, -434.135, 2589.25, 55.1506]

sample_count = [3, 1, 3, 2, 1, 1, 1, 1, 1, 2, 3, 1, 1, 1, 1, 3, 1, 3, 2, 1, 1, 3, 1, 2, 1, 1]

# Create figure with two subplots
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))

# Main plot: Fx vs Slip Ratio
ax1.plot(slip_ratio, fx_N, 'b-', linewidth=2, marker='o', markersize=6, label='Longitudinal Force')
ax1.axvline(x=0.725, color='r', linestyle='--', alpha=0.7, label='Peak Fx')
ax1.axhline(y=2791, color='r', linestyle='--', alpha=0.7)
ax1.grid(True, alpha=0.3)
ax1.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')
ax1.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')
ax1.set_title('Fx vs Slip Ratio at 31.2 km/h - 08', fontsize=14, fontweight='bold')
ax1.legend(fontsize=10)
ax1.text(0.02, 0.98, f'Peak: {2791.0:.0f} N @ slip ratio {0.7:.3f}', transform=ax1.transAxes, fontsize=10, verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))

# Secondary plot: Sample count per bin
ax2.bar(slip_ratio, sample_count, width=0.0, color='steelblue', alpha=0.7, edgecolor='black')
ax2.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')
ax2.set_ylabel('Sample Count', fontsize=12, fontweight='bold')
ax2.set_title('Data Point Distribution', fontsize=12, fontweight='bold')
ax2.grid(True, alpha=0.3, axis='y')

plt.tight_layout()
plt.savefig('plot_3d_surface_fx_speed_slip.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_3d_surface_fx_speed_slip.png')

# Display the plot
plt.show()
