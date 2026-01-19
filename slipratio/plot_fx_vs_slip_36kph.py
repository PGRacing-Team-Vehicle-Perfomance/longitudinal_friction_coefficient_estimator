#!/usr/bin/env python3
import matplotlib.pyplot as plt
import numpy as np

# Data
slip_ratio = [0.005, 0.015, 0.285, 0.435, 0.495, 0.525, 0.545, 0.555, 0.595, 0.605, 0.665]

fx_N = [3225.39, 3253.42, 3179.48, 3456.24, 3358.28, 3520.34, 3504.06, 3573.43, 3529.92, 3493.71, 3460.26]

sample_count = [1, 1, 1, 1, 1, 1, 2, 1, 1, 1, 1]

# Create figure with two subplots
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))

# Main plot: Fx vs Slip Ratio
ax1.plot(slip_ratio, fx_N, 'b-', linewidth=2, marker='o', markersize=6, label='Longitudinal Force')
ax1.axvline(x=0.555, color='r', linestyle='--', alpha=0.7, label='Peak Fx')
ax1.axhline(y=3573.43, color='r', linestyle='--', alpha=0.7)
ax1.grid(True, alpha=0.3)
ax1.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')
ax1.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')
ax1.set_title('Fx vs Slip Ratio at 36.2 km/h - 8g', fontsize=14, fontweight='bold')
ax1.legend(fontsize=10)
ax1.text(0.02, 0.98, f'Peak: {3573.4:.0f} N @ slip ratio {0.6:.3f}', transform=ax1.transAxes, fontsize=10, verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))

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
