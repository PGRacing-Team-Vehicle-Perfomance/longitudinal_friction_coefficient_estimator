#!/usr/bin/env python3
import matplotlib.pyplot as plt
import numpy as np

# Data
slip_ratio = [-0.005, 0.005, 0.015, 0.025, 0.045]

fx_N = [1673.85, 1664.42, 1602.2, 1588.84, 1667.25]

sample_count = [2, 1, 1, 3, 3]

# Create figure with two subplots
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))

# Main plot: Fx vs Slip Ratio
ax1.plot(slip_ratio, fx_N, 'b-', linewidth=2, marker='o', markersize=6, label='Longitudinal Force')
ax1.axvline(x=-0.005, color='r', linestyle='--', alpha=0.7, label='Peak Fx')
ax1.axhline(y=1673.85, color='r', linestyle='--', alpha=0.7)
ax1.grid(True, alpha=0.3)
ax1.set_xlabel('Slip Ratio', fontsize=12, fontweight='bold')
ax1.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')
ax1.set_title('Fx vs Slip Ratio at 56.2 km/h - 08', fontsize=14, fontweight='bold')
ax1.legend(fontsize=10)
ax1.text(0.02, 0.98, f'Peak: {1673.8:.0f} N @ slip ratio {-0.0:.3f}', transform=ax1.transAxes, fontsize=10, verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))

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
