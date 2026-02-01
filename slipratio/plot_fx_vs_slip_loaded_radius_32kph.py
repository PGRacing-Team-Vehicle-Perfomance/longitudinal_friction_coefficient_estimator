#!/usr/bin/env python3
import matplotlib.pyplot as plt
import numpy as np

# Data (Loaded Radius Method)
slip_ratio = [0.025, 0.035, 0.045, 0.055, 0.065, 0.075, 0.245, 0.285, 0.295, 0.325, 0.355, 0.385, 0.585, 0.595, 0.645, 0.655, 0.695, 0.705, 0.715, 0.725, 0.735, 0.745, 0.755, 0.765, 0.775, 0.785, 0.805, 0.815, 0.825, 0.845, 0.855, 0.865, 0.875, 0.885, 0.895, 0.905, 0.915, 0.925, 0.935, 0.945, 0.955, 0.965, 0.975, 0.985, 0.995, 1.005, 1.015, 1.025, 1.035, 1.045, 1.055, 1.065, 1.075, 1.095, 1.105, 1.115, 1.125, 1.135, 1.155, 1.165, 1.175, 1.185, 1.205, 1.215, 1.255, 1.265, 1.345]

fx_N = [2847.94, 2902.19, 2751.07, 2684.08, 2699.87, 2759.04, 2355.94, 2431.56, 2889.44, 2997.16, 3124.89, 3220.26, 3223.92, 3187.04, 3219.36, 3204.12, 3167.05, 3257.63, 3253.47, 3227.36, 3188.97, 3096.72, 3165.93, 3247.39, 3065.4, 3149.85, 3111.62, 3216.56, 3048.3, 3089.12, 3104.16, 3133.3, 3026.67, 3165.49, 3036.23, 3002.89, 3002.66, 3095.41, 3073.72, 3049.83, 3226.68, 3099.71, 3064.02, 2937.7, 3003.58, 3074.6, 3069.81, 3015.22, 3020.04, 3025.46, 3040.24, 3210.22, 3061.51, 3028.53, 3022.54, 3069.39, 2840.75, 3020.95, 3213.79, 3069.66, 2971.72, 2975.24, 2820.46, 2912.68, 3085.22, 2900.86, 2822.25]

sample_count = [4, 7, 2, 6, 3, 2, 1, 1, 1, 1, 1, 1, 1, 1, 2, 1, 2, 2, 1, 1, 2, 2, 1, 3, 3, 1, 5, 2, 2, 3, 2, 3, 5, 7, 2, 2, 1, 5, 4, 7, 2, 4, 4, 1, 3, 1, 6, 2, 2, 4, 5, 1, 1, 4, 3, 1, 1, 2, 1, 1, 2, 2, 1, 1, 1, 2, 1]

# Create figure with two subplots
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))

# Main plot: Fx vs Slip Ratio (Loaded Radius)
ax1.plot(slip_ratio, fx_N, 'b-', linewidth=2, marker='o', markersize=6, label='Longitudinal Force')
ax1.axvline(x=0.705, color='r', linestyle='--', alpha=0.7, label='Peak Fx')
ax1.axhline(y=3257.63, color='r', linestyle='--', alpha=0.7)
ax1.grid(True, alpha=0.3)
ax1.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold')
ax1.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold')
ax1.set_title('Fx vs Slip Ratio (Loaded Radius) at 32.5 km/h - PGR09', fontsize=14, fontweight='bold')
ax1.legend(fontsize=10)
ax1.text(0.02, 0.98, f'Peak: {3257.6:.0f} N @ slip ratio {0.7:.3f}', transform=ax1.transAxes, fontsize=10, verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))

# Secondary plot: Sample count per bin
ax2.bar(slip_ratio, sample_count, width=0.0, color='steelblue', alpha=0.7, edgecolor='black')
ax2.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold')
ax2.set_ylabel('Sample Count', fontsize=12, fontweight='bold')
ax2.set_title('Data Point Distribution', fontsize=12, fontweight='bold')
ax2.grid(True, alpha=0.3, axis='y')

plt.tight_layout()
plt.savefig('plot_fx_vs_slip_loaded_radius_32kph.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_fx_vs_slip_loaded_radius_32kph.png')

# Display the plot
plt.show()
