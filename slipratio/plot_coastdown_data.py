#!/usr/bin/env python3
import matplotlib.pyplot as plt
import numpy as np

# Coastdown data points
speeds = [19.6438, 19.7188, 19.7937, 19.8125, 19.9062, 7.31875, 6.875, 7.25, 5.07188, 8.8875, 7.6875, 5.1875, 5.25, 5.775, 5.625, 5.525, 21.6594, 25.6313]

forces = [16.9694, 31.1106, 31.8177, 24.7471, 16.9694, 147.068, 435.549, 492.113, 461.003, 769.281, 534.537, 712.716, 687.262, 425.65, 405.145, 366.964, 174.644, 678.777]

# Road load coefficients
A = 603.934
B = -21.79
C = 0
num_points = 18
timestamp = '2026-02-11 14:09:28'

# Aerodynamic parameters
USE_KNOWN_DRAG = 0
AERO_CDA = 1.56
AIR_DENSITY = 1.225
KPH_TO_MPS = 0.277778

# Generate fitted curve
if speeds:
    v_min = min(min(speeds), 0)
    v_max = max(max(speeds), 120)
else:
    v_min, v_max = 0, 120

v_curve = np.linspace(v_min, v_max, 200)

if USE_KNOWN_DRAG:
    # Drag force calculation (consistent with comparison CSV)
    def calc_drag(v_kph):
        v_mps = v_kph * KPH_TO_MPS
        return 0.5 * AERO_CDA * AIR_DENSITY * v_mps * v_mps
    F_curve = A + B * v_curve + np.vectorize(calc_drag)(v_curve)
    curve_label = f'Fit: F = {A:.2f} + {B:.4f}*v + drag(v)'
else:
    F_curve = A + B * v_curve + C * v_curve**2
    curve_label = f'Fit: F = {A:.2f} + {B:.4f}*v + {C:.6f}*v2'

# Calculate residuals
if speeds and forces:
    residuals = []
    for i, v in enumerate(speeds):
        if USE_KNOWN_DRAG:
            F_fit = A + B * v + calc_drag(v)
        else:
            F_fit = A + B * v + C * v**2
        residuals.append(forces[i] - F_fit)
    rmse = np.sqrt(np.mean(np.array(residuals)**2))
    max_residual = max(abs(r) for r in residuals)
else:
    residuals = []
    rmse = 0
    max_residual = 0

# Create figure with two subplots
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))

# Main plot: Coastdown data and fitted curve
ax1.scatter(speeds, forces, c='blue', s=20, alpha=0.6, label=f'Data points ({len(speeds)})')
ax1.plot(v_curve, F_curve, 'r-', linewidth=2, label=curve_label)
ax1.grid(True, alpha=0.3)
ax1.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold')
ax1.set_ylabel('Road Load Force [N]', fontsize=12, fontweight='bold')
ax1.set_title(f'Coastdown Data - baseline', fontsize=14, fontweight='bold')
ax1.legend(fontsize=10)

info_text = f'Points: {num_points}\n'
info_text += f'RMSE: {rmse:.2f} N\n'
info_text += f'Max residual: {max_residual:.2f} N\n'
info_text += f'Updated: {timestamp}'
ax1.text(0.02, 0.98, info_text, transform=ax1.transAxes, fontsize=9,
         verticalalignment='top',
         bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))

# Secondary plot: Residuals
if residuals:
    ax2.scatter(speeds, residuals, c='green', s=20, alpha=0.6)
    ax2.axhline(y=0, color='r', linestyle='--', alpha=0.7)
    ax2.grid(True, alpha=0.3)
    ax2.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold')
    ax2.set_ylabel('Residual [N]', fontsize=12, fontweight='bold')
    ax2.set_title('Fit Residuals (Measured - Fitted)', fontsize=12, fontweight='bold')
else:
    ax2.text(0.5, 0.5, 'No residuals to display', ha='center', va='center',
             transform=ax2.transAxes, fontsize=12)

plt.tight_layout()
plt.savefig('plot_coastdown_data.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_coastdown_data.png')
plt.show()
