#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# Load unified data
df = pd.read_csv('unified_plot_data.csv')
print(f'Loaded {len(df)} data points')

# Extract channels
x = df['speed_kph'].values
y = df['slip_angle_deg'].values
c = df['ax_mps2'].values
mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(c)
x, y = x[mask], y[mask]
c = c[mask]
print(f'{mask.sum()} valid points')

# Create plot
fig, ax = plt.subplots(figsize=(12, 8))
scatter = ax.scatter(x, y, c=c, cmap='viridis', s=3, alpha=0.6, edgecolors='none')
fig.colorbar(scatter, ax=ax, label='ax_mps2')
ax.set_xlabel('speed_kph', fontsize=12, fontweight='bold')
ax.set_ylabel('slip_angle_deg', fontsize=12, fontweight='bold')
ax.set_title('Custom 2D Plot: slip_angle_deg vs speed_kph - baseline', fontsize=14, fontweight='bold')
ax.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig('plot_custom_2d.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_custom_2d.png')
plt.show()
