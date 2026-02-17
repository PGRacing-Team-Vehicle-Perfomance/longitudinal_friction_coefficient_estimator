#!/usr/bin/env python3
import matplotlib.pyplot as plt
import numpy as np

# Wheel data
wheel_names = ['FL', 'FR', 'RL', 'RR']
wheel_colors = ['blue', 'green', 'red', 'orange']

# FL wheel
slip_FL = [0.340909, 0.409091, -3.23333, -9.3, 0.345455, 0.0348877, 0.0342828, 0.0262074, 0.0213342]
mu_FL = [0.571646, 0.539531, 0.527586, 0.53552, 0.538474, 0.29907, 0.342017, 0.328836, 0.284648]

# FR wheel
slip_FR = [0.340909, 0.45, -2.33333, -9, 0.345455, 0.030691, 0.0311896, 0.0262074, 0.0213342]
mu_FR = [0.571646, 0.527842, 0.519358, 0.552097, 0.538474, 0.296108, 0.331913, 0.311547, 0.284648]

# RL wheel
slip_RL = [0.181818, 0.313636, -3.23333, -9.3, 0.345455, 0.0374311, 0.0430468, 0.0422704, 0.040298, 0.039414, 0.049596, 0.0504891, 0.0495673, 0.0507793, 0.0498712, 0.0463272, 0.0400952, 0.0399595, 0.0538093, 0.0782946, 0.0908348, 0.0972873, 0.0311858, 0.0235858, 0.0036, 0.0204082, 0.0118153, 0.0122358, 0.0183486, 0.0302021, 0.0144312, 0.0127544]
mu_RL = [0.719482, 0.610502, 0.533089, 0.541111, 0.552291, 0.52167, 0.603131, 0.611167, 0.606193, 0.608632, 0.520306, 0.524928, 0.569337, 0.599384, 0.754033, 0.772095, 0.571375, 0.367331, 0.48175, 0.402643, 0.357183, 0.457049, 0.108329, 0.156414, 0.18054, 0.154606, 0.270934, 0.248325, 0.25863, 0.250246, 0.246807, 0.247389]

# RR wheel
slip_RR = [0.181818, 0.313636, -3.23333, -9.3, 0.345455, 0.0379398, 0.0447652, 0.0467057, 0.0470708, 0.04639, 0.0567955, 0.0548533, 0.052321, 0.0525021, 0.0498712, 0.0463272, 0.0400952, 0.0399595, 0.0538093, 0.0787375, 0.0950379, 0.119482, 0.0300654, 0.0132311, 1.88738e-15, 0.0122449, -0.00537057, -0.00556174, -1.11022e-15, 0.0244946, 0.0144312, 0.0127544]
mu_RR = [0.719482, 0.610502, 0.533089, 0.541111, 0.552291, 0.538903, 0.582643, 0.585199, 0.592625, 0.608632, 0.520306, 0.559159, 0.575167, 0.614303, 0.767987, 0.772095, 0.571375, 0.367331, 0.48175, 0.396065, 0.329678, 0.314051, 0.100218, 0.17285, 0.16395, 0.176632, 0.276415, 0.248325, 0.25863, 0.227503, 0.246807, 0.247389]

fig, ax = plt.subplots(figsize=(12, 8))

if len(slip_FL) > 0:
    ax.scatter(slip_FL, mu_FL, c=wheel_colors[0], s=3, alpha=0.6, label=wheel_names[0] + ' (' + str(len(slip_FL)) + ' pts)', edgecolors='none')
if len(slip_FR) > 0:
    ax.scatter(slip_FR, mu_FR, c=wheel_colors[1], s=3, alpha=0.6, label=wheel_names[1] + ' (' + str(len(slip_FR)) + ' pts)', edgecolors='none')
if len(slip_RL) > 0:
    ax.scatter(slip_RL, mu_RL, c=wheel_colors[2], s=3, alpha=0.6, label=wheel_names[2] + ' (' + str(len(slip_RL)) + ' pts)', edgecolors='none')
if len(slip_RR) > 0:
    ax.scatter(slip_RR, mu_RR, c=wheel_colors[3], s=3, alpha=0.6, label=wheel_names[3] + ' (' + str(len(slip_RR)) + ' pts)', edgecolors='none')

ax.set_xlabel('Brake Slip Ratio', fontsize=12, fontweight='bold')
ax.set_ylabel('Friction Coefficient mu', fontsize=12, fontweight='bold')
ax.set_title('Brake Slip Analysis: mu vs Slip Ratio - test1549', fontsize=14, fontweight='bold')
ax.grid(True, alpha=0.3)
ax.legend(fontsize=10)
plt.tight_layout()
plt.savefig('plot_brake_mu_vs_slip.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_brake_mu_vs_slip.png')
plt.show()
