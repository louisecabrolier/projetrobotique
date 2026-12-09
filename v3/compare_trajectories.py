from pathlib import Path
import numpy as np
from scipy.interpolate import interp1d
import matplotlib.pyplot as plt

BASE_DIR = Path(__file__).resolve().parent

# Lecture de dynamic_test.txt (consigne)
ref_data = []
with open(BASE_DIR / "gei845_ws" / "dynamic_test.txt") as f:
    lines = f.readlines()
    sizet = int(lines[0].strip().split()[0])
    dt = float(lines[1].strip().split()[0])
    for line in lines[2:]:
        parts = [float(x) for x in line.strip().split()]
        if len(parts) >= 13:
            ref_data.append(parts)

ref_data = np.array(ref_data)
t_ref = ref_data[:, 0]
q_ref = ref_data[:, 1:13]

# Lecture de robot_state.txt (mesure)
meas_data = []
with open(BASE_DIR / "gei845_ws" / "robot_state.txt") as f:
    for line in f:
        parts = [float(x) for x in line.strip().split()]
        if len(parts) >= 13:
            meas_data.append(parts)

meas_data = np.array(meas_data)
t_meas = meas_data[:, 0] - meas_data[0, 0]
q_meas = meas_data[:, 1:13]

# Alignement temporel automatique (compense la rampe initiale de 5 s + délai de lancement)
f_ref = interp1d(t_ref, q_ref, axis=0)
best_lag, best_rmse = 0.0, float("inf")
for lag in np.linspace(0.0, max(0.0, t_meas[-1] - t_ref[-1]), 401):
    t_shifted = t_meas - lag
    mask = (t_shifted >= t_ref[0]) & (t_shifted <= t_ref[-1])
    if np.sum(mask) < 50:
        continue
    err = q_meas[mask] - f_ref(t_shifted[mask])
    rmse = float(np.sqrt(np.mean(err**2)))
    if rmse < best_rmse:
        best_rmse, best_lag = rmse, float(lag)

t_aligned = t_meas - best_lag
mask = (t_aligned >= t_ref[0]) & (t_aligned <= t_ref[-1])
err_aligned = q_meas[mask] - f_ref(t_aligned[mask])

joint_names = [
    'j_pelvis_r', 'j_thigh1_r', 'j_thigh2_r', 'j_tibia_r', 'j_ankle1_r', 'j_ankle2_r',
    'j_pelvis_l', 'j_thigh1_l', 'j_thigh2_l', 'j_tibia_l', 'j_ankle1_l', 'j_ankle2_l'
]

fig, axes = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
axes = axes.flatten()

for j in range(12):
    rmse_j = float(np.sqrt(np.mean(err_aligned[:, j]**2)))
    axes[j].plot(t_ref, q_ref[:, j], color='#1A365D', label='Consigne (dynamic_test.txt)', linewidth=1.6)
    axes[j].plot(t_aligned[mask], q_meas[mask, j], '--', color='#C53030', label='Mesure (/joint_states)', linewidth=1.3, alpha=0.9)
    axes[j].set_title(f"{joint_names[j]}  (RMSE = {rmse_j:.4f} rad)", fontsize=10, fontweight='bold')
    axes[j].grid(True, linestyle=':', alpha=0.6)
    if j >= 9:
        axes[j].set_xlabel("Temps aligné (s)")
    if j % 3 == 0:
        axes[j].set_ylabel("Angle (rad)")
    if j == 0:
        axes[j].legend(loc='upper right', fontsize=8)

fig.suptitle(
    f"Comparaison Consignes vs Mesures Gazebo (Alignement Δt₀ = {best_lag:.2f} s · RMSE global = {best_rmse:.4f} rad)",
    fontsize=13, fontweight='bold'
)
plt.tight_layout()
plt.savefig(BASE_DIR / "comparaison_consigne_mesure.png", dpi=200)
print(f"Graphique généré (lag={best_lag:.2f} s, RMSE global={best_rmse:.4f} rad) : 'comparaison_consigne_mesure.png'.")
