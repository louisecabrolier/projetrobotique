import numpy as np
from scipy.interpolate import interp1d
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BASE_V3 = "/home/varennes/Bureau/robotdarwin/robotdarwin3"
OUT_DIR = "/home/varennes/Bureau/robotdarwin/robot darwin 4/figures_rapport1"

def parse_real_robot_file(path):
    times, qs = [], []
    with open(path) as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) < 13:
                continue
            t_str = parts[0]
            if "." in t_str:
                sec_s, nsec_s = t_str.split(".")
                t_val = int(sec_s) + int(nsec_s) * 1e-9
            else:
                t_val = float(t_str)
            times.append(t_val)
            qs.append([float(x) for x in parts[1:13]])
    times = np.array(times)
    return times - times[0], np.array(qs)

# 1. Consigne v3
ref_rows = []
with open(f"{BASE_V3}/robotdarwin/dynamic_test.txt") as f:
    lines = f.readlines()
    for l in lines[2:]:
        p = [float(x) for x in l.split()]
        if len(p) >= 13:
            ref_rows.append(p)
ref = np.array(ref_rows)
t_cmd, q_cmd = ref[:, 0], ref[:, 1:13]

# 2. Simulation Gazebo v3
sim = np.array([[float(x) for x in l.split()] for l in open(f"{BASE_V3}/robotdarwin/robot_state.txt") if len(l.split()) >= 13])
t_sim, q_sim = sim[:, 0] - sim[0, 0], sim[:, 1:13]

# 3. Robot réel v3
t_real, q_real = parse_real_robot_file(f"{BASE_V3}/robot_state 5.txt")

f_cmd = interp1d(t_cmd, q_cmd, axis=0)

# Alignement Gazebo
best_lag_sim, best_rmse_sim = 0.0, 1e9
for lag in np.linspace(0.0, max(0.0, t_sim[-1] - t_cmd[-1]), 401):
    ts = t_sim - lag
    m = (ts >= t_cmd[0]) & (ts <= t_cmd[-1])
    if np.sum(m) < 50: continue
    rmse = float(np.sqrt(np.mean((q_sim[m] - f_cmd(ts[m]))**2)))
    if rmse < best_rmse_sim:
        best_rmse_sim, best_lag_sim = rmse, float(lag)

# Alignement Réel (avec dilatation temporelle alpha = dt_eff / dt_cmd)
best_rmse_real, best_lag_real, best_alpha = 1e9, 0.0, 1.0
for alpha in np.linspace(0.98, 1.20, 111):
    for lag in np.linspace(16.2, 17.6, 141):
        tr = (t_real - lag) / alpha
        m = (tr >= t_cmd[0]) & (tr <= t_cmd[-1])
        if np.sum(m) < 25: continue
        rmse = float(np.sqrt(np.mean((q_real[m] - f_cmd(tr[m]))**2)))
        if rmse < best_rmse_real:
            best_rmse_real, best_lag_real, best_alpha = rmse, float(lag), float(alpha)

ts_al = t_sim - best_lag_sim
m_sim = (ts_al >= t_cmd[0]) & (ts_al <= t_cmd[-1])
err_sim = q_sim[m_sim] - f_cmd(ts_al[m_sim])

tr_al = (t_real - best_lag_real) / best_alpha
m_real = (tr_al >= t_cmd[0]) & (tr_al <= t_cmd[-1])
err_real = q_real[m_real] - f_cmd(tr_al[m_real])

joint_names = [
    'j_pelvis_r', 'j_thigh1_r', 'j_thigh2_r', 'j_tibia_r', 'j_ankle1_r', 'j_ankle2_r',
    'j_pelvis_l', 'j_thigh1_l', 'j_thigh2_l', 'j_tibia_l', 'j_ankle1_l', 'j_ankle2_l'
]

print(f"Gazebo : lag={best_lag_sim:.2f}s, RMSE={best_rmse_sim:.4f} rad ({np.degrees(best_rmse_sim):.2f} deg)")
print(f"Réel   : lag={best_lag_real:.2f}s, alpha={best_alpha:.4f} (f_eff={100.0/best_alpha:.1f} Hz), RMSE={best_rmse_real:.4f} rad ({np.degrees(best_rmse_real):.2f} deg)")

for j, name in enumerate(joint_names):
    rs = np.sqrt(np.mean(err_sim[:, j]**2))
    rr = np.sqrt(np.mean(err_real[:, j]**2))
    mr = np.max(np.abs(err_real[:, j]))
    print(f"  {name:12s} | Sim RMSE={rs:.4f} | Real RMSE={rr:.4f} | Real MaxErr={mr:.4f} rad ({np.degrees(mr):.2f} deg)")

m_static = t_real > 26.0
err_static = np.mean(q_real[m_static], axis=0) - q_cmd[-1]

# Figure 1 : 3-way comparison (12 joints)
fig, axes = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
axes = axes.flatten()
for j in range(12):
    rr = float(np.sqrt(np.mean(err_real[:, j]**2)))
    rs = float(np.sqrt(np.mean(err_sim[:, j]**2)))
    axes[j].plot(t_cmd, q_cmd[:, j], color='#1A365D', linewidth=1.8, label='Consigne (dynamic_test.txt)')
    axes[j].plot(ts_al[m_sim], q_sim[m_sim, j], '--', color='#2B6CB0', linewidth=1.2, alpha=0.85, label='Simulation Gazebo')
    axes[j].plot(tr_al[m_real], q_real[m_real, j], 'o-', color='#C53030', markersize=3.2, linewidth=1.25, label='Darwin-OP Réel (aligné α=1.095)')
    axes[j].set_title(f"{joint_names[j]}  (Sim={rs:.3f} | Réel={rr:.3f} rad)", fontsize=9.5, fontweight='bold')
    axes[j].grid(True, linestyle=':', alpha=0.6)
    if j >= 9: axes[j].set_xlabel("Temps normalisé (s)")
    if j % 3 == 0: axes[j].set_ylabel("Angle (rad)")
    if j == 0: axes[j].legend(loc='upper right', fontsize=7.2)

fig.suptitle(
    f"Comparaison Consigne vs Gazebo vs Darwin-OP Réel (v3)\nRMSE Sim = {best_rmse_sim:.4f} rad ({np.degrees(best_rmse_sim):.2f}°) · RMSE Réel = {best_rmse_real:.4f} rad ({np.degrees(best_rmse_real):.2f}°, dilatation temps α = {best_alpha:.3f})",
    fontsize=12.5, fontweight='bold'
)
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/comparaison_3way_v3.png", dpi=200)
plt.close()

# Figure 2 : Diagnostics détaillés sur le robot réel
fig, axes = plt.subplots(2, 2, figsize=(13, 8))

axes[0, 0].plot(tr_al[m_real], np.degrees(err_real[:, 1]), 'o-', color='#C53030', markersize=3.5, label='j_thigh1_r (hanche D roulis)')
axes[0, 0].plot(tr_al[m_real], np.degrees(err_real[:, 5]), 's-', color='#DD6B20', markersize=3.5, label='j_ankle2_r (cheville D roulis)')
axes[0, 0].plot(tr_al[m_real], np.degrees(err_real[:, 7]), '^--', color='#2B6CB0', markersize=3.5, label='j_thigh1_l (hanche G roulis)')
axes[0, 0].plot(tr_al[m_real], np.degrees(err_real[:, 11]), 'd--', color='#2F855A', markersize=3.5, label='j_ankle2_l (cheville G roulis)')
axes[0, 0].axhline(0, color='black', linewidth=0.8)
axes[0, 0].set_title("Erreur pure de suivi PD en roulis (après recalage α=1.095)", fontweight='bold')
axes[0, 0].set_ylabel("Erreur (degrés)")
axes[0, 0].set_xlabel("Temps normalisé (s)")
axes[0, 0].legend(fontsize=8)
axes[0, 0].grid(True, linestyle=':', alpha=0.6)

x_idx = np.arange(12)
colors_bar = ['#C53030' if abs(np.degrees(e)) > 1.0 else '#2B6CB0' for e in err_static]
axes[0, 1].bar(x_idx, np.degrees(err_static), color=colors_bar)
axes[0, 1].axhline(0, color='black', linewidth=0.8)
axes[0, 1].set_xticks(x_idx)
axes[0, 1].set_xticklabels([n.replace("j_", "") for n in joint_names], rotation=45, ha='right', fontsize=8)
axes[0, 1].set_title("Erreur statique PD sous gravité (Posture debout, sans terme I)", fontweight='bold')
axes[0, 1].set_ylabel("Erreur statique (degrés)")
axes[0, 1].grid(True, axis='y', linestyle=':', alpha=0.6)

axes[1, 0].plot(t_real, q_real[:, 3], color='#1A365D', linewidth=1.6, label='j_tibia_r (genou droit)')
axes[1, 0].plot(t_real, q_real[:, 1], color='#C53030', linewidth=1.4, label='j_thigh1_r (hanche roulis)')
axes[1, 0].axvspan(best_lag_real, best_lag_real + best_alpha * t_cmd[-1], color='#FED7D7', alpha=0.45, label='Phase marche réelle (8.37 s vs 7.65 s)')
axes[1, 0].set_title("Chronologie complète de l'essai réel (robot_state 5.txt)", fontweight='bold')
axes[1, 0].set_xlabel("Temps réel (s)")
axes[1, 0].set_ylabel("Angle (rad)")
axes[1, 0].set_xlim(0, 32)
axes[1, 0].legend(fontsize=8)
axes[1, 0].grid(True, linestyle=':', alpha=0.6)

dt_real_all = np.diff(t_real)
axes[1, 1].plot(t_real[:-1], 1.0 / dt_real_all, color='#2B6CB0', linewidth=1.3)
axes[1, 1].axvspan(best_lag_real, best_lag_real + best_alpha * t_cmd[-1], color='#FED7D7', alpha=0.45, label='Phase marche (lecture ~4.5 Hz)')
axes[1, 1].set_title("Fréquence de lecture télémétrique sur le bus Dynamixel", fontweight='bold')
axes[1, 1].set_xlabel("Temps réel (s)")
axes[1, 1].set_ylabel("Fréquence (Hz)")
axes[1, 1].set_xlim(0, 32)
axes[1, 1].legend(fontsize=8)
axes[1, 1].grid(True, linestyle=':', alpha=0.6)

plt.tight_layout()
plt.savefig(f"{OUT_DIR}/diagnostics_reel_v3.png", dpi=200)
plt.close()
