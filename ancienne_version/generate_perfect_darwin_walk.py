import numpy as np
from scipy.linalg import solve_discrete_are
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARAMÈTRES GÉOMÉTRIQUES DU DARWIN-OP
# ==============================================================================
dt = 0.01            # 100 Hz
g = 9.81
y_hip = 0.037        # Demi-écartement hanches (m)
L1 = 0.093           # Cuisse (m)
L2 = 0.093           # Tibia (m)
foot_height = 0.0335 # Hauteur cheville-sol (m)

zc = 0.220           # Hauteur CoM (m)
z_hip = 0.195        # Hauteur nominale du pelvis au-dessus du sol (m)

# Paramètres de flexion des genoux du prof
knee_offset_x = 0.04
aThigh = np.arctan(knee_offset_x / L1) # 0.406189 rad
aTibia = np.arctan(knee_offset_x / L2) # 0.406189 rad

# Empreintes (x, y) pour 6 pas
stride_x = 0.030     # 3.0 cm par pas
footsteps = np.array([
    [0.0 * stride_x,  0.000],  # 0: Position repos initiale
    [0.0 * stride_x, -y_hip],  # 1: Balancement vers pied droit
    [1.0 * stride_x,  y_hip],  # 2: Pas 1 pied gauche
    [2.0 * stride_x, -y_hip],  # 3: Pas 2 pied droit
    [3.0 * stride_x,  y_hip],  # 4: Pas 3 pied gauche
    [4.0 * stride_x, -y_hip],  # 5: Pas 4 pied droit
    [5.0 * stride_x,  y_hip],  # 6: Pas 5 pied gauche
    [5.0 * stride_x, -y_hip],  # 7: Pas 6 pied droit rejoint
    [5.0 * stride_x,  0.000]   # 8: Repos final au centre
])

T_init = 1.0         # Immobile au départ (s)
T_ss = 0.60          # Simple support (s)
T_ds = 0.20          # Double support (s)
T_end = 2.0          # Immobile final (s)

n_init = int(round(T_init / dt))
n_ss = int(round(T_ss / dt))
n_ds = int(round(T_ds / dt))
n_end = int(round(T_end / dt))

# Construction ZMP de référence
zmp_x = [np.zeros(n_init)]
zmp_y = [np.zeros(n_init)]

for k in range(len(footsteps) - 1):
    p_curr = footsteps[k]
    p_next = footsteps[k + 1]
    if k > 0:
        zmp_x.append(np.full(n_ss, p_curr[0]))
        zmp_y.append(np.full(n_ss, p_curr[1]))
    zmp_x.append(np.linspace(p_curr[0], p_next[0], n_ds, endpoint=False))
    zmp_y.append(np.linspace(p_curr[1], p_next[1], n_ds, endpoint=False))

zmp_x.append(np.full(n_end, footsteps[-1, 0]))
zmp_y.append(np.full(n_end, footsteps[-1, 1]))

zmp_ref_x = np.concatenate(zmp_x)
zmp_ref_y = np.concatenate(zmp_y)
N_total = len(zmp_ref_x)

# Preview Control LIPM (Kajita)
A = np.array([
    [1.0, dt, 0.5 * dt**2],
    [0.0, 1.0, dt],
    [0.0, 0.0, 1.0]
])
B = np.array([[dt**3 / 6.0], [dt**2 / 2.0], [dt]])
C = np.array([[1.0, 0.0, -zc / g]])

A_tilde = np.block([[np.eye(1), C @ A], [np.zeros((3, 1)), A]])
B_tilde = np.vstack([C @ B, B])
I_tilde = np.vstack([np.eye(1), np.zeros((3, 1))])

Qe = 1.0
R = 1e-6
Q_tilde = np.zeros((4, 4))
Q_tilde[0, 0] = Qe

P = solve_discrete_are(A_tilde, B_tilde, Q_tilde, np.array([[R]]))
K = np.linalg.inv(R + B_tilde.T @ P @ B_tilde) @ (B_tilde.T @ P @ A_tilde)
Ks = K[0, 0]
Kx = K[0, 1:4]

NL = 160
Ac = A_tilde - B_tilde @ K
X_tilde = -Ac.T @ P @ I_tilde
Gd = np.zeros(NL)
for j in range(NL):
    Gd[j] = (np.linalg.inv(R + B_tilde.T @ P @ B_tilde) @ (B_tilde.T @ X_tilde))[0, 0]
    X_tilde = Ac.T @ X_tilde

N_sim = N_total - NL
com_x = np.zeros((3, N_sim))
com_y = np.zeros((3, N_sim))
zmp_real_x = np.zeros(N_sim)
zmp_real_y = np.zeros(N_sim)

err_sum_x = 0.0
err_sum_y = 0.0

for k in range(N_sim - 1):
    px = (C @ com_x[:, k])[0]
    py = (C @ com_y[:, k])[0]
    zmp_real_x[k] = px
    zmp_real_y[k] = py
    
    err_sum_x += (px - zmp_ref_x[k])
    err_sum_y += (py - zmp_ref_y[k])
    
    ux = -Ks * err_sum_x - Kx @ com_x[:, k] - np.dot(Gd, zmp_ref_x[k+1:k+1+NL])
    uy = -Ks * err_sum_y - Kx @ com_y[:, k] - np.dot(Gd, zmp_ref_y[k+1:k+1+NL])
    
    com_x[:, k + 1] = A @ com_x[:, k] + (B * ux).flatten()
    com_y[:, k + 1] = A @ com_y[:, k] + (B * uy).flatten()

zmp_real_x[-1] = (C @ com_x[:, -1])[0]
zmp_real_y[-1] = (C @ com_y[:, -1])[0]

# Trajectoires des pieds
Z_pied = 0.015       # 1.5 cm de levée de pied
foot_r = np.zeros((N_sim, 3))
foot_l = np.zeros((N_sim, 3))
foot_r[:, 1] = -y_hip
foot_l[:, 1] =  y_hip

curr_r = np.array([0.0, -y_hip])
curr_l = np.array([0.0,  y_hip])
idx = n_init + n_ds

for k in range(1, len(footsteps) - 1):
    is_right_support = (footsteps[k, 1] < 0)
    target = footsteps[k + 1].copy()
    if k == len(footsteps) - 2:
        target[1] = y_hip if is_right_support else -y_hip
    start_pos = curr_l.copy() if is_right_support else curr_r.copy()
    
    for i in range(n_ss):
        if idx + i >= N_sim: break
        tau = i / float(n_ss - 1)
        s3 = 3.0 * tau**2 - 2.0 * tau**3
        s4 = 16.0 * Z_pied * (tau**2) * ((1.0 - tau)**2)
        pos_xy = start_pos + (target - start_pos) * s3
        if is_right_support:
            foot_l[idx + i] = [pos_xy[0], pos_xy[1], s4]
            foot_r[idx + i] = [curr_r[0], curr_r[1], 0.0]
        else:
            foot_r[idx + i] = [pos_xy[0], pos_xy[1], s4]
            foot_l[idx + i] = [curr_l[0], curr_l[1], 0.0]
            
    if is_right_support:
        curr_l = target
    else:
        curr_r = target
        
    for i in range(n_ds):
        if idx + n_ss + i >= N_sim: break
        foot_r[idx + n_ss + i] = [curr_r[0], curr_r[1], 0.0]
        foot_l[idx + n_ss + i] = [curr_l[0], curr_l[1], 0.0]
    idx += n_ss + n_ds

if idx < N_sim:
    foot_r[idx:] = [curr_r[0], curr_r[1], 0.0]
    foot_l[idx:] = [curr_l[0], curr_l[1], 0.0]

# Cinématique inverse analytique pour Darwin-OP
# Posture nominale : les 2 genoux fléchis, chevilles et hanches parallèles
def solve_ik_leg(p_pelvis, p_foot, side):
    """
    side: -1 pour Right, +1 pour Left
    p_pelvis: position [x, y, z] du pelvis
    p_foot: position [x, y, z] de la semelle au sol
    """
    # Position de la hanche
    p_hip = np.array([p_pelvis[0], p_pelvis[1] + side * y_hip, p_pelvis[2]])
    # Position du centre de la cheville
    p_ankle = np.array([p_foot[0], p_foot[1], p_foot[2] + foot_height])
    
    # Vecteur hanche -> cheville
    d = p_ankle - p_hip
    r = np.linalg.norm(d)
    r = min(max(r, 0.05), L1 + L2 - 1e-4)
    
    # Angle du genou (loi des cosinus)
    cos_knee = np.clip((r**2 - L1**2 - L2**2) / (2.0 * L1 * L2), -1.0, 1.0)
    q_knee = np.arccos(cos_knee) # [0, pi]
    
    # Inclinaisons
    q_hip_roll = np.arctan2(d[1], -d[2])
    alpha = np.arcsin(np.clip((L2 * np.sin(q_knee)) / r, -1.0, 1.0))
    q_hip_pitch = -np.arctan2(d[0], np.sqrt(d[1]**2 + d[2]**2)) - alpha
    
    q_ankle_pitch = -q_hip_pitch - q_knee
    q_ankle_roll = -q_hip_roll
    q_yaw = 0.0
    
    # Adaptation stricte aux conventions URDF du prof (main.cpp) :
    # jambe droite : pelvis, thigh1(roll), thigh2(pitch), tibia(knee), ankle1(pitch), ankle2(roll)
    # jambe gauche : pelvis, thigh1(roll), thigh2(pitch), tibia(knee), ankle1(pitch), ankle2(roll)
    # Dans main.cpp du prof :
    # Droite : [0.0, 0.3, -aThigh,  (aThigh+aTibia),  aTibia, 0.3]
    # Gauche : [0.0, 0.3,  aThigh, -(aThigh+aTibia), -aTibia, 0.3]
    
    if side == -1: # Droite
        return np.array([
            q_yaw,
            0.3 + q_hip_roll,
            q_hip_pitch,
            q_knee,
            q_ankle_pitch,
            0.3 + q_ankle_roll
        ])
    else: # Gauche
        return np.array([
            q_yaw,
            0.3 - q_hip_roll,
            -q_hip_pitch,
            -q_knee,
            -q_ankle_pitch,
            0.3 - q_ankle_roll
        ])

Q = np.zeros((N_sim, 12))
for k in range(N_sim):
    p_pelvis = np.array([com_x[0, k], com_y[0, k], z_hip])
    Q[k, 0:6]  = solve_ik_leg(p_pelvis, foot_r[k], side=-1)
    Q[k, 6:12] = solve_ik_leg(p_pelvis, foot_l[k], side=+1)

# Écriture du fichier dynamic_test.txt formaté pour dynamic_main.cpp
output_file = "/home/varennes/Bureau/robotdarwin/gei845_ws/dynamic_test.txt"
with open(output_file, "w") as f:
    for k in range(N_sim):
        if k == 0:
            col0 = f"{N_sim}"
        elif k == 1:
            col0 = f"{dt:.4f}"
        else:
            col0 = f"{k * dt:.4f}"
        angles_str = "\t".join(f"{val:.6f}" for val in Q[k])
        f.write(f"{col0}\t{angles_str}\n")

# Copie également dans le dossier racine du projet
with open("/home/varennes/Bureau/robotdarwin/dynamic_test.txt", "w") as f:
    for k in range(N_sim):
        if k == 0: col0 = f"{N_sim}"
        elif k == 1: col0 = f"{dt:.4f}"
        else: col0 = f"{k * dt:.4f}"
        angles_str = "\t".join(f"{val:.6f}" for val in Q[k])
        f.write(f"{col0}\t{angles_str}\n")

print(f"Génération terminée : {N_sim} points écrits dans '{output_file}'.")

# Tracer et sauvegarder les figures requises
t = np.arange(N_sim) * dt
fig, axes = plt.subplots(3, 1, figsize=(10, 12))

# 1. ZMP et CoM
axes[0].plot(t, zmp_ref_x[:N_sim], 'k--', label='ZMP ref X')
axes[0].plot(t, zmp_real_x, 'b-', label='ZMP réel X')
axes[0].plot(t, com_x[0], 'r-', linewidth=2, label='CoM X')
axes[0].plot(t, zmp_ref_y[:N_sim], 'g--', label='ZMP ref Y')
axes[0].plot(t, com_y[0], 'm-', linewidth=2, label='CoM Y')
axes[0].set_title("Planification ZMP et Trajectoire du Centre de Masse (CoM)")
axes[0].set_ylabel("Position (m)")
axes[0].legend(loc='upper left', ncol=3)
axes[0].grid(True)

# 2. Pieds
axes[1].plot(t, foot_r[:, 0], 'b-', label='Pied Droit X')
axes[1].plot(t, foot_l[:, 0], 'r--', label='Pied Gauche X')
axes[1].plot(t, foot_r[:, 2] * 5, 'c-', label='Pied Droit Z (x5)')
axes[1].plot(t, foot_l[:, 2] * 5, 'm--', label='Pied Gauche Z (x5)')
axes[1].set_title("Trajectoires des Pieds (Degré 3 en X/Y, Degré 4 en Z ≤ 0.015 m)")
axes[1].set_ylabel("Position (m)")
axes[1].legend(loc='upper left', ncol=2)
axes[1].grid(True)

# 3. Angles articulaires
joint_names = ['pelvis_r', 'thigh1_r', 'thigh2_r', 'tibia_r', 'ankle1_r', 'ankle2_r']
for j in range(6):
    axes[2].plot(t, Q[:, j], label=joint_names[j])
axes[2].set_title("Angles Articulaires de la Jambe Droite")
axes[2].set_xlabel("Temps (s)")
axes[2].set_ylabel("Angle (rad)")
axes[2].legend(loc='upper right', ncol=3)
axes[2].grid(True)

plt.tight_layout()
plt.savefig("/home/varennes/Bureau/robotdarwin/courbes_marche_darwin.png", dpi=200)
print("Graphiques sauvegardés dans 'courbes_marche_darwin.png'.")
