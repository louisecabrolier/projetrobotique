import numpy as np
from scipy.linalg import solve_discrete_are
import matplotlib.pyplot as plt

# ==============================================================================
# 1. PARAMETRES GEOMETRIQUES DU DARWIN-OP (extraits de darwin.urdf et du sujet)
# ==============================================================================
dt = 0.01           # Pas de temps (100 Hz, impose par dynamic_main.cpp)
g = 9.81            # Gravite (m/s^2)

y_hip = 0.037       # Demi-ecartement des hanches (m)
L1 = 0.093          # Longueur cuisse (m)
L2 = 0.093          # Longueur tibia (m)
foot_height = 0.0335 # Hauteur cheville-sol (m)

z_hip = 0.200       # Hauteur nominale des hanches au-dessus du sol (< 0.2195 m)
zc = 0.260          # Hauteur nominale du Centre de Masse (CoM) (m)

# ==============================================================================
# 2. PLANIFICATION DES EMPREINTES ET DE LA TRAJECTOIRE ZMP DE REFERENCE
# ==============================================================================
# Sequence d'empreintes au sol (x, y) pour 6 pas en ligne droite
footsteps = np.array([
    [0.00,  0.000],   # 0: Depart centre (double support)
    [0.00, -y_hip],   # 1: Appui pied droit
    [0.04,  y_hip],   # 2: Appui pied gauche
    [0.08, -y_hip],   # 3: Appui pied droit
    [0.12,  y_hip],   # 4: Appui pied gauche
    [0.16, -y_hip],   # 5: Appui pied droit
    [0.20,  y_hip],   # 6: Appui pied gauche
    [0.20,  0.000]    # 7: Arret centre (double support)
])

T_init = 1.0        # Temps immobile initial (s)
T_ss = 0.60         # Duree phase simple support (s)
T_ds = 0.20         # Duree phase double support (s)
T_end = 2.0         # Temps immobile final (s) + marge horizon Preview Control

n_init = int(round(T_init / dt))
n_ss = int(round(T_ss / dt))
n_ds = int(round(T_ds / dt))
n_end = int(round(T_end / dt))

zmp_ref_x = [np.zeros(n_init)]
zmp_ref_y = [np.zeros(n_init)]

# Construction du profil ZMP (palier en simple support, rampe en double support)
for k in range(len(footsteps) - 1):
    p_curr = footsteps[k]
    p_next = footsteps[k + 1]
    
    # Simple support sur l'empreinte k (sauf au tout debut k=0)
    if k > 0:
        zmp_ref_x.append(np.full(n_ss, p_curr[0]))
        zmp_ref_y.append(np.full(n_ss, p_curr[1]))
    
    # Double support : transition lineaire vers l'empreinte k+1
    zmp_ref_x.append(np.linspace(p_curr[0], p_next[0], n_ds, endpoint=False))
    zmp_ref_y.append(np.linspace(p_curr[1], p_next[1], n_ds, endpoint=False))

zmp_ref_x.append(np.full(n_end, footsteps[-1, 0]))
zmp_ref_y.append(np.full(n_end, footsteps[-1, 1]))

zmp_ref_x = np.concatenate(zmp_ref_x)
zmp_ref_y = np.concatenate(zmp_ref_y)
N_total = len(zmp_ref_x)

# ==============================================================================
# 3. CONTROLEUR PREDICTIF (PREVIEW CONTROL) DU PENDULE INVERSE LINEAIRE (LIPM)
# ==============================================================================
A = np.array([
    [1.0, dt,  0.5 * dt**2],
    [0.0, 1.0, dt],
    [0.0, 0.0, 1.0]
])
B = np.array([[dt**3 / 6.0], [dt**2 / 2.0], [dt]])
C = np.array([[1.0, 0.0, -zc / g]])

# Systeme augmente avec integrateur d'erreur ZMP
A_tilde = np.block([
    [np.eye(1), C @ A],
    [np.zeros((3, 1)), A]
])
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

# Calcul des gains de previsualisation Gd sur NL = 160 pas (1.6 s)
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

# ==============================================================================
# 4. TRAJECTOIRES DES PIEDS EN VOL (DEGRE 3 EN X/Y, DEGRE 4 EN Z)
# ==============================================================================
Z_pied = 0.020  # Hauteur max levee de pied (< 0.03 m selon Figure 2)

foot_r = np.zeros((N_sim, 3))
foot_l = np.zeros((N_sim, 3))
foot_r[:, 1] = -y_hip
foot_l[:, 1] =  y_hip

# Reconstitution exacte des fenetres temporelles de simple support
idx = n_init + n_ds  # Fin de la premiere transition vers pied droit (pas 1)
curr_r = np.array([0.0, -y_hip])
curr_l = np.array([0.0,  y_hip])

for k in range(1, len(footsteps) - 1):
    # Pendant le pas k, le pied k est au sol, l'autre pied avance vers footsteps[k+1]
    is_right_support = (footsteps[k, 1] < 0)
    target = footsteps[k + 1].copy()
    if k == len(footsteps) - 2:
        # Dernier pas : le pied mobile revient s'aligner a cote du pied d'appui
        target[1] = y_hip if is_right_support else -y_hip
    
    start_pos = curr_l.copy() if is_right_support else curr_r.copy()
    
    for i in range(n_ss):
        if idx + i >= N_sim:
            break
        tau = i / float(n_ss - 1)
        s3 = 3.0 * tau**2 - 2.0 * tau**3          # Polynome cubique (degre 3)
        s4 = 16.0 * Z_pied * (tau**2) * ((1.0 - tau)**2) # Polynome degre 4
        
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
        
    # Phase double support suivante : les deux pieds restent fixes au sol
    for i in range(n_ds):
        if idx + n_ss + i >= N_sim:
            break
        foot_r[idx + n_ss + i] = [curr_r[0], curr_r[1], 0.0]
        foot_l[idx + n_ss + i] = [curr_l[0], curr_l[1], 0.0]
        
    idx += n_ss + n_ds

# Maintien des positions finales jusqu'a N_sim
if idx < N_sim:
    foot_r[idx:] = [curr_r[0], curr_r[1], 0.0]
    foot_l[idx:] = [curr_l[0], curr_l[1], 0.0]

# ==============================================================================
# 5. CINEMATIQUE INVERSE ANALYTIQUE (6 DDL PAR JAMBE)
# ==============================================================================
def leg_ik(p_pelvis, p_foot, side):
    """
    side = -1 pour la jambe droite (R), +1 pour la jambe gauche (L)
    Retourne [pelvis, thigh1, thigh2, tibia, ankle1, ankle2]
    """
    p_hip = np.array([p_pelvis[0], p_pelvis[1] + side * y_hip, p_pelvis[2]])
    p_ankle = np.array([p_foot[0], p_foot[1], p_foot[2] + foot_height])
    
    d = p_ankle - p_hip
    r = np.linalg.norm(d)
    r = min(r, L1 + L2 - 1e-5)  # Evite la singularite jambe tendue
    
    cos_knee = np.clip((r**2 - L1**2 - L2**2) / (2.0 * L1 * L2), -1.0, 1.0)
    q_knee = np.arccos(cos_knee)
    
    q_hip_roll = np.arctan2(d[1], -d[2])
    alpha = np.arcsin(np.clip((L2 * np.sin(q_knee)) / r, -1.0, 1.0))
    q_hip_pitch = -np.arctan2(d[0], np.sqrt(d[1]**2 + d[2]**2)) - alpha
    
    q_ankle_pitch = -q_hip_pitch - q_knee
    q_ankle_roll = -q_hip_roll
    q_pelvis = 0.0
    
    # Adaptation des signes aux reperes URDF de darwin.urdf
    if side == -1:  # Jambe droite (axe X pointe vers le bas dans l'URDF)
        return np.array([q_pelvis, q_hip_roll, q_hip_pitch, q_knee, -q_ankle_pitch, q_ankle_roll])
    else:           # Jambe gauche (axe X pointe vers le haut dans l'URDF)
        return np.array([q_pelvis, q_hip_roll, -q_hip_pitch, -q_knee, q_ankle_pitch, q_ankle_roll])

Q = np.zeros((N_sim, 12))
for k in range(N_sim):
    p_pelvis = np.array([com_x[0, k], com_y[0, k], z_hip])
    Q[k, 0:6]  = leg_ik(p_pelvis, foot_r[k], side=-1) # Droite
    Q[k, 6:12] = leg_ik(p_pelvis, foot_l[k], side=+1) # Gauche

# ==============================================================================
# 6. EXPORTATION VERS dynamic_test.txt (FORMAT TABULE POUR dynamic_main.cpp)
# ==============================================================================
output_file = "dynamic_test.txt"
with open(output_file, "w") as f:
    for k in range(N_sim):
        if k == 0:
            col0 = f"{N_sim}"          # Ligne 0 : nombre total de lignes (sizet)
        elif k == 1:
            col0 = f"{dt:.4f}"         # Ligne 1 : pas de temps (temp)
        else:
            col0 = f"{k * dt:.4f}"     # Lignes suivantes : temps courant
        angles_str = "\t".join(f"{val:.6f}" for val in Q[k])
        f.write(f"{col0}\t{angles_str}\n")

print(f"Fichier '{output_file}' genere avec succes ({N_sim} lignes, dt = {dt} s).")

# ==============================================================================
# 7. TRACES DES COURBES POUR LE RAPPORT
# ==============================================================================
t = np.arange(N_sim) * dt

fig, axes = plt.subplots(3, 1, figsize=(10, 11))

# Graphique 1 : ZMP et CoM (X et Y)
axes[0].plot(t, zmp_ref_x[:N_sim], 'k--', label='ZMP ref X')
axes[0].plot(t, zmp_real_x, 'b-', label='ZMP reel X')
axes[0].plot(t, com_x[0], 'r-', linewidth=2, label='CoM X')
axes[0].plot(t, zmp_ref_y[:N_sim], 'g--', label='ZMP ref Y')
axes[0].plot(t, com_y[0], 'm-', linewidth=2, label='CoM Y')
axes[0].set_title("Trajectoires ZMP et Centre de Masse (CoM)")
axes[0].set_ylabel("Position (m)")
axes[0].legend(loc='upper left', ncol=3)
axes[0].grid(True)

# Graphique 2 : Trajectoires des pieds en X, Y, Z
axes[1].plot(t, foot_r[:, 0], 'b-', label='Pied Droit X')
axes[1].plot(t, foot_l[:, 0], 'r--', label='Pied Gauche X')
axes[1].plot(t, foot_r[:, 2] * 5, 'c-', label='Pied Droit Z (x5)')
axes[1].plot(t, foot_l[:, 2] * 5, 'm--', label='Pied Gauche Z (x5)')
axes[1].set_title("Trajectoires des pieds (Cubique en X/Y, Degre 4 en Z <= 0.02 m)")
axes[1].set_ylabel("Position (m)")
axes[1].legend(loc='upper left', ncol=2)
axes[1].grid(True)

# Graphique 3 : Angles articulaires de la jambe droite
joint_names = ['pelvis_r', 'thigh1_r', 'thigh2_r', 'tibia_r', 'ankle1_r', 'ankle2_r']
for j in range(6):
    axes[2].plot(t, Q[:, j], label=joint_names[j])
axes[2].set_title("Angles articulaires generes (Jambe droite)")
axes[2].set_xlabel("Temps (s)")
axes[2].set_ylabel("Angle (rad)")
axes[2].legend(loc='upper right', ncol=3)
axes[2].grid(True)

plt.tight_layout()
plt.savefig("courbes_marche_darwin.png", dpi=200)
plt.show()
