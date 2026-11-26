import numpy as np
from scipy.linalg import solve_discrete_are
import matplotlib.pyplot as plt

# ==============================================================================
# Paramètres géométriques et physiques du Darwin-OP
# ==============================================================================
dt = 0.01            # 100 Hz
g = 9.81
y_hip = 0.037        # Distance hanche-centre (m)
L1 = 0.093           # Cuisse (m)
L2 = 0.093           # Tibia (m)
foot_height = 0.0335 # Hauteur cheville-sol (m)

zc = 0.22            # Hauteur nominale du Centre de Masse (m)
z_hip = 0.190        # Hauteur nominale du pelvis au-dessus du sol (m)

# Empreintes au sol (x, y) pour 6 pas
# Le robot commence pieds joints à x=0
stride_x = 0.035     # Longueur de pas (3.5 cm pour garantir la stabilité)
footsteps = np.array([
    [0 * stride_x,  0.000],  # 0: Position initiale double support
    [0 * stride_x, -y_hip],  # 1: Appui Droit (balancement à droite)
    [1 * stride_x,  y_hip],  # 2: Pas 1 Pied Gauche avance
    [2 * stride_x, -y_hip],  # 3: Pas 2 Pied Droit avance
    [3 * stride_x,  y_hip],  # 4: Pas 3 Pied Gauche avance
    [4 * stride_x, -y_hip],  # 5: Pas 4 Pied Droit avance
    [5 * stride_x,  y_hip],  # 6: Pas 5 Pied Gauche avance
    [5 * stride_x, -y_hip],  # 7: Pas 6 Pied Droit rejoint (double support)
    [5 * stride_x,  0.000]   # 8: Arrêt final au centre
])

T_init = 1.0         # Immobile au début (s)
T_ss = 0.50          # Simple support (s)
T_ds = 0.20          # Double support (s)
T_end = 2.0          # Immobile à la fin (s)

n_init = int(round(T_init / dt))
n_ss = int(round(T_ss / dt))
n_ds = int(round(T_ds / dt))
n_end = int(round(T_end / dt))

# Trajectoire ZMP de référence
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

# Preview Control (Kajita)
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

err_sum_x = 0.0
err_sum_y = 0.0

for k in range(N_sim - 1):
    px = (C @ com_x[:, k])[0]
    py = (C @ com_y[:, k])[0]
    err_sum_x += (px - zmp_ref_x[k])
    err_sum_y += (py - zmp_ref_y[k])
    ux = -Ks * err_sum_x - Kx @ com_x[:, k] - np.dot(Gd, zmp_ref_x[k+1:k+1+NL])
    uy = -Ks * err_sum_y - Kx @ com_y[:, k] - np.dot(Gd, zmp_ref_y[k+1:k+1+NL])
    com_x[:, k + 1] = A @ com_x[:, k] + (B * ux).flatten()
    com_y[:, k + 1] = A @ com_y[:, k] + (B * uy).flatten()

# Trajectoires des pieds
Z_pied = 0.020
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

print(f"Trajectoires generees: {N_sim} points ({N_sim*dt:.2f} s)")
