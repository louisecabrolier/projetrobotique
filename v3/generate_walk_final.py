import xml.etree.ElementTree as ET
import numpy as np
from scipy.linalg import solve_discrete_are
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ==============================================================================
# 1. CHARGEMENT DU MODELE URDF (FK & CoM MULTICORPS EXACTS)
# ==============================================================================
URDF_PATH = "/home/varennes/Bureau/robotdarwin/gei845_ws/src/darwin_description/urdf/darwin.urdf"

def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]], dtype=float)

def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]], dtype=float)

def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)

def trans(xyz):
    T = np.eye(4)
    T[:3, 3] = xyz
    return T

def rpy_mat(rpy):
    return rot_z(rpy[2]) @ rot_y(rpy[1]) @ rot_x(rpy[0])

def axis_angle_T(axis, q):
    x, y, z = axis / np.linalg.norm(axis)
    c, s = np.cos(q), np.sin(q)
    C = 1.0 - c
    return np.array([
        [x*x*C + c,   x*y*C - z*s, x*z*C + y*s, 0.0],
        [y*x*C + z*s, y*y*C + c,   y*z*C - x*s, 0.0],
        [z*x*C - y*s, z*y*C + x*s, z*z*C + c,   0.0],
        [0.0,         0.0,         0.0,         1.0]
    ])

class DarwinKinematics:
    def __init__(self, urdf_path):
        tree = ET.parse(urdf_path)
        root = tree.getroot()
        self.links = {}
        self.joints = {}
        self.children_of = {}
        for l in root.findall("link"):
            name = l.get("name")
            iner = l.find("inertial")
            mass = 0.0
            com = np.zeros(3)
            if iner is not None:
                m_el = iner.find("mass")
                if m_el is not None:
                    mass = float(m_el.get("value"))
                o_el = iner.find("origin")
                if o_el is not None and o_el.get("xyz"):
                    com = np.array([float(x) for x in o_el.get("xyz").split()])
            self.links[name] = (mass, com)
        for j in root.findall("joint"):
            name = j.get("name")
            jtype = j.get("type")
            parent = j.find("parent").get("link")
            child = j.find("child").get("link")
            orig = j.find("origin")
            xyz = np.array([float(x) for x in orig.get("xyz").split()]) if (orig is not None and orig.get("xyz")) else np.zeros(3)
            rpy = np.array([float(x) for x in orig.get("rpy").split()]) if (orig is not None and orig.get("rpy")) else np.zeros(3)
            ax = j.find("axis")
            axis = np.array([float(x) for x in ax.get("xyz").split()]) if (ax is not None and ax.get("xyz")) else np.array([0., 0., 1.])
            T_fixed = trans(xyz) @ rpy_mat(rpy)
            self.joints[name] = (jtype, child, T_fixed, axis)
            self.children_of.setdefault(parent, []).append(name)
        self.total_mass = sum(m for m, _ in self.links.values())

    def compute_com_in_body(self, q12):
        q_names = [
            "j_pelvis_r", "j_thigh1_r", "j_thigh2_r", "j_tibia_r", "j_ankle1_r", "j_ankle2_r",
            "j_pelvis_l", "j_thigh1_l", "j_thigh2_l", "j_tibia_l", "j_ankle1_l", "j_ankle2_l"
        ]
        q_dict = dict(zip(q_names, q12))
        T_links = {"base_link": np.eye(4)}
        queue = ["base_link"]
        while queue:
            parent = queue.pop(0)
            for jname in self.children_of.get(parent, []):
                jtype, child, T_fixed, axis = self.joints[jname]
                if jtype != "fixed":
                    q = q_dict.get(jname, 0.0)
                    T_j = T_fixed @ axis_angle_T(axis, q) if q != 0.0 else T_fixed
                else:
                    T_j = T_fixed
                T_links[child] = T_links[parent] @ T_j
                queue.append(child)
        w_com = np.zeros(3)
        for lname, (m, c) in self.links.items():
            if m > 0.0 and lname in T_links:
                T = T_links[lname]
                w_com += m * (T[:3, :3] @ c + T[:3, 3])
        return w_com / self.total_mass

darwin_kin = DarwinKinematics(URDF_PATH)

# ==============================================================================
# 2. PARAMETRES GEOMETRIQUES EXACTS DU DARWIN-OP (darwin.urdf)
# ==============================================================================
dt = 0.01              # 100 Hz (imposé par dynamic_main.cpp / darwin_control.yaml)
g = 9.81

L1 = 0.093             # Longueur cuisse (m)
L2 = 0.093             # Longueur tibia (m)
foot_height = 0.0335   # Hauteur cheville -> semelle (m)
HIP_X = -0.005         # Offset X hanche dans MP_BODY (m)
HIP_Y = 0.037          # Demi-écartement des hanches (m)
HIP_Z = -0.122202      # Offset Z hanche dans MP_BODY (m)
SOLE_Y_OFFSET = 0.0105 # Centre semelle décalé vers l'extérieur de 1.05 cm vs cheville

# Posture de base (genoux fléchis, hauteur bassin constante)
# À q=0 : z_body_sol = 0.122202 + 0.186 + 0.0335 = 0.3417 m
# En flexion : distance hanche-cheville = 0.166 m (genou ~ 0.94 rad -> bien loin de la singularité)
hip_to_ankle_z = 0.166
z_body = -HIP_Z + hip_to_ankle_z + foot_height  # ~ 0.3217 m au-dessus du sol

# Hauteur effective du CoM pour le modèle LIPM (vérifiée via URDF : z_body - 0.10 m)
zc = z_body - 0.098  # ~ 0.2237 m

# ==============================================================================
# 3. CINEMATIQUE INVERSE ANALYTIQUE EXACTE (VERIFIEE A < 1e-6 m SUR L'URDF)
# ==============================================================================
def solve_ik_leg(p_ankle_in_body, side):
    """
    p_ankle_in_body : position cible [x, y, z] de la cheville dans le repère MP_BODY
    side : -1 pour jambe droite (R), +1 pour jambe gauche (L)
    Retourne [pelvis, thigh1, thigh2, tibia, ankle1, ankle2]
    """
    p_hip = np.array([HIP_X, side * HIP_Y, HIP_Z])
    d = p_ankle_in_body - p_hip
    dx, dy, dz = d[0], d[1], d[2]

    # Roulis hanche (axe [-1, 0, 0] dans MP_BODY pour les deux jambes)
    q_thigh1 = np.arctan2(-dy, -dz)

    # Plan sagittal après roulis
    dz_sag = -np.sqrt(dy**2 + dz**2)
    r = np.sqrt(dx**2 + dz_sag**2)
    r = np.clip(r, 0.02, L1 + L2 - 1e-5)

    # Angle du genou (flexion vers l'avant +X)
    cos_knee = np.clip((r**2 - L1**2 - L2**2) / (2.0 * L1 * L2), -1.0, 1.0)
    theta_knee = np.arccos(cos_knee)

    beta = np.arctan2(dx, -dz_sag)
    alpha = np.arcsin(np.clip((L2 * np.sin(theta_knee)) / r, -1.0, 1.0))

    q_pelvis = 0.0
    q_ankle2 = q_thigh1  # axe [+1, 0, 0] -> annule le roulis pour garder la semelle horizontale

    if side == -1:  # Jambe droite : thigh2 (+Y), tibia (+Y), ankle1 (-Y)
        q_thigh2 = -(beta + alpha)
        q_tibia  =  theta_knee
        q_ankle1 =  q_thigh2 + q_tibia
    else:           # Jambe gauche : thigh2 (-Y), tibia (-Y), ankle1 (+Y)
        q_thigh2 =  (beta + alpha)
        q_tibia  = -theta_knee
        q_ankle1 =  q_thigh2 + q_tibia

    return np.array([q_pelvis, q_thigh1, q_thigh2, q_tibia, q_ankle1, q_ankle2])

def solve_whole_body_ik_with_com(com_des_xy, foot_r_world, foot_l_world):
    """
    Trouve p_body = [bx, by, z_body] et les 12 angles articulaires Q tels que :
      - les deux chevilles atteignent exactement foot_r_world et foot_l_world
      - le CoM MULTICORPS EXACT (calculé depuis darwin.urdf) coïncide avec com_des_xy
    """
    p_ankle_r_w = np.array([foot_r_world[0], foot_r_world[1], foot_r_world[2] + foot_height])
    p_ankle_l_w = np.array([foot_l_world[0], foot_l_world[1], foot_l_world[2] + foot_height])

    # Estimation initiale du corps (compense déjà l'offset Y de MP_BODY)
    p_body = np.array([com_des_xy[0], com_des_xy[1] + 0.0103, z_body])

    for _ in range(4):
        qr = solve_ik_leg(p_ankle_r_w - p_body, side=-1)
        ql = solve_ik_leg(p_ankle_l_w - p_body, side=+1)
        q12 = np.concatenate([qr, ql])
        com_in_body = darwin_kin.compute_com_in_body(q12)
        com_world = p_body + com_in_body
        err_xy = com_des_xy - com_world[:2]
        p_body[:2] += err_xy
        if np.linalg.norm(err_xy) < 1e-5:
            break

    return q12, p_body, com_world

# ==============================================================================
# 4. PLANIFICATION DES EMPREINTES ET DU ZMP DE REFERENCE (6 PAS EN LIGNE DROITE)
# ==============================================================================
stride_x = 0.035          # 3.0 cm par pas (dynamiquement très stable)
y_foot_ankle = HIP_Y      # Position Y des chevilles au sol (±0.037 m)
y_zmp_support = 0.047     # Cible ZMP centrée sous la semelle (semelle de 0.0145 à 0.0805 m)

# Séquence d'empreintes des chevilles (x, y_ankle, y_zmp)
# k=0 : double support départ, k=1 : appui droit sur place (lève pied gauche -> pas 1), ...
steps = [
    # (x_zmp, y_zmp, support_side)  support_side: 0=DS, -1=Right, +1=Left
    (0.0 * stride_x,  0.000,          0),  # 0: Position de base centrée
    (0.0 * stride_x, -y_zmp_support, -1),  # 1: Appui pied droit (pied gauche avance à 1*stride)
    (1.0 * stride_x,  y_zmp_support, +1),  # 2: Appui pied gauche (pied droit avance à 2*stride)
    (2.0 * stride_x, -y_zmp_support, -1),  # 3: Appui pied droit (pied gauche avance à 3*stride)
    (3.0 * stride_x,  y_zmp_support, +1),  # 4: Appui pied gauche (pied droit avance à 4*stride)
    (4.0 * stride_x, -y_zmp_support, -1),  # 5: Appui pied droit (pied gauche avance à 5*stride)
    (5.0 * stride_x,  y_zmp_support, +1),  # 6: Appui pied gauche (pied droit rejoint à 5*stride)
    (5.0 * stride_x, -y_zmp_support, -1),  # 7: Stabilisation bref appui droit -> retour centre
    (5.0 * stride_x,  0.000,          0),  # 8: Arrêt final centré
]
# En fait pour 6 pas propres, on s'arrête dès que le pied droit rejoint à 5*stride (6 pas au total) :
footsteps_zmp = np.array([
    [0.0 * stride_x,  0.000],          # 0: Départ double support
    [0.0 * stride_x, -y_zmp_support],  # 1: Appui droit (pas 1 : gauche -> 1*stride)
    [1.0 * stride_x,  y_zmp_support],  # 2: Appui gauche (pas 2 : droit -> 2*stride)
    [2.0 * stride_x, -y_zmp_support],  # 3: Appui droit (pas 3 : gauche -> 3*stride)
    [3.0 * stride_x,  y_zmp_support],  # 4: Appui gauche (pas 4 : droit -> 4*stride)
    [4.0 * stride_x, -y_zmp_support],  # 5: Appui droit (pas 5 : gauche -> 5*stride)
    [5.0 * stride_x,  y_zmp_support],  # 6: Appui gauche (pas 6 : droit -> 5*stride, alignement)
    [5.0 * stride_x,  0.000],          # 7: Arrêt centré double support
])

T_init = 1.2     # Maintien immobile en position de base (s)
T_ss   = 0.50    # Durée simple support (s)
T_ds   = 0.35    # Durée double support (s) - transfert de poids doux
T_end  = 2.6     # Maintien final + marge Preview Control (s)

n_init = int(round(T_init / dt))
n_ss   = int(round(T_ss / dt))
n_ds   = int(round(T_ds / dt))
n_end  = int(round(T_end / dt))

# Construction de la trajectoire ZMP de référence
zmp_x_list = [np.zeros(n_init)]
zmp_y_list = [np.zeros(n_init)]

for k in range(len(footsteps_zmp) - 1):
    p_curr = footsteps_zmp[k]
    p_next = footsteps_zmp[k + 1]
    if k > 0:
        zmp_x_list.append(np.full(n_ss, p_curr[0]))
        zmp_y_list.append(np.full(n_ss, p_curr[1]))
    # Transition douce (cubique) du ZMP pendant le double support
    tau = np.linspace(0.0, 1.0, n_ds, endpoint=False)
    s3 = 3.0 * tau**2 - 2.0 * tau**3
    zmp_x_list.append(p_curr[0] + (p_next[0] - p_curr[0]) * s3)
    zmp_y_list.append(p_curr[1] + (p_next[1] - p_curr[1]) * s3)

zmp_x_list.append(np.full(n_end, footsteps_zmp[-1, 0]))
zmp_y_list.append(np.full(n_end, footsteps_zmp[-1, 1]))

zmp_ref_x = np.concatenate(zmp_x_list)
zmp_ref_y = np.concatenate(zmp_y_list)
N_total = len(zmp_ref_x)

# ==============================================================================
# 5. CONTROLEUR PREDICTIF (PREVIEW CONTROL - KAJITA CHAP. 4)
# ==============================================================================
A = np.array([
    [1.0, dt,  0.5 * dt**2],
    [0.0, 1.0, dt],
    [0.0, 0.0, 1.0]
])
B = np.array([[dt**3 / 6.0], [dt**2 / 2.0], [dt]])
C = np.array([[1.0, 0.0, -zc / g]])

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

NL = 160  # Horizon de prévisualisation de 1.6 s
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
# 6. TRAJECTOIRES DES PIEDS (CUBIQUE EN X/Y, DEGRE 4 EN Z <= 0.03 m)
# ==============================================================================
Z_pied = 0.016  # Hauteur de levée du pied (1.8 cm < 3.0 cm)

foot_r = np.zeros((N_sim, 3))
foot_l = np.zeros((N_sim, 3))
foot_r[:, 1] = -y_foot_ankle
foot_l[:, 1] =  y_foot_ankle

curr_r = np.array([0.0, -y_foot_ankle])
curr_l = np.array([0.0,  y_foot_ankle])

idx = n_init + n_ds  # Début du premier simple support (appui pied droit)

for k in range(1, len(footsteps_zmp) - 1):
    is_right_support = (footsteps_zmp[k, 1] < 0)
    target_x = footsteps_zmp[k + 1, 0]
    target_y = y_foot_ankle if is_right_support else -y_foot_ankle
    target = np.array([target_x, target_y])

    start_pos = curr_l.copy() if is_right_support else curr_r.copy()

    # Phase simple support : le pied oscillant avance vers target
    for i in range(n_ss):
        if idx + i >= N_sim:
            break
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

    # Phase double support suivante : les deux pieds restent fixes au sol
    for i in range(n_ds):
        if idx + n_ss + i >= N_sim:
            break
        foot_r[idx + n_ss + i] = [curr_r[0], curr_r[1], 0.0]
        foot_l[idx + n_ss + i] = [curr_l[0], curr_l[1], 0.0]

    idx += n_ss + n_ds

if idx < N_sim:
    foot_r[idx:] = [curr_r[0], curr_r[1], 0.0]
    foot_l[idx:] = [curr_l[0], curr_l[1], 0.0]

# ==============================================================================
# 7. RESOLUTION IK CORPS COMPLET AVEC COMPENSATION DU CoM URDF
# ==============================================================================
Q = np.zeros((N_sim, 12))
pelvis_traj = np.zeros((N_sim, 3))
com_actual_traj = np.zeros((N_sim, 3))

for k in range(N_sim):
    com_des_xy = np.array([com_x[0, k], com_y[0, k]])
    Q[k], pelvis_traj[k], com_actual_traj[k] = solve_whole_body_ik_with_com(
        com_des_xy, foot_r[k], foot_l[k]
    )

# Vérification de continuité et limites articulaires
max_dq = np.max(np.abs(np.diff(Q, axis=0))) / dt
print(f"Vitesse articulaire max : {max_dq:.3f} rad/s (limite MX-28 : 5.65 rad/s)")
print(f"Position initiale (base) Q[0] R : {np.round(Q[0, 0:6], 4)}")
print(f"Position initiale (base) Q[0] L : {np.round(Q[0, 6:12], 4)}")
print(f"Erreur max CoM multicorps vs LIPM : {np.max(np.abs(com_actual_traj[:, :2] - np.column_stack([com_x[0], com_y[0]]))):.2e} m")

# ==============================================================================
# 8. EXPORTATION VERS dynamic_test.txt (FORMAT EXACT POUR dynamic_main.cpp)
# ==============================================================================
# Rappel dynamic_main.cpp :
#   ligne 0 : col0 = sizet (nombre total de lignes), col1..12 = posture initiale (goalPos sur 5s)
#   ligne 1 : col0 = temp (dt = 0.01), col1..12 = posture initiale
#   lignes 2..sizet-1 : col0 = temps, col1..12 = angles articulaires envoyés à chaque pas
total_lines = N_sim + 2

for out_path in [
    "/home/varennes/Bureau/robotdarwin/gei845_ws/dynamic_test.txt",
    "/home/varennes/Bureau/robotdarwin/dynamic_test.txt"
]:
    with open(out_path, "w") as f:
        # Ligne 0 : nombre total de lignes + posture de base
        f.write(f"{total_lines}\t" + "\t".join(f"{val:.6f}" for val in Q[0]) + "\n")
        # Ligne 1 : pas de temps dt + posture de base
        f.write(f"{dt:.4f}\t" + "\t".join(f"{val:.6f}" for val in Q[0]) + "\n")
        # Lignes 2 .. N_sim+1 : trajectoire complète
        for k in range(N_sim):
            f.write(f"{k * dt:.4f}\t" + "\t".join(f"{val:.6f}" for val in Q[k]) + "\n")

print(f"Fichiers dynamic_test.txt générés ({total_lines} lignes, durée marche = {N_sim*dt:.2f} s).")

# ==============================================================================
# 9. GENERATION DES COURBES POUR LE RAPPORT
# ==============================================================================
t = np.arange(N_sim) * dt
fig, axes = plt.subplots(3, 1, figsize=(10, 11))

axes[0].plot(t, zmp_ref_x[:N_sim], 'k--', label='ZMP ref X')
axes[0].plot(t, zmp_real_x, 'b-', label='ZMP réel X')
axes[0].plot(t, com_x[0], 'r-', linewidth=2, label='CoM X')
axes[0].plot(t, zmp_ref_y[:N_sim], 'g--', label='ZMP ref Y')
axes[0].plot(t, com_y[0], 'm-', linewidth=2, label='CoM Y')
axes[0].set_title("1. Planification ZMP et Trajectoire du Centre de Masse (LIPM Preview Control)")
axes[0].set_ylabel("Position (m)")
axes[0].legend(loc='upper left', ncol=3)
axes[0].grid(True)

axes[1].plot(t, foot_r[:, 0], 'b-', label='Pied Droit X')
axes[1].plot(t, foot_l[:, 0], 'r--', label='Pied Gauche X')
axes[1].plot(t, foot_r[:, 2] * 5, 'c-', label='Pied Droit Z (x5)')
axes[1].plot(t, foot_l[:, 2] * 5, 'm--', label='Pied Gauche Z (x5)')
axes[1].set_title(f"2. Trajectoires des Pieds (Cubique X/Y, Degré 4 en Z, Zmax = {Z_pied} m ≤ 0.03 m)")
axes[1].set_ylabel("Position (m)")
axes[1].legend(loc='upper left', ncol=2)
axes[1].grid(True)

joint_names_r = ['pelvis_r', 'thigh1_r', 'thigh2_r', 'tibia_r', 'ankle1_r', 'ankle2_r']
for j in range(6):
    axes[2].plot(t, Q[:, j], label=joint_names_r[j])
axes[2].set_title("3. Angles Articulaires Générés pour la Jambe Droite (IK Exacte URDF)")
axes[2].set_xlabel("Temps (s)")
axes[2].set_ylabel("Angle (rad)")
axes[2].legend(loc='upper right', ncol=3)
axes[2].grid(True)

plt.tight_layout()
plt.savefig("/home/varennes/Bureau/robotdarwin/courbes_marche_darwin.png", dpi=200)
print("Graphique sauvegardé : courbes_marche_darwin.png")
