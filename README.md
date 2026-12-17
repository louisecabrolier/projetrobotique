# Mini-Projet GEI 845 — Marche dynamique du robot Darwin-OP

**Cours :** GEI 845 — Robotique humanoïde (Université de Sherbrooke, Automne 2026)  
**Auteurs :**
- CABROLIER Louise (`26 088 368`)
- MARTINEAU Sasha (`26 126 594`)
- AMADOU Mariama (`25 018 695`)

---

## Présentation du projet

Conception, simulation et validation expérimentale d'un générateur de marche bipède dynamiquement stable en ligne droite pour le robot humanoïde **ROBOTIS DARwIn-OP** sous **ROS 2 Jazzy** et **Gazebo Harmonic**.

La chaîne implémentée dans `v3/` repose sur :
1. **Modélisation URDF exacte** (`darwin.urdf`) avec compensation du CoM multicorps et centrage du ZMP sous la semelle réelle (`±0,047 m`).
2. **Contrôle prédictif du pendule inversé linéaire (LIPM Preview Control)** sur un horizon de `1,6 s` (`N_L = 160`, `dt = 0,01 s`).
3. **Interpolation polynomiale des pieds en vol** (cubique en `X/Y`, degré 4 en `Z` avec `Z_pied = 0,016 m ≤ 0,03 m`).
4. **Cinématique inverse analytique 6-DDL** par jambe et export vers `dynamic_test.txt` (`767` lignes à `100 Hz`).
5. **Supervision ROS 2 C++** (`jointSubscriber` sur `/joint_states`) et comparaison consigne / Gazebo / robot réel.

---

## Livrables principaux

- **Rapport PDF :** [`v3/rapport_final.pdf`](v3/rapport_final.pdf)
- **Vidéo de simulation Gazebo :** [`v3/marche_darwin_simulation.mp4`](v3/marche_darwin_simulation.mp4)

### Résultats principaux (`v3`)

| Environnement | Comportement | RMSE global (12 DDL) |
| :--- | :--- | :--- |
| **Simulation Gazebo Harmonic** | `6` pas en ligne droite (`+14,8 cm`), `0,0°` de dérive | **`0,0203 rad` (`1,17°`)** |
| **Robot réel Darwin-OP** (`robot_state 5.txt`) | `1–2` pas effectifs puis dérive en lacet à gauche | **`0,0284 rad` (`1,63°`)** *(recalé `α = 1,094`)* |

---

## Structure du dépôt (`v3/`)

```text
v3/
├── rapport_final.pdf                # Rapport final du mini-projet
├── marche_darwin_simulation.mp4     # Vidéo de la marche sous Gazebo Harmonic
├── generate_walk_final.py           # Générateur de marche (LIPM Preview Control + IK -> dynamic_test.txt)
├── compare_trajectories.py          # Comparaison consigne vs Gazebo vs réel
├── analyze_real_v3.py               # Analyse quantitative et diagnostics de l'essai réel
├── dynamic_test.txt                 # Trajectoire articulaire générée (767 lignes à 100 Hz)
├── robot_state.txt                  # Mesures Gazebo (/joint_states)
├── robot_state 5.txt                # Mesures sur le robot réel Darwin-OP
├── courbes_marche_darwin.png        # Trajectoires ZMP/CoM, pieds et angles articulaires
├── comparaison_consigne_mesure.png  # Superposition des 12 articulations (consigne / Gazebo / réel)
├── figures_rapport1/                # Figures de comparaison et diagnostics expérimentaux
└── gei845_ws/src/                   # Espace de travail ROS 2 Jazzy
    ├── darwin_control/              # Contrôleurs, dynamic_walk et nœud C++ jointSubscriber
    ├── darwin_description/          # Modèle URDF et maillages 3D du Darwin-OP
    └── darwin_gazebo/               # Lancement Gazebo Harmonic
```

---

## Exécution rapide (Ubuntu 24.04 / ROS 2 Jazzy)

### 1. Générer la trajectoire (`dynamic_test.txt`)
```bash
pip install numpy scipy matplotlib
python3 v3/generate_walk_final.py
```

### 2. Compiler l'espace de travail ROS 2
```bash
source /opt/ros/jazzy/setup.bash
cd v3/gei845_ws
colcon build --symlink-install
source install/setup.bash
```

### 3. Lancer Gazebo et les nœuds ROS 2 (3 terminaux)
```bash
# Terminal 1 : Gazebo Harmonic (cliquer rapidement sur Play si la simulation démarre en pause)
cd v3/gei845_ws && source install/setup.bash
ros2 launch darwin_gazebo darwin_gazebo.launch.xml

# Terminal 2 : Enregistrement des états articulaires (/joint_states -> robot_state.txt)
cd v3/gei845_ws && source install/setup.bash
ros2 run darwin_control jointSubscriber

# Terminal 3 : Exécution de la marche dynamique
cd v3/gei845_ws && source install/setup.bash
ros2 run darwin_control dynamic_walk
```

### 4. Générer les courbes d'analyse
```bash
python3 v3/compare_trajectories.py
python3 v3/analyze_real_v3.py
```
