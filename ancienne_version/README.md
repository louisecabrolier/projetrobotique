# Mini-Projet GEI 845 — Marche Dynamique du Robot Humanoïde Darwin-OP

Implémentation complète d'un générateur de marche bipède dynamiquement stable pour le robot **ROBOTIS DARwIn-OP** sous **ROS 2 Jazzy** et **Gazebo Harmonic** (cours *GEI 845 : Robotique Humanoïde*, Université de Sherbrooke).

Le pipeline repose sur l'approche de **Kajita et al.** (*Introduction to Humanoid Robotics*) :
1. **Planification des empreintes et du ZMP** (*Zero Moment Point*) en ligne droite (6 pas).
2. **Contrôle prédictif du pendule inversé linéaire (LIPM Preview Control)** sur un horizon de `1,6 s` (`N_L = 160`, `dt = 0,01 s`).
3. **Interpolation polynomiale des pieds en vol** : cubique en `(x, y)` et degré 4 en `z` (`Z_pied = 15 mm ≤ 30 mm`).
4. **Cinématique inverse analytique 6-DDL** par jambe adaptée aux repères URDF de `darwin.urdf`.
5. **Exécution & supervision ROS 2** via `dynamic_walk` et le nœud C++ `jointSubscriber` (`/joint_states` → `robot_state.txt`).

---

## Structure du dépôt

```text
.
├── generate_walk_final.py                  # Générateur principal (LIPM + Preview Control + IK -> dynamic_test.txt)
├── compare_trajectories.py                 # Alignement temporel et comparaison consigne vs mesure (/joint_states)
├── dynamic_test.txt                        # Trajectoire articulaire générée (690 points à 100 Hz)
├── robot_state.txt                         # Mesures enregistrées sous Gazebo par jointSubscriber
├── courbes_marche_darwin.png               # Courbes ZMP/CoM, pieds et angles articulaires
├── comparaison_consigne_mesure.png         # Superposition alignée consigne vs mesure (RMSE = 0,0044 rad)
├── marche_darwin_simulation.mp4            # Vidéo de la marche simulée sous Gazebo
├── media/                                  # Vidéos (.mov via Git LFS) et audio (.m4a)
├── Rapport_Mini_Projet_GEI845_DarwinOP.pdf # Rapport complet du mini-projet
├── docs/                                   # Source HTML et figures haute résolution du rapport
└── gei845_ws/src/                          # Espace de travail ROS 2 Jazzy
    ├── darwin_control/                     # Contrôleurs, dynamic_walk et nœud C++ jointSubscriber
    ├── darwin_description/                 # Modèle URDF et maillages 3D du Darwin-OP
    ├── darwin_gazebo/                      # Lancement Gazebo Harmonic
    ├── gz_ros2_control/                    # Pont ros2_control <-> Gazebo
    └── ros2_control_cmake/                 # Utilitaires CMake ros2_control
```

---

## Résultats principaux

| Paramètre / Métrique | Valeur |
| :--- | :--- |
| Longueur / nombre de pas | **6 pas** en ligne droite (`stride_x = 0,025 m`, avancée totale `12,5 cm`) |
| Élévation maximale du pied | **15 mm** (`< 30 mm` imposé par l'énoncé) |
| Fréquence & échantillons | **100 Hz** (`dt = 0,01 s`, **690 points**, `6,89 s`) |
| Suivi articulaire sous Gazebo | **RMSE global = 0,0044 rad** (~0,25°), aligné avec `Δt₀ = 6,76 s` |

![Trajectoires planifiées](courbes_marche_darwin.png)

![Comparaison consignes vs mesures](comparaison_consigne_mesure.png)

---

## Prérequis

- **Ubuntu 24.04 / Pop!_OS** avec **ROS 2 Jazzy** et **Gazebo Harmonic**
- **Python 3** avec `numpy`, `scipy` et `matplotlib` :
  ```bash
  pip install numpy scipy matplotlib
  ```

---

## Guide d'exécution rapide

### 1. Générer les trajectoires (`dynamic_test.txt`)
```bash
python3 generate_walk_final.py
```
Cela crée `dynamic_test.txt` (à la racine et dans `gei845_ws/`) ainsi que `courbes_marche_darwin.png`.

### 2. Compiler le workspace ROS 2
```bash
source /opt/ros/jazzy/setup.bash
cd gei845_ws
colcon build --symlink-install
source install/setup.bash
```

### 3. Lancer Gazebo Harmonic
```bash
cd gei845_ws
source install/setup.bash
ros2 launch darwin_gazebo darwin_gazebo.launch.xml
```
> **Astuce :** si Gazebo démarre en pause, cliquez rapidement sur **Play** (en bas à gauche) dès l'ouverture de la fenêtre pour éviter le timeout d'activation du `controller_manager`.

### 4. Enregistrer `/joint_states` et exécuter la marche (2 autres terminaux)

**Terminal 2 — Enregistrement des mesures :**
```bash
cd gei845_ws && source install/setup.bash
ros2 run darwin_control jointSubscriber
```

**Terminal 3 — Exécution de la marche dynamique :**
```bash
cd gei845_ws && source install/setup.bash
ros2 run darwin_control dynamic_walk
```
*(Le robot met 5 secondes simulées à rejoindre sa posture initiale fléchie, puis exécute les 6 pas.)*

### 5. Comparer consignes et mesures
```bash
python3 compare_trajectories.py
```

---

## Documentation complète

Consultez le rapport détaillé dans [Rapport_Mini_Projet_GEI845_DarwinOP.pdf](Rapport_Mini_Projet_GEI845_DarwinOP.pdf) et la vidéo de démonstration [marche_darwin_simulation.mp4](marche_darwin_simulation.mp4).
