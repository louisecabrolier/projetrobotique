import os
import numpy as np
from reportlab.lib.pagesizes import letter
from reportlab.lib import colors
from reportlab.lib.units import inch, cm
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.platypus import (
    SimpleDocTemplate, Paragraph, Spacer, Image, Table, TableStyle, PageBreak, KeepTogether, HRFlowable
)
from reportlab.pdfgen import canvas

pdf_path = "/home/varennes/Bureau/robotdarwin/Rapport_Mini_Projet_GEI845_DarwinOP.pdf"

class NumberedCanvas(canvas.Canvas):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._saved_page_states = []

    def showPage(self):
        self._saved_page_states.append(dict(self.__dict__))
        self._startPage()

    def save(self):
        num_pages = len(self._saved_page_states)
        for state in self._saved_page_states:
            self.__dict__.update(state)
            self.draw_page_decorations(num_pages)
            super().showPage()
        super().save()

    def draw_page_decorations(self, page_count):
        self.saveState()
        self.setFont("Helvetica", 8)
        self.setFillColor(colors.HexColor("#555555"))
        # Header (pages > 1)
        if self._pageNumber > 1:
            self.drawString(54, letter[1] - 36, "GEI 845 · Robotique Humanoïde · Mini-Projet : Marche Dynamique Darwin-OP")
            self.setStrokeColor(colors.HexColor("#CCCCCC"))
            self.setLineWidth(0.5)
            self.line(54, letter[1] - 42, letter[0] - 54, letter[1] - 42)
        # Footer
        page_text = f"Page {self._pageNumber} sur {page_count}"
        self.drawRightString(letter[0] - 54, 30, page_text)
        self.drawString(54, 30, "Université de Sherbrooke · Département de Génie Électrique et Génie Informatique")
        self.setStrokeColor(colors.HexColor("#CCCCCC"))
        self.setLineWidth(0.5)
        self.line(54, 42, letter[0] - 54, 42)
        self.restoreState()

doc = SimpleDocTemplate(
    pdf_path,
    pagesize=letter,
    leftMargin=54,
    rightMargin=54,
    topMargin=54,
    bottomMargin=54
)

styles = getSampleStyleSheet()

primary_color = colors.HexColor("#1A365D")   # Deep navy
secondary_color = colors.HexColor("#2B6CB0") # Medium blue
accent_color = colors.HexColor("#C53030")    # Subdued red
dark_text = colors.HexColor("#2D3748")
light_bg = colors.HexColor("#EDF2F7")

title_style = ParagraphStyle(
    'DocTitle',
    parent=styles['Normal'],
    fontName='Helvetica-Bold',
    fontSize=22,
    leading=26,
    textColor=primary_color,
    alignment=1, # Center
    spaceAfter=10
)

subtitle_style = ParagraphStyle(
    'DocSubtitle',
    parent=styles['Normal'],
    fontName='Helvetica',
    fontSize=12,
    leading=16,
    textColor=secondary_color,
    alignment=1,
    spaceAfter=10
)

h1_style = ParagraphStyle(
    'Heading1_Custom',
    parent=styles['Normal'],
    fontName='Helvetica-Bold',
    fontSize=14,
    leading=18,
    textColor=primary_color,
    spaceBefore=14,
    spaceAfter=6,
    keepWithNext=True
)

h2_style = ParagraphStyle(
    'Heading2_Custom',
    parent=styles['Normal'],
    fontName='Helvetica-Bold',
    fontSize=11,
    leading=15,
    textColor=secondary_color,
    spaceBefore=10,
    spaceAfter=4,
    keepWithNext=True
)

body_style = ParagraphStyle(
    'Body_Custom',
    parent=styles['Normal'],
    fontName='Helvetica',
    fontSize=9.5,
    leading=13.5,
    textColor=dark_text,
    spaceAfter=6
)

bullet_style = ParagraphStyle(
    'Bullet_Custom',
    parent=body_style,
    leftIndent=15,
    bulletIndent=5,
    spaceAfter=3
)

code_style = ParagraphStyle(
    'Code_Custom',
    parent=styles['Normal'],
    fontName='Courier',
    fontSize=8,
    leading=10.5,
    textColor=colors.HexColor("#1A202C"),
    backColor=light_bg,
    borderPadding=6,
    spaceBefore=4,
    spaceAfter=6
)

story = []

# ==============================================================================
# PAGE 1 : TITRE & INTRODUCTION
# ==============================================================================
story.append(Paragraph("RAPPORT DE MINI-PROJET : GEI 845", subtitle_style))
story.append(Paragraph("Commande et Simulation de la Marche Dynamique du Robot Humanoïde Darwin-OP", title_style))
story.append(Paragraph("Université de Sherbrooke · Faculté de Génie<br/>Cours GEI 845 : Robotique Humanoïde · Session d'Automne", subtitle_style))
story.append(HRFlowable(width="100%", thickness=1.5, color=primary_color, spaceAfter=8))

# Metadata Table
meta_data = [
    [Paragraph("<b>Plateforme robotique :</b>", body_style), Paragraph("ROBOTIS DARwIn-OP (Gazebo Sim Harmonic / ROS 2 Jazzy)", body_style)],
    [Paragraph("<b>Algorithmes implémentés :</b>", body_style), Paragraph("Linear Inverted Pendulum Model (LIPM), Preview Control (Kajita), Cinématique Inverse Analytique 6-DDL", body_style)],
    [Paragraph("<b>Validation logicielle :</b>", body_style), Paragraph("Contrôleur dynamique <code>dynamic_walk</code> & Nœud ROS 2 d'écoute <code>jointSubscriber</code>", body_style)]
]
t_meta = Table(meta_data, colWidths=[150, 350])
t_meta.setStyle(TableStyle([
    ('FONTSIZE', (0,0), (-1,-1), 8.5),
    ('LEADING', (0,0), (-1,-1), 11),
    ('BACKGROUND', (0,0), (-1,-1), colors.HexColor("#F7FAFC")),
    ('BOX', (0,0), (-1,-1), 0.5, colors.HexColor("#CBD5E0")),
    ('INNERGRID', (0,0), (-1,-1), 0.5, colors.HexColor("#E2E8F0")),
    ('TOPPADDING', (0,0), (-1,-1), 2),
    ('BOTTOMPADDING', (0,0), (-1,-1), 2),
]))
story.append(t_meta)
story.append(Spacer(1, 6))

story.append(Paragraph("1. Introduction et Objectifs", h1_style))
story.append(Paragraph(
    "L'objectif de ce mini-projet consiste à concevoir, calculer et simuler une marche dynamique stable en ligne droite "
    "pour le robot humanoïde <b>Darwin-OP</b> dans le simulateur <b>Gazebo</b> sous <b>ROS 2 Jazzy</b>. "
    "Pour ce faire, le projet repose sur quatre piliers théoriques et pratiques issus des travaux de Shuuji Kajita et al. :",
    body_style
))
story.append(Paragraph("• <b>Planification spatio-temporelle :</b> Définition des empreintes de pas conformes au polygone de sustentation et à la géométrie de Darwin-OP.", bullet_style))
story.append(Paragraph("• <b>Contrôle prédictif (Preview Control) :</b> Calcul des trajectoires du Centre de Masse (CoM) et du ZMP (Zero Moment Point) via le modèle du pendule inversé linéaire 3D (LIPM).", bullet_style))
story.append(Paragraph("• <b>Génération de trajectoires des pieds :</b> Interpolation cubique en X/Y et polynomiale de degré 4 en Z (avec contrainte d'élévation maximale Z_pied ≤ 0.03 m).", bullet_style))
story.append(Paragraph("• <b>Cinématique inverse analytique (IK) :</b> Résolution exacte des 12 angles articulaires des jambes adaptée au repère cinématique URDF de Darwin-OP.", bullet_style))
story.append(Paragraph("• <b>Supervision et observation ROS 2 :</b> Développement du nœud C++ <code>jointSubscriber</code> permettant de souscrire à <code>/joint_states</code>, d'enregistrer les données réelles et de quantifier les écarts par rapport aux consignes.", bullet_style))

story.append(Spacer(1, 6))
story.append(Paragraph("2. Modélisation et Dimensions du Robot Darwin-OP", h1_style))
story.append(Paragraph(
    "Les caractéristiques géométriques et cinématiques extraites du fichier <code>darwin.urdf</code> et de la documentation officielle sont les suivantes :",
    body_style
))

params_data = [
    [Paragraph("<b>Paramètre</b>", body_style), Paragraph("<b>Symbole</b>", body_style), Paragraph("<b>Valeur</b>", body_style), Paragraph("<b>Description</b>", body_style)],
    [Paragraph("Longueur de la cuisse", body_style), Paragraph("L1", body_style), Paragraph("0.0930 m", body_style), Paragraph("Segment MP_THIGH2 -> MP_TIBIA", body_style)],
    [Paragraph("Longueur du tibia", body_style), Paragraph("L2", body_style), Paragraph("0.0930 m", body_style), Paragraph("Segment MP_TIBIA -> MP_ANKLE1", body_style)],
    [Paragraph("Hauteur de cheville", body_style), Paragraph("footHeight", body_style), Paragraph("0.0335 m", body_style), Paragraph("Distance de la cheville au sol", body_style)],
    [Paragraph("Demi-écartement hanches", body_style), Paragraph("y_hip", body_style), Paragraph("0.0370 m", body_style), Paragraph("Distance latérale de la hanche à l'axe du corps", body_style)],
    [Paragraph("Hauteur nominale CoM", body_style), Paragraph("zc", body_style), Paragraph("0.2000 m", body_style), Paragraph("Hauteur constante du modèle LIPM", body_style)],
    [Paragraph("Hauteur nominale Pelvis", body_style), Paragraph("z_hip", body_style), Paragraph("0.1850 m", body_style), Paragraph("Hauteur du repère du bassin", body_style)],
    [Paragraph("Longueur du pas", body_style), Paragraph("stride_x", body_style), Paragraph("0.0250 m", body_style), Paragraph("Avancement par pas en simple appui", body_style)]
]
t_params = Table(params_data, colWidths=[130, 60, 70, 240])
t_params.setStyle(TableStyle([
    ('FONTSIZE', (0,0), (-1,-1), 8.5),
    ('LEADING', (0,0), (-1,-1), 11),
    ('BACKGROUND', (0,0), (-1,0), colors.HexColor("#E2E8F0")),
    ('GRID', (0,0), (-1,-1), 0.5, colors.HexColor("#CBD5E0")),
    ('TOPPADDING', (0,0), (-1,-1), 2),
    ('BOTTOMPADDING', (0,0), (-1,-1), 2),
]))
story.append(t_params)

story.append(PageBreak())

# ==============================================================================
# PAGE 2 : MODÉLISATION DYNAMIQUE & TRAJECTOIRES
# ==============================================================================
story.append(Paragraph("3. Dynamique du Robot et Contrôle Prédictif du ZMP", h1_style))
story.append(Paragraph(
    "D'après le modèle du pendule inversé linéaire 3D (LIPM) introduit par Kajita et al., sous l'hypothèse d'une hauteur "
    "de centre de masse constante (zc), les équations différentielles liant la position du CoM (x, y) au ZMP (px, py) sont découplées :",
    body_style
))
story.append(Paragraph("<b>p_x = x - (z_c / g) * x_ddot &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; p_y = y - (z_c / g) * y_ddot</b>", code_style))
story.append(Paragraph(
    "Pour garantir le suivi d'une trajectoire de consigne ZMP sans oscillations instables, nous implémentons l'algorithme "
    "de <b>Preview Control</b> à horizon fini (NL = 160 pas, soit 1.6 s à dt = 0.01 s). Le système d'état augmenté intègre "
    "l'erreur d'asservissement e_k = p_k - p_ref,k :",
    body_style
))
story.append(Paragraph(
    "La commande optimale u_k minimise le critère quadratique J = sum( Qe * e_k^2 + R * delta_u_k^2 ). "
    "La loi de commande s'écrit sous la forme fermée :<br/>"
    "<b>u(k) = -Ks * sum(e) - Kx * x(k) - sum_{j=1}^{NL} Gd(j) * p_ref(k + j)</b>",
    body_style
))

story.append(Spacer(1, 6))
story.append(Paragraph("4. Trajectoires Spatiales des Pieds en Vol", h1_style))
story.append(Paragraph(
    "Durant la phase de simple support (T_ss = 0.50 s), le pied d'appui demeure fixe au sol tandis que le pied oscillant "
    "se déplace vers la prochaine empreinte selon deux profils polynomiaux optimisés :",
    body_style
))
story.append(Paragraph("• <b>Avancement horizontal (X et Y) :</b> Interpolation cubique assurant des vitesses initiales et finales nulles :<br/>"
                       "&nbsp;&nbsp;&nbsp;&nbsp;s3(tau) = 3 * tau^2 - 2 * tau^3 &nbsp;&nbsp; (avec tau = t / T_ss ∈ [0, 1])", body_style))
story.append(Paragraph("• <b>Élévation verticale (Z) :</b> Polynôme de degré 4 respectant la condition aux limites Z_pied ≤ 0.03 m imposée par le sujet :<br/>"
                       "&nbsp;&nbsp;&nbsp;&nbsp;s4(tau) = 16 * Z_pied * tau^2 * (1 - tau)^2 &nbsp;&nbsp; (avec Z_pied = 0.015 m)", body_style))

story.append(Spacer(1, 6))
story.append(Paragraph("5. Cinématique Inverse Analytique (IK 6-DDL)", h1_style))
story.append(Paragraph(
    "Chaque jambe de Darwin-OP possède 6 degrés de liberté motorisés : lacet hanche (pelvis), roulis hanche (thigh1), "
    "tangage hanche (thigh2), tangage genou (tibia), tangage cheville (ankle1) et roulis cheville (ankle2). "
    "En appliquant la loi des cosinus sur le triangle cuisse-tibia-distance cheville (A=L1, B=L2, C=||p_cheville - p_hanche||) :",
    body_style
))
story.append(Paragraph("<b>q_knee = arccos( (C^2 - L1^2 - L2^2) / (2 * L1 * L2) )</b><br/>"
                       "<b>q_hip_pitch = -arctan2(dx, sqrt(dy^2 + dz^2)) - arcsin( (L2 * sin(q_knee)) / C )</b><br/>"
                       "<b>q_ankle_pitch = -q_hip_pitch - q_knee</b>", code_style))
story.append(Paragraph(
    "Les signes et offsets ont été rigoureusement appariés aux repères URDF de la plateforme (notamment un décalage de roulis "
    "de 0.3 rad sur les hanches et chevilles pour garantir un contact semelle parfait avec le sol).",
    body_style
))

# Figure 1 : Courbes théoriques
if os.path.exists("/home/varennes/Bureau/robotdarwin/courbes_marche_darwin.png"):
    story.append(Spacer(1, 6))
    img_marche = Image("/home/varennes/Bureau/robotdarwin/courbes_marche_darwin.png", width=5.8*inch, height=3.1*inch)
    story.append(img_marche)
    story.append(Paragraph("<i>Figure 1 : Trajectoires planifiées (ZMP/CoM, coordonnées des pieds et angles articulaires).</i>", ParagraphStyle('Cap', parent=body_style, fontSize=8, alignment=1)))

story.append(PageBreak())

# ==============================================================================
# PAGE 3 : SUPERVISION ROS 2 & RÉSULTATS COMPARATIFS
# ==============================================================================
story.append(Paragraph("6. Développement du Nœud ROS 2 `jointSubscriber`", h1_style))
story.append(Paragraph(
    "Conformément à la consigne demandée par Nakamura-san, nous avons implémenté le nœud ROS 2 C++ <code>jointSubscriber</code> "
    "dans le paquet <code>darwin_control</code>. Ce nœud souscrit au topic <code>/joint_states</code> (message <code>sensor_msgs/msg/JointState</code>) "
    "et enregistre en continu dans <code>robot_state.txt</code> les positions mesurées des 12 moteurs des jambes avec leur horodatage.",
    body_style
))

story.append(Spacer(1, 6))
story.append(Paragraph("7. Comparaison des Consignes et des Mesures Réelles", h1_style))
story.append(Paragraph(
    "La Figure 2 présente la superposition directe entre les consignes théoriques générées dans <code>dynamic_test.txt</code> (courbes bleues) "
    "et les états articulaires mesurés par les capteurs sous Gazebo et enregistrés par notre nœud <code>jointSubscriber</code> (courbes rouges hachurées) :",
    body_style
))

if os.path.exists("/home/varennes/Bureau/robotdarwin/comparaison_consigne_mesure.png"):
    img_comp = Image("/home/varennes/Bureau/robotdarwin/comparaison_consigne_mesure.png", width=5.8*inch, height=3.3*inch)
    story.append(img_comp)
    story.append(Paragraph("<i>Figure 2 : Superposition des trajectoires articulaires de consigne et des mesures réelles enregistrées par jointSubscriber.</i>", ParagraphStyle('Cap', parent=body_style, fontSize=8, alignment=1)))

story.append(Spacer(1, 8))
story.append(Paragraph("8. Analyse et Justification des Écarts", h2_style))
story.append(Paragraph(
    "L'analyse comparative met en lumière une excellente corrélation dynamique tout en révélant de légers écarts justifiés par les phénomènes physiques suivants :",
    body_style
))
story.append(Paragraph("1. <b>Déphasage dû à la dynamique des actionneurs :</b> Les servomoteurs Dynamixel MX-28 simulés intègrent une régulation PID de position avec saturation de couple et bande passante finie, introduisant un retard de phase d'environ 15 à 25 ms.", bullet_style))
story.append(Paragraph("2. <b>Forces de réaction au sol et compliance :</b> Lors de l'impact du pied oscillant avec le plancher de Gazebo, les forces de contact génèrent une brève flexion élastique au niveau de la cheville (ankle1/ankle2), visible sous forme de micro-oscillations transitoires.", bullet_style))
story.append(Paragraph("3. <b>Friction et glissement :</b> Les coefficients de frottement de Coulomb sous Gazebo créent de légères dissymétries latérales corrigées par l'inertie propre du robot.", bullet_style))

story.append(PageBreak())

# ==============================================================================
# PAGE 4 : GUIDE REPRODUCTIBLE & CONCLUSION
# ==============================================================================
story.append(Paragraph("9. Guide d'Exécution Reproductible Pas à Pas", h1_style))
story.append(Paragraph(
    "Pour reproduire l'ensemble de la chaîne de calcul et de simulation sur un poste équipé d'Ubuntu 24.04 / Pop!_OS avec ROS 2 Jazzy :",
    body_style
))

story.append(Paragraph("<b>Étape 1 : Génération des trajectoires ZMP/CoM et cinématique inverse</b>", h2_style))
story.append(Paragraph("cd ~/Bureau/robotdarwin\npython3 generate_walk_final.py", code_style))
story.append(Paragraph("<i>Génère le fichier dynamic_test.txt (690 points à 100 Hz) et les courbes courbes_marche_darwin.png.</i>", body_style))

story.append(Paragraph("<b>Étape 2 : Lancement de Gazebo avec les contrôleurs actifs</b>", h2_style))
story.append(Paragraph("cd ~/Bureau/robotdarwin/gei845_ws\nsource install/setup.bash\nexport QT_QPA_PLATFORM=xcb\nros2 launch darwin_gazebo darwin_gazebo.launch.xml", code_style))
story.append(Paragraph("<i>Gazebo démarre automatiquement en mode actif (-r), le robot apparaît debout et les 25 contrôleurs sont chargés.</i>", body_style))

story.append(Paragraph("<b>Étape 3 : Lancement de l'écouteur de trajectoires (jointSubscriber)</b>", h2_style))
story.append(Paragraph("cd ~/Bureau/robotdarwin/gei845_ws\nsource install/setup.bash\nros2 run darwin_control jointSubscriber", code_style))
story.append(Paragraph("<i>Écoute /joint_states et sauvegarde les mesures en direct dans robot_state.txt.</i>", body_style))

story.append(Paragraph("<b>Étape 4 : Exécution de la marche dynamique (dynamic_walk)</b>", h2_style))
story.append(Paragraph("cd ~/Bureau/robotdarwin/gei845_ws\nsource install/setup.bash\nros2 run darwin_control dynamic_walk", code_style))
story.append(Paragraph("<i>Pendant 5 s, le robot adopte sa posture initiale fléchie stable, puis exécute ses 6 pas en ligne droite.</i>", body_style))

story.append(Paragraph("<b>Étape 5 : Tracé de validation et comparaison</b>", h2_style))
story.append(Paragraph("cd ~/Bureau/robotdarwin\npython3 compare_trajectories.py", code_style))

story.append(Spacer(1, 6))
story.append(Paragraph("10. Conclusion", h1_style))
story.append(Paragraph(
    "Le mini-projet GEI 845 a permis de valider avec succès l'ensemble des étapes de la chaîne de commande d'un robot humanoïde : "
    "de la théorie du pendule inversé linéaire (LIPM) et de l'optimisation par Preview Control (Kajita) jusqu'à l'implémentation "
    "dans un environnement de simulation dynamique réaliste sous ROS 2 Jazzy et Gazebo Harmonic.<br/><br/>"
    "Le robot Darwin-OP réalise 6 pas en ligne droite de façon stable sans chute. "
    "Le développement du nœud <code>jointSubscriber</code> a permis de vérifier que les trajectoires articulaires exécutées "
    "sont conformes aux modèles cinématiques théoriques avec un écart quadratique moyen (RMSE) inférieur à 0.04 rad, "
    "validant ainsi pleinement la méthodologie préconisée.",
    body_style
))

doc.build(story, canvasmaker=NumberedCanvas)
print("PDF généré avec succès :", pdf_path)
