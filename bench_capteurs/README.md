# Quad_nav · Tester les capteurs en 5 étapes

Ouvre deux terminaux SSH sur le Pi. **A mesure, B lance les capteurs.** Garde A ouvert jusqu’au rapport.

**Avant de commencer** — Servomoteurs hors tension, liaison ROS avec l’Arduino arrêtée, anciens pilotes et pages vidéo fermés. Si une commande échoue, arrête-toi à cette étape.

## 1. Mettre à jour le Pi · A

```bash
cd ~/Quad_nav && git pull --ff-only origin main
```

Une fois la mise à jour réussie, compile les deux paquets ROS.

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
cd ~/Quad_nav/ros2_ws && colcon build --symlink-install --packages-up-to quadruped_behaviors
```

## 2. Vérifier le logiciel · A

```bash
cd ~/Quad_nav
bash bench_capteurs/verifier.sh logiciel
python3 -c 'import matplotlib, yaml'
grep serial_port ros2_ws/src/quadruped_control/config/robot.yaml
```

Vérifie les `OK` et compare les ports USB détectés aux deux dernières lignes (Arduino puis LiDAR). Si les ports diffèrent, corrige [robot.yaml](../ros2_ws/src/quadruped_control/config/robot.yaml), recompile et revérifie.

## 3. Tester la caméra et l’obstacle · A

Dégage l’avant du LiDAR et laisse un objet visible à la caméra.

```bash
bash bench_capteurs/verifier.sh capteurs
```

Confirme le port du LiDAR. Le script mesure les fréquences et teste la détection. **À sa demande**, place l’obstacle à la distance indiquée et valide sous 40 s. Vérifie que ROS affiche « start » puis « stand ». Retire l’obstacle à la fin du script.

## 4. Mesurer les 7 configurations · A et B

**Dans A puis dans B**, copie le même bloc.

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/local_setup.bash
source ~/Quad_nav/ros2_ws/install/local_setup.bash
cd ~/Quad_nav/bench_capteurs
```

**Dans A seulement**, lance les essais 1 à 3 (caméra, LiDAR, puis les deux).

```bash
RUN="mesures/$(date +%Y%m%d_%H%M%S)"
python3 mesure.py camera lidar lidar_camera --seconds 30 --warmup 10 --repeat 1 --out "$RUN"
```

**À chaque essai, répète ces trois gestes.**

1. Dans **B**, arrête le lancement précédent avec **Ctrl+C** s’il y en a un.
2. Copie la ligne `ros2 launch ...` affichée par **A** et exécute-la dans **B**.
3. Quand les pilotes sont prêts, appuie sur **Entrée dans A**. Garde la scène fixe.

Le banc attend 10 s, mesure 30 s et sauvegarde tout seul. Après le troisième essai, arrête B avec **Ctrl+C**.

**Pause avant l’IMU.** L’Arduino peut redresser le robot au démarrage. Continue uniquement sur un banc stabilisé, avec une mise en service supervisée. Sinon passe à l’étape 5 avec les trois premiers essais.

**Dans A**, lance les essais 4 à 7 (IMU seule, avec LiDAR, avec caméra, puis les trois ensemble).

```bash
python3 mesure.py imu imu_lidar imu_camera ensemble --seconds 30 --warmup 10 --repeat 1 --out "$RUN"
```

Répète les trois gestes à chaque essai. Garde le robot immobile. À la fin, arrête B avec **Ctrl+C**. Les sept essais prennent 4 min 40 hors manipulations.

## 5. Lire les résultats · A

```bash
python3 bilan.py "$RUN" --out "$RUN/rapport"
cat "$RUN/rapport/synthese.csv"
realpath "$RUN/rapport"
```

Dans le dossier affiché sur le Pi, ouvre **comparaison.png**. Dans **synthese.csv**, vérifie que « valides » égale « essais », puis compare la fréquence (mediane_hz) et la plus longue interruption (pire_silence_ms) par capteur.

**[Suite facultative · répétitions, web, vision et limites caméra](ESSAIS_AVANCES.md)** · [Dépannage](../DIAGNOSTICS_AVANCES.md)
