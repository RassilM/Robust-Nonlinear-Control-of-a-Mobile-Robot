# Guide d'utilisation de la simulation

Commandes pour lancer la simulation du TurtleBot3 (ROS 2 Jazzy + Gazebo), ajouter du bruit et des perturbations, et
analyser les résultats. Pour les explications détaillées, voir [`documentation/05_simulation.md`](documentation/05_simulation.md).

---

## 1. Installation (une seule fois)

```bash
# Modèles Gazebo du TurtleBot3
sudo apt install ros-jazzy-turtlebot3-gazebo

# Lien du paquet dans le workspace (évite les espaces du chemin du projet)
mkdir -p ~/ros2_ws/src
ln -s "/home/rassi-m/Robust Nonlinear Control of a Mobile Robot/src/tb3_robust_control" ~/ros2_ws/src/tb3_robust_control

# Compilation
cd ~/ros2_ws
colcon build --packages-select tb3_robust_control --symlink-install
```

**Recompiler** seulement si un fichier est **ajouté ou renommé** dans le paquet. Les modifications de fichiers existants
(code Python, YAML, monde) sont prises en compte directement grâce à `--symlink-install`.

---

## 2. Dans chaque nouveau terminal

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

---

## 3. Lancer l'environnement

```bash
ros2 launch tb3_robust_control simulation.launch.py
```

Ce que ça lance : la chambre dans Gazebo, le robot dans la zone de 2 × 2 m, RViz, la loi de Rehman (INH-SMC) sur un
huit pendant 180 s, sans perturbation. Gazebo met environ 20 s à charger, puis la caméra se place toute seule.

Dans RViz : **jaune** = zone du robot, **vert** = référence, **bleu** = trajectoire réelle, **orange** = trajectoire
mesurée (ce que voit le contrôleur).

### Variantes utiles

```bash
# Autre trajectoire : figure8 (défaut) | circle | lissajous
ros2 launch tb3_robust_control simulation.launch.py trajectory:=circle

# Autre loi de commande : inh_smc (défaut, Rehman 2025) | fbsmc | kanayama
ros2 launch tb3_robust_control simulation.launch.py controller:=kanayama

# Autre durée (en secondes)
ros2 launch tb3_robust_control simulation.launch.py duration:=75.0

# Monde vide au lieu de la chambre
ros2 launch tb3_robust_control simulation.launch.py world:=empty

# Sans la fenêtre Gazebo (plus léger, RViz suffit pour suivre le robot)
ros2 launch tb3_robust_control simulation.launch.py gui:=false

# Tout sans interface graphique, arrêt automatique à la fin (pour enchaîner des essais)
ros2 launch tb3_robust_control simulation.launch.py gui:=false rviz:=false auto_shutdown:=true
```

Les arguments se combinent :

```bash
ros2 launch tb3_robust_control simulation.launch.py controller:=fbsmc trajectory:=lissajous duration:=140.0
```

Liste complète des arguments :

```bash
ros2 launch tb3_robust_control simulation.launch.py --show-args
```

### Arrêter

**Ctrl+C** dans le terminal. L'essai en cours est quand même sauvegardé (« partial run saved »).

---

## 4. Ajouter du bruit et des perturbations

### 4.1 Scénarios prêts à l'emploi

```bash
ros2 launch tb3_robust_control simulation.launch.py scenario:=sensor_noise
```

| `scenario:=` | Ce qui est ajouté |
|---|---|
| `nominal` | rien (défaut) |
| `sensor_noise` | bruit de mesure : 5 mm sur la position, 0,01 rad sur le cap, bruit sur les vitesses |
| `model_mismatch` | erreur de modèle : le robot exécute 95 % de v et 110 % de ω |
| `actuator_disturbance` | perturbations sinusoïdales sur v et ω, échelon sur ω entre 60 et 70 s, retard de 50 ms, retard du 1er ordre de 0,15 s |
| `wind_gust` | poussée latérale de 20 N pendant 2 s à t = 70 s |
| `combined` | tout à la fois, à des niveaux modérés |

Le terminal affiche les perturbations actives au démarrage (`Active disturbances: ...`).

### 4.2 Créer son propre scénario

1. Créer un fichier YAML, par exemple `~/mon_test.yaml`, en ne gardant que les lignes utiles :

```yaml
disturbance_injector:
  ros__parameters:
    seed: 42                        # graine du bruit (même graine = même bruit)

    # --- Actionneur : ce que le robot exécute vraiment ---
    actuator.gain_v: 0.90           # le robot n'exécute que 90 % de v (erreur de modèle)
    actuator.gain_w: 1.00           # facteur sur ω
    actuator.bias_v: 0.0            # biais constant sur v [m/s]
    actuator.bias_w: 0.0            # biais constant sur ω [rad/s]
    actuator.sine_amp_v: 0.02       # sinus sur v [m/s]
    actuator.sine_amp_w: 0.20       # sinus sur ω [rad/s]
    actuator.sine_freq: 0.05        # fréquence des sinus [Hz]
    actuator.step_v: 0.0            # échelon sur v [m/s]
    actuator.step_w: 0.30           # échelon sur ω [rad/s]
    actuator.step_start: 30.0       # début de l'échelon [s]
    actuator.step_duration: 5.0     # durée de l'échelon [s]
    actuator.noise_std_v: 0.005     # bruit gaussien sur v [m/s]
    actuator.noise_std_w: 0.05      # bruit gaussien sur ω [rad/s]
    actuator.delay: 0.05            # retard pur [s]
    actuator.lag_tau: 0.15          # constante de temps du moteur [s]

    # --- Capteur : ce que voit le contrôleur ---
    sensor.pos_noise_std: 0.005     # bruit sur x et y [m]
    sensor.yaw_noise_std: 0.01      # bruit sur le cap [rad]
    sensor.vel_noise_std: 0.005     # bruit sur v mesurée [m/s]
    sensor.yaw_rate_noise_std: 0.02 # bruit sur ω mesurée [rad/s]
    sensor.pos_bias_x: 0.0          # biais de position [m]
    sensor.pos_bias_y: 0.0
    sensor.yaw_drift_rate: 0.0      # dérive du cap [rad/s]

    # --- Force externe appliquée par Gazebo (poussée, rafale) ---
    wind.enabled: true
    wind.start: 40.0                # début [s]
    wind.duration: 2.0              # durée [s]
    wind.force_x: 0.0               # force en x [N] (repère du monde)
    wind.force_y: 15.0              # force en y [N]
```

2. Lancer avec le **chemin du fichier** (il doit finir par `.yaml`) :

```bash
ros2 launch tb3_robust_control simulation.launch.py scenario:=$HOME/mon_test.yaml
```

Les temps sont comptés depuis le **début du suivi**. Tout paramètre absent du fichier reste désactivé.

> **Force externe** : en dessous d'environ 7 N, les roues retiennent le robot et rien ne se passe. Repères mesurés :
> 10 N → environ 3 cm d'écart, 15 N → 5 cm, 20 N → 15 à 50 cm selon l'endroit de la trajectoire.

### 4.3 Perturbations « physiques » par arguments de lancement

```bash
# Sol glissant (frottement des roues, défaut 1.0)
ros2 launch tb3_robust_control simulation.launch.py wheel_friction:=0.3

# Le contrôleur utilise l'odométrie des roues, qui dérive (au lieu de la pose vraie)
ros2 launch tb3_robust_control simulation.launch.py feedback:=odom

# Erreur initiale : le robot démarre décalé de 0,3 m en x, -0,2 m en y et 0,5 rad en cap
ros2 launch tb3_robust_control simulation.launch.py x0:=0.3 y0:=-0.2 yaw0:=0.5

# Saturation comme dans l'article (v et ω limités séparément)
ros2 launch tb3_robust_control simulation.launch.py saturation:=box
```

### 4.4 Tout combiner

```bash
ros2 launch tb3_robust_control simulation.launch.py \
    controller:=inh_smc trajectory:=figure8 scenario:=combined \
    wheel_friction:=0.5 x0:=0.2 yaw0:=0.3
```

---

## 5. Voir et comparer les résultats

À la fin de chaque essai, les métriques s'affichent dans le terminal et l'essai est sauvegardé dans `~/rnc_results/`
(un `.csv` avec toutes les mesures et un `.json` avec les métriques).

```bash
# Lister les essais
ls ~/rnc_results/

# Tracer un essai (trajectoire, erreurs en x et y, commandes)
ros2 run tb3_robust_control plot_results ~/rnc_results/<essai>.csv

# Comparer plusieurs essais sur la même figure
ros2 run tb3_robust_control plot_results ~/rnc_results/*figure8_nominal.csv ~/rnc_results/*figure8_wind_gust.csv

# Enregistrer la figure au lieu de l'afficher
ros2 run tb3_robust_control plot_results ~/rnc_results/<essai>.csv --save figure.png --no-show
```

Métriques : `IAE_x`, `IAE_y` (intégrale de |erreur|), `ISE_x`, `ISE_y` (intégrale de l'erreur²), `RMSE` et `max_error`
(erreur de position), `P_avg` (effort de commande moyen, v² + ω²).

Pendant un essai, l'erreur est publiée en direct :

```bash
ros2 topic echo /tracking/error      # x, y = erreur de position [m], z = erreur de cap [rad]
```

---

## 6. Campagne d'essais automatique

Lance chaque combinaison (loi × scénario) sans interface, l'une après l'autre, puis affiche un tableau récapitulatif.
Les essais tournent en temps réel : comptez la durée de l'essai plus environ 15 s par combinaison.

```bash
ros2 run tb3_robust_control run_experiments \
    --controllers inh_smc fbsmc kanayama \
    --scenarios nominal sensor_noise model_mismatch actuator_disturbance wind_gust combined \
    --trajectory figure8 --duration 75
```

Les résultats sont dans `~/rnc_results/batch_<date>/` (`summary.csv` + un CSV par essai). Pour les comparer :

```bash
ros2 run tb3_robust_control plot_results ~/rnc_results/batch_<date>/*_combined.csv
```

Un scénario personnalisé s'utilise aussi en lot : `--scenarios $HOME/mon_test.yaml`.

---

## 7. Modifier les réglages

| Quoi | Fichier |
|---|---|
| Gains des lois de commande, fréquence, saturation | `src/tb3_robust_control/config/controllers.yaml` (section `gains`) |
| Taille et période des trajectoires | `src/tb3_robust_control/config/controllers.yaml` (section `trajectory_params`) |
| Scénarios de perturbation | `src/tb3_robust_control/config/scenarios/*.yaml` |
| Chambre et meubles | `src/tb3_robust_control/worlds/room.sdf` |

Par exemple, pour réduire le broutement de la commande de l'INH-SMC, mettre `boundary_layer: 0.005` dans la section
`gains.inh_smc` de `controllers.yaml`.

Pas besoin de recompiler pour modifier ces fichiers ; il faut recompiler seulement après avoir **ajouté** un nouveau
scénario dans `config/scenarios/` (ou bien le passer par son chemin, comme au § 4.2).

---

## 8. Dépannage

| Problème | Solution |
|---|---|
| `world 'room' not found` ou erreur `can't copy ... doesn't exist` à la compilation | Recompiler proprement : `cd ~/ros2_ws && rm -rf build/tb3_robust_control install/tb3_robust_control && colcon build --packages-select tb3_robust_control --symlink-install` |
| Le robot ne bouge pas, ou des topics semblent mélangés | Un ancien Gazebo tourne encore : `pgrep -a gz`, puis `pkill -f "gz sim"` |
| Simulation lente (le facteur temps réel affiché en bas à droite de Gazebo est très inférieur à 100 %) | Vérifier que la carte NVIDIA est utilisée (`nvidia_gpu:=true`), ou lancer avec `gui:=false` |
| `gz topic -l` ne voit pas les topics de la simulation | Ajouter `GZ_IP=127.0.0.1` : `GZ_IP=127.0.0.1 gz topic -l` |
| `turtlebot3_gazebo` introuvable | `sudo apt install ros-jazzy-turtlebot3-gazebo`, puis refaire le § 2 |
