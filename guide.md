# Guide d'utilisation : simulation et robot réel

Commandes pour lancer la simulation du TurtleBot3 (ROS 2 Jazzy + Gazebo), ajouter du bruit et des perturbations,
analyser les résultats, puis passer sur le robot réel (§ 9). Pour les explications détaillées, voir [`documentation/05_simulation.md`](documentation/05_simulation.md).

---

## 1. Installation (une seule fois)

**Prérequis** : Ubuntu 24.04 avec ROS 2 **Jazzy** (version *desktop*, qui inclut RViz). Le paquet ne fonctionne pas
avec ROS 2 Humble ni avec Gazebo Classic.

**Accès au dépôt** : le dépôt GitHub est **privé**. Il faut avoir été invité comme collaborateur **et** avoir accepté
l'invitation, puis s'authentifier avec une **clé SSH** (recommandé) ou un **token classique** avec le droit `repo`.
Le mot de passe du compte GitHub n'est pas accepté, et un token *fine-grained* ne donne en général pas accès au dépôt
privé d'un autre compte personnel (erreur 403).

```bash
# Clé SSH (une fois par machine), puis l'ajouter dans GitHub → Settings → SSH and GPG keys
ssh-keygen -t ed25519 -C "votre_email"
cat ~/.ssh/id_ed25519.pub
ssh -T git@github.com          # doit répondre « Hi <votre compte>! ... »
```

Avec une clé SSH, cloner avec l'adresse `git@github.com:RassilM/Robust-Nonlinear-Control-of-a-Mobile-Robot.git` au lieu
de l'adresse `https://` ci-dessous.

```bash
# Outils et modèles du TurtleBot3
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep ros-jazzy-turtlebot3-gazebo

# Environnement ROS 2 dans ce terminal (obligatoire avant rosdep et colcon)
source /opt/ros/jazzy/setup.bash

# Cloner le dépôt DANS le workspace (chemin sans espaces)
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/RassilM/Robust-Nonlinear-Control-of-a-Mobile-Robot.git

# Installer les dépendances du paquet
cd ~/ros2_ws
sudo rosdep init        # seulement la toute première fois sur la machine (sinon : message « already initialized »)
rosdep update
rosdep install --from-paths src --ignore-src -y

# Compiler
colcon build --packages-select tb3_robust_control --symlink-install
source install/setup.bash

# Vérifier : doit afficher controller_node, disturbance_node, identify_robot, plot_results, run_experiments
ros2 pkg executables tb3_robust_control
```

> Le dépôt est déjà ailleurs sur la machine, par exemple dans un dossier dont le nom contient des espaces ?
> Ne pas le recloner : créer un lien vers **son propre** chemin, puis compiler comme ci-dessus.
> ```bash
> ln -s "<chemin du dépôt>/src/tb3_robust_control" ~/ros2_ws/src/tb3_robust_control
> ```
> Vérifier le lien avec `ls ~/ros2_ws/src/tb3_robust_control/package.xml` : la commande doit afficher le fichier.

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

La vue RViz est inclinée pour montrer le châssis et les roues. Le modèle du robot suit la **pose vraie de Gazebo**,
sur la trajectoire bleue ; le bruit de mesure et l'odométrie des roues ne déplacent pas artificiellement son corps.
La vue de dessus reste disponible dans le panneau **Views**, sous le nom **Top view**.

### Variantes utiles

```bash
# Autre trajectoire : figure8 (défaut) | circle | lissajous
ros2 launch tb3_robust_control simulation.launch.py trajectory:=circle

# Autre loi de commande : inh_smc (défaut, Rehman 2025) | inh_smc_tuned | fbsmc | kanayama
ros2 launch tb3_robust_control simulation.launch.py controller:=kanayama

# Loi de Rehman réglée pour revenir vite sur la trajectoire après une perturbation
# (sans controller:=..., c'est la loi du papier inh_smc, plus lente, qui est utilisée)
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned scenario:=push_lateral
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned scenario:=wind_gust
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned scenario:=wind_constant wheel_friction:=0.3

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

Attendre que le terminal rende la main avant de relancer. Chaque lancement crée une session Gazebo distincte,
et un second lancement sur le même domaine ROS est refusé pour éviter que deux contrôleurs commandent le même robot.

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
| `push_lateral` | poussée de 15 N vers la gauche du robot pendant 1 s, toutes les 20 s à partir de t = 15 s |
| `wind_constant` | force constante de 3 N vers +y du monde à partir de t = 10 s ; utiliser `wheel_friction:=0.3` |
| `wind_turbulent` | force moyenne de 2 N vers +y, fluctuations de 1,5 N sur chaque axe toutes les 0,5 s ; utiliser `wheel_friction:=0.3` |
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
    wind.mode: gust                 # une seule poussée
    wind.frame: world               # direction fixée dans la chambre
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

### 4.4 Tester le vent et les forces externes

Après l'ajout des nouveaux scénarios, recompiler une fois pour les installer :

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select tb3_robust_control --symlink-install
source install/setup.bash
```

Choisir un essai (une commande à la fois ; arrêter avec Ctrl+C avant de lancer le suivant) :

```bash
# Poussée unique de 20 N à 70 s, pendant 2 s, vers +y de la chambre
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_gust duration:=100.0

# Poussées répétées de 15 N vers la gauche du robot : à 15, 35, 55... s, pendant 1 s
ros2 launch tb3_robust_control simulation.launch.py scenario:=push_lateral duration:=75.0

# Vent constant de 3 N à partir de 10 s, sur un sol glissant
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_constant wheel_friction:=0.3 duration:=75.0

# Vent variable : moyenne de 2 N, fluctuations toutes les 0,5 s, sur un sol glissant
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_turbulent wheel_friction:=0.3 duration:=75.0
```

Le vent est représenté par une **force horizontale en newtons** appliquée au robot ; ce modèle ne calcule pas
une vitesse d'air ni une force aérodynamique. Avec le frottement par défaut, une petite force peut être compensée
par l'adhérence des roues. Pour comparer le vent sur sol glissant, lancer aussi un témoin avec
`scenario:=nominal wheel_friction:=0.3`.

Pour voir la force envoyée à Gazebo, ouvrir un second terminal, sourcer ROS et le workspace (§ 2), puis :

```bash
ros2 topic echo /disturbance/wind
ros2 topic echo /tracking/error
```

La force affichée est toujours dans le repère du monde, y compris pour un scénario défini dans le repère du robot.
Elle est supprimée à la fin de sa durée et lorsque le contrôleur cesse d'envoyer des commandes.

**Personnaliser le vent et ajouter du bruit de mesure** :

```bash
cat > ~/mon_vent.yaml <<'YAML'
disturbance_injector:
  ros__parameters:
    seed: 7
    wind.enabled: true
    wind.mode: turbulent
    wind.frame: world
    wind.start: 10.0
    wind.duration: 30.0        # arrêt à t = 40 s ; 0 = jusqu'à la fin
    wind.force_x: 0.0
    wind.force_y: 2.0         # force moyenne [N]
    wind.std: 1.5             # écart-type sur chacun des axes [N]
    wind.update_period: 0.5   # intervalle entre deux tirages [s]
    sensor.pos_noise_std: 0.005
    sensor.yaw_noise_std: 0.01
YAML

ros2 launch tb3_robust_control simulation.launch.py \
    scenario:=$HOME/mon_vent.yaml wheel_friction:=0.3 duration:=75.0
```

| Paramètre | Valeurs / effet |
|---|---|
| `wind.mode` | `gust` : poussée unique ; `gusts` : poussées répétées ; `constant` : force constante ; `turbulent` : moyenne + bruit gaussien |
| `wind.frame` | `world` : direction fixe dans la chambre ; `robot` : x vers l'avant, y vers la gauche du robot |
| `wind.start`, `wind.duration` | début et durée en secondes ; durée 0 signifie jusqu'à la fin pour `constant` et `turbulent` |
| `wind.force_x`, `wind.force_y` | composantes de la force en N ; moyennes en mode `turbulent` |
| `wind.period`, `wind.count` | intervalle entre poussées et nombre de poussées pour `gusts` ; nombre 0 signifie illimité |
| `wind.std`, `wind.update_period` | écart-type en N et intervalle de tirage en secondes pour `turbulent` |

Avec `frame: robot`, la direction d'une poussée (`gust` / `gusts`) est fixée au début de chaque poussée.
Pour `constant` / `turbulent`, elle est réorientée toutes les `wind.update_period` secondes selon le cap réel.
Les autres paramètres de bruit et d'actionneur du § 4.2 peuvent être ajoutés au même fichier YAML.

**Mesures de calibration** dans la chambre, sur le huit pendant 75 s avec `inh_smc` et la pose vraie :

| Essai | Frottement | Erreur RMS | Erreur max |
|---|---|---|---|
| Sans perturbation | 1,0 | 1,4 mm | 12,5 mm |
| Poussées latérales | 1,0 | 4,4 mm | 21,6 mm |
| Sans vent, sol glissant | 0,3 | 8,7 mm | 31,8 mm |
| Vent constant | 0,3 | 2,8 mm | 14,6 mm |
| Vent turbulent | 0,3 | 75,3 mm | 252,3 mm |

Le vent turbulent est le scénario le plus visible de ces essais. Les résultats complets sont dans
`~/rnc_results/wind_validation_20261012/` ; conditions détaillées dans
[`documentation/05_simulation.md` § 8](documentation/05_simulation.md#8-validation-du-vent-dans-la-chambre-2026-10-12).

```bash
ros2 run tb3_robust_control plot_results ~/rnc_results/wind_validation_20261012/mu03/*_figure8_*.csv
```

### 4.5 Tout combiner

```bash
ros2 launch tb3_robust_control simulation.launch.py \
    controller:=inh_smc trajectory:=figure8 scenario:=combined \
    wheel_friction:=0.5 x0:=0.2 yaw0:=0.3
```

### 4.6 Localisation par LiDAR (comme sur le robot réel)

Avec `feedback:=lidar`, le contrôleur n'utilise plus la position exacte de Gazebo mais la **localisation par LiDAR**
du robot réel (§ 9.7) : le LiDAR simulé (LDS-01 : 360 points, 5 Hz, 0,12-3,5 m, bruit 1 cm) est recalé sur les scans
précédents, en partant de l'odométrie. Comme sur le vrai robot, le cap de cette odométrie vient de l'IMU. La position
exacte de Gazebo reste enregistrée (colonnes `*_true`) : le CSV donne à la fois l'erreur de la localisation
(`*_meas` - `*_true`) et la vraie erreur de suivi.

```bash
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned feedback:=lidar
# Comparer les trois sources de position sur une même perturbation
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned scenario:=wind_gust feedback:=ground_truth
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned scenario:=wind_gust feedback:=odom
ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned scenario:=wind_gust feedback:=lidar
```

Résultats (`inh_smc_tuned`, figure en huit ; erreur réelle mesurée par Gazebo) :

| Scénario | Position utilisée | Erreur de cette position | Erreur réelle (RMSE) | Après la perturbation |
|---|---|---|---|---|
| nominal | LiDAR | 6 mm en moyenne | 8 mm | — |
| rafale 20 N (100 s) | exacte (`ground_truth`) | 0 | 58 mm | sous 1 cm en 5,5 s |
| | roues (`odom`) | 45 cm à la fin | 238 mm | **ne revient jamais** (il ne voit pas qu'il a glissé) |
| | LiDAR | 6 mm en moyenne | 56 mm | sous 1 cm en 5,1 s |
| vent constant 5 N, `wheel_friction:=0.3` (75 s) | exacte | 0 | 28 mm | — |
| | roues | 108 mm à la fin | 79 mm | dérive |
| | LiDAR | 7 mm en moyenne | 29 mm | 3 à 14 mm sur les 30 dernières secondes |

Entre deux scans (0,2 s), la position LiDAR est prolongée par l'odométrie, qui ne voit pas le glissement, puis
corrigée par le scan suivant. Ces corrections sont lissées sur 0,5 s (`lidar_smoothing`, § 9.7). Sans ce lissage,
la commande de rotation sautait à chaque scan (trois fois plus agitée), et le suivi sous vent constant était bien
moins bon (88 mm au lieu de 29 mm). En contrepartie, la rafale est corrigée un peu plus tard (5,1 s au lieu de 4,6 s).

> Le LiDAR simulé est calculé par rendu 3D. Sans fenêtre Gazebo (`gui:=false`), ce rendu peut se faire sur le
> processeur : la simulation ralentit si la machine est chargée (navigateur, plusieurs simulations en parallèle).
> Les résultats ne changent pas (tout est cadencé sur l'horloge simulée), seule la durée réelle augmente.

---

## 5. Voir et comparer les résultats

À la fin de chaque essai, les métriques s'affichent dans le terminal et l'essai est sauvegardé dans `~/rnc_results/`
(un `.csv` avec toutes les mesures et un `.json` avec les métriques).

**Ouvrir automatiquement les courbes à la fin de l'essai** :

```bash
ros2 launch tb3_robust_control simulation.launch.py \
    scenario:=push_lateral duration:=75.0 plot:=true
```

La fenêtre s'ouvre à la fin du suivi, sans devoir arrêter Gazebo ni RViz. Un `.png` est aussi sauvegardé à côté
du CSV. Avec `auto_shutdown:=true`, la simulation se ferme et les courbes restent ouvertes. Un essai interrompu
avec Ctrl+C peut également être tracé s'il contient au moins deux mesures.

**Afficher le dernier essai sauvegardé**, depuis un terminal sourcé comme au § 2 :

```bash
ros2 run tb3_robust_control plot_results --latest

# Sauvegarder sans ouvrir de fenêtre (PNG, ou .pdf/.svg)
ros2 run tb3_robust_control plot_results --latest --save ~/rnc_results/dernier_essai.png --no-show
```

`--latest` cherche dans `~/rnc_results/`, y compris les sous-dossiers de campagnes, et ignore les tableaux
`summary.csv`. Pour un autre dossier : `--latest --log-dir /chemin/vers/mes_resultats`.

La figure contient :

| Courbe / tableau | Ce qu'on observe |
|---|---|
| Trajectoire XY | référence, pose vraie et pose mesurée |
| Erreur totale de position | distance du robot à la référence : √(ex² + ey²) |
| Erreurs en x, y et en cap | écarts pose vraie − référence ; le cap est ramené à [−π, π] |
| Vitesses linéaire et angulaire | référence, commande du contrôleur et commande envoyée à Gazebo après perturbations |
| Forces Fx et Fy | force externe commandée en newtons, dans le repère du monde |
| Indicateurs | RMSE, erreur maximale, IAE et ISE en x/y, effort moyen `P_avg` |

Les zones colorées marquent les périodes d'application d'une force, séparément pour chaque poussée.
La vitesse « appliquée » est la **commande transmise à Gazebo**, pas une mesure de vitesse du corps.

Pour choisir un fichier ou comparer des essais :

```bash
# Lister les essais
ls ~/rnc_results/

# Tracer un essai avec toutes les courbes
ros2 run tb3_robust_control plot_results ~/rnc_results/<essai>.csv

# Comparer plusieurs essais sur la même figure
ros2 run tb3_robust_control plot_results ~/rnc_results/*figure8_nominal.csv ~/rnc_results/*figure8_wind_gust.csv

# Enregistrer la figure au lieu de l'afficher
ros2 run tb3_robust_control plot_results ~/rnc_results/<essai>.csv --save figure.png --no-show
```

Métriques : `IAE_x`, `IAE_y` (intégrale de |erreur|), `ISE_x`, `ISE_y` (intégrale de l'erreur²), `RMSE` et `max_error`
(erreur de position), `P_avg` (effort de commande moyen, v² + ω²).
`P_avg` est un indice de commande ; il ne représente pas une puissance mesurée en watts.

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

Pour comparer le vent sur le même sol glissant (avec un essai nominal témoin) :

```bash
ros2 run tb3_robust_control run_experiments \
    --controllers inh_smc fbsmc kanayama \
    --scenarios nominal wind_constant wind_turbulent \
    --trajectory figure8 --duration 75 \
    --launch-args wheel_friction:=0.3
```

`--launch-args` transmet les arguments de lancement à chaque essai, par exemple `world:=empty` ou `feedback:=odom`.
Pour tracer tous les essais de ce lot, sélectionner `*_figure8_*.csv` ; `summary.csv` contient uniquement
le tableau des métriques et ne peut pas être tracé comme une trajectoire.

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

Les gains de la loi réglée sont dans `gains.inh_smc_tuned`. **Ne pas augmenter `upsilon1` ou `k2` sans garder
`nu_max`** : dans Gazebo, la vitesse de rotation du robot ne peut varier qu'à environ 1,2 rad/s² (0,36 rad/s² avec
`wheel_friction:=0.3`), car les roues patinent. Avec des gains forts et sans borne, le contrôleur demande des
rotations que le robot ne peut pas suivre, et le robot finit par tourner sur place (c'était le cas d'un premier
réglage `k1: 1, k2: 1, upsilon1: 2`). Rôle des réglages ajoutés à la loi du papier :

| Paramètre | Rôle |
|---|---|
| `nu_max` (m/s²) | limite la correction demandée et gèle l'intégrale tant que la limite est atteinte (anti-windup) |
| `mu` | poids de la vitesse de l'erreur dans la surface σ : plus grand = plus amorti, le robot ne dépasse pas la trajectoire en revenant (1,14 dans le papier, 3 ici) |
| `integral_zone` (m) | l'intégrale n'agit que lorsque l'erreur est plus petite que cette valeur : elle corrige les petites erreurs permanentes (vent constant) sans s'emballer pendant un grand écart |
| `upsilon1` | vitesse de réaction ; hors ligne, avec le modèle de Gazebo, la boucle reste stable jusqu'à 3 avec les autres réglages par défaut |

Augmenter `nu_max` (0,05 ou 0,08) ne raccourcit presque pas le retour hors ligne, mais rend la boucle instable sur
sol glissant : le retour est limité par le robot lui-même (rotation qui varie d'au plus ~1,2 rad/s², vitesse
maximale de 0,21 m/s, à peine 0,1 m/s de plus que la référence).

Après chaque modification, vérifier d'abord hors ligne (`python3 -m pytest test/`, qui simule ce comportement de
Gazebo), puis dans Gazebo avec `sensor_noise`, `push_lateral` et `wind_constant` avec `wheel_friction:=0.3`.

Pas besoin de recompiler pour modifier ces fichiers ; il faut recompiler seulement après avoir **ajouté** un nouveau
scénario dans `config/scenarios/` (ou bien le passer par son chemin, comme au § 4.2).

---

## 8. Dépannage

| Problème | Solution |
|---|---|
| `remote: Write access to repository not granted` / erreur `403` au `git clone` | Accès GitHub refusé : demander l'invitation au propriétaire et l'accepter, puis cloner avec une clé SSH ou un token **classique** (droit `repo`), pas avec le mot de passe ni un token *fine-grained* (§ 1). Si Git ne redemande pas d'identifiant, effacer l'ancien : `printf "protocol=https\nhost=github.com\n\n" \| git credential reject` |
| `ignoring unknown package 'tb3_robust_control'` et `0 packages finished` | colcon ne trouve pas le paquet dans `~/ros2_ws/src`. Le dépôt doit y être cloné (§ 1), ou un lien doit pointer vers le vrai chemin du dépôt **sur cette machine** : `ls ~/ros2_ws/src/*/src/tb3_robust_control/package.xml ~/ros2_ws/src/tb3_robust_control/package.xml` doit trouver le fichier. Supprimer un lien cassé avec `rm ~/ros2_ws/src/tb3_robust_control` (sans `-r`) |
| `Duplicate package names not supported` | Le paquet est présent deux fois dans `~/ros2_ws/src` (clone **et** lien) : supprimer le lien avec `rm ~/ros2_ws/src/tb3_robust_control` |
| `colcon: command not found` ou `rosdep: command not found` | `sudo apt install python3-colcon-common-extensions python3-rosdep` |
| `Package 'tb3_robust_control' not found` au lancement | Sourcer le workspace dans ce terminal : `source ~/ros2_ws/install/setup.bash` (§ 2) |
| Erreur mentionnant `develop`, `easy_install` ou `--editable` pendant la compilation | Piste probable : un `setuptools` récent installé avec pip, incompatible avec `--symlink-install`. Comparer `python3 -c "import setuptools; print(setuptools.__version__)"` avec la version d'Ubuntu 24.04 (68.x) ; à défaut, compiler sans `--symlink-install` (il faudra alors recompiler après chaque modification) |
| `world 'room' not found` ou erreur `can't copy ... doesn't exist` à la compilation | Recompiler proprement : `cd ~/ros2_ws && rm -rf build/tb3_robust_control install/tb3_robust_control && colcon build --packages-select tb3_robust_control --symlink-install` |
| `A tb3_robust_control simulation is already running` | Arrêter l'essai précédent avec Ctrl+C dans son terminal, attendre son arrêt, puis relancer |
| Le robot apparaît loin de la zone dès le départ, ou des topics sont mélangés | Vérifier qu'un ancien essai lancé avec une ancienne version ne tourne plus. Les nouveaux lancements isolent Gazebo automatiquement |
| Le corps du robot manque dans RViz | Relancer avec la configuration fournie ; `TurtleBot3` doit être coché, avec `Fixed Frame: world`. Le corps est placé avec la pose vraie, indépendamment du bruit et du glissement |
| Simulation lente (le facteur temps réel affiché en bas à droite de Gazebo est très inférieur à 100 %) | Vérifier que la carte NVIDIA est utilisée (`nvidia_gpu:=true`), ou lancer avec `gui:=false` |
| `gz topic -l` ne voit pas les topics de la simulation | Dans ce terminal, définir `GZ_IP=127.0.0.1` et `GZ_PARTITION` avec la valeur affichée au démarrage, puis lancer `gz topic -l` |
| `turtlebot3_gazebo` introuvable | `sudo apt install ros-jazzy-turtlebot3-gazebo`, puis refaire le § 2 |

---

## 9. Robot réel (TurtleBot3)

### 9.1 À savoir avant de commencer

- **La position vient de l'odométrie** du robot (roues et IMU pour le cap). Elle voit les rotations et les
  déplacements où les roues tournent, mais **pas les glissements** : une poussée latérale ou un vent qui fait glisser
  le robot n'est ni mesuré ni corrigé. Avec l'odométrie seule, on teste donc le suivi nominal et les perturbations
  logicielles (`actuator_disturbance`, `sensor_noise`, `model_mismatch`). Pour les poussées et le vent, ajouter la
  localisation par LiDAR (§ 9.7).
- **La trajectoire part de l'endroit où le robot est posé.** La figure en huit reste à moins de 0,87 m de ce point :
  il faut un **cercle libre d'environ 1 m de rayon** autour du robot.
- **Sécurités** :
  - **sur le PC** : arrêt automatique si l'erreur dépasse 0,3 m (`max_error`), si le robot sort de plus de 0,2 m de
    la zone de 2 m × 2 m (`zone_margin`), ou si l'odométrie n'arrive plus pendant 0,5 s. `safety:=false` désactive
    ces trois arrêts (ligne `SAFETY STOPS OFF` au lancement) : l'essai va jusqu'au bout et, sans odométrie, le robot
    attend à l'arrêt qu'elle revienne. Rester alors la main sur Ctrl+C ;
  - **sur le robot** : un **chien de garde** arrête le robot si les commandes du PC n'arrivent plus pendant 0,3 s
    (Wi-Fi coupé). C'est indispensable : le firmware du TurtleBot3 garde sinon la dernière vitesse reçue tant que le
    driver de la Raspberry Pi tourne ;
  - **Ctrl+C** arrête le robot immédiatement ;
  - la vitesse est limitée à 0,21 m/s (limite des roues du Burger).

### 9.2 Préparer le robot (une seule fois)

1. Le robot doit être installé en **ROS 2 Humble ou Jazzy** (Raspberry Pi et firmware OpenCR), selon le
   *Quick Start Guide* de ROBOTIS : <https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/>. Le PC
   reste en Jazzy : les deux versions communiquent, et le chien de garde convertit les commandes au format du driver
   du robot (`Twist` en Humble, `TwistStamped` en Jazzy). Le modèle doit être `burger` : sur le robot,
   `grep TURTLEBOT3_MODEL ~/.bashrc` doit afficher `export TURTLEBOT3_MODEL=burger` (sinon, voir § 9.8).
2. Le PC et le robot doivent être sur le **même réseau Wi-Fi** et utiliser le **même `ROS_DOMAIN_ID`**. Sur le robot,
   l'afficher avec `echo $ROS_DOMAIN_ID` (ROBOTIS conseille 30) ; sur le PC, mettre la même valeur dans **chaque
   terminal** qui sert au robot :
   ```bash
   export ROS_DOMAIN_ID=30
   ```
   Ne pas la mettre dans le `~/.bashrc` du PC : une simulation Gazebo lancée sur ce domaine mélangerait ses topics
   avec ceux du vrai robot. Réglages réseau qui fonctionnent avec le robot du projet (robot en Humble, PC en Jazzy) :

   | Variable | Sur le robot (Humble) | Sur le PC (Jazzy) |
   |---|---|---|
   | `ROS_DOMAIN_ID` | `30` | `30`, dans chaque terminal du robot |
   | `ROS_LOCALHOST_ONLY` | `0` ou non définie | non définie (surtout pas `1`) |
   | `ROS_AUTOMATIC_DISCOVERY_RANGE` | (n'existe pas en Humble) | `SUBNET` ou non définie (pas `LOCALHOST`) |
   | `RMW_IMPLEMENTATION` | non définie (Fast DDS) | non définie (Fast DDS), la même des deux côtés |
   | `ROS_STATIC_PEERS` | – | non définie ; `192.168.0.200` seulement si le Wi-Fi bloque la découverte (§ 9.8) |

   Les afficher : `env | grep -E "ROS_|RMW_"`. Les valeurs non définies sont les bonnes valeurs par défaut.
3. **Adresse IP du robot.** Robot du projet : **`192.168.0.200`** (utilisateur `ubuntu`, sur le réseau Wi-Fi
   `192.168.0.x`). Dans la suite, remplacer `<IP_ROBOT>` par cette adresse :
   ```bash
   ssh ubuntu@192.168.0.200
   ```
   Repère : l'invite `rassi-m@rassil` est le PC, l'invite `ubuntu@ubuntu` est le robot.

   Si l'adresse a changé (autre réseau, nouvelle adresse donnée par le routeur), la retrouver **depuis le PC**,
   connecté au même réseau : le robot est la carte réseau Raspberry Pi `d8:3a:dd:e2:ce:59`.
   ```bash
   for i in $(seq 1 254); do ping -c1 -W1 192.168.0.$i > /dev/null 2>&1 & done; wait
   ip neigh | grep -i d8:3a:dd:e2:ce:59        # affiche "192.168.0.xxx ... d8:3a:dd:e2:ce:59"
   ```
   (adapter `192.168.0` au réseau du PC, donné par `ip -4 addr`). Sur le robot lui-même, `hostname -I` affiche aussi
   son adresse. Pour qu'elle ne change plus, réserver cette adresse pour le robot dans le routeur (bail DHCP fixe).
4. Copier le chien de garde sur le robot (un simple script Python, rien à compiler) :
   ```bash
   scp ~/ros2_ws/install/tb3_robust_control/share/tb3_robust_control/robot/cmd_vel_watchdog.py ubuntu@<IP_ROBOT>:~/
   ```

### 9.3 À chaque séance

**Sur le robot**, dans deux terminaux connectés en SSH (`ssh ubuntu@<IP_ROBOT>`) :

```bash
# Terminal robot 1 : driver du TurtleBot3
# (TURTLEBOT3_MODEL=burger et LDS_MODEL sont normalement déjà dans le ~/.bashrc du robot)
ros2 launch turtlebot3_bringup robot.launch.py
```

```bash
# Terminal robot 2 : chien de garde (relaie les commandes du PC et arrête le robot si le Wi-Fi coupe)
python3 ~/cmd_vel_watchdog.py
# Il doit afficher "Relaying /cmd_vel_watchdog -> /cmd_vel (Twist)" (ou TwistStamped en Jazzy)
# une fois le driver démarré
```

**Sur le PC**, vérifier la connexion :

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=30          # même valeur que sur le robot
ros2 topic list                  # doit contenir /odom, /imu, /cmd_vel et /cmd_vel_watchdog
ros2 topic hz /odom              # fréquence régulière, de l'ordre de 10 à 30 Hz ; Ctrl+C pour arrêter
```

### 9.4 Identifier le robot (une fois, puis après toute modification mécanique)

Avant de fermer la boucle, on mesure comment le robot répond à ses consignes : retard, temps de réponse, accélération
maximale et gain, en vitesse linéaire et en vitesse angulaire. Le robot tourne sur place (jusqu'à 2 rad/s), puis
avance et recule de 20 cm au plus, pendant environ 40 s. Le poser au sol, au milieu d'une zone dégagée, puis :

```bash
ros2 run tb3_robust_control identify_robot          # demande confirmation avant de bouger
ros2 run tb3_robust_control identify_robot --scale 0.5   # variante plus douce (échelons divisés par 2)
```

À la fin, l'outil affiche les paramètres identifiés, puis simule hors ligne les lois `inh_smc` et `inh_smc_tuned` avec
cette réponse (nominal, bruit, glissement de 10 cm). **Une loi marquée `NOT STABLE` ne doit pas être lancée sur le
robot** : il faut d'abord la régler (§ 7) et refaire l'analyse, sans refaire les mesures :

```bash
ros2 run tb3_robust_control identify_robot --analyze ~/rnc_results/identification_<date>.csv
```

Les mesures sont enregistrées dans `~/rnc_results/identification_<date>.csv` et le résultat dans le `.json` du même nom.

Comment lire le résultat :

- **delay** : temps entre la commande envoyée par le PC et le début de la réponse mesurée (moteurs + calcul de
  l'odométrie + Wi-Fi). Avec un retard d, le robot suit la référence avec un décalage d'environ v × d (2,5 cm à
  0,1 m/s pour 250 ms) : c'est normal, ce n'est pas une instabilité ;
- **noise** : bruit de la vitesse mesurée par l'odométrie, en % de la vitesse. Au-delà de ~10 %, la variante
  `(cmd v)` (vitesse commandée au lieu de la vitesse mesurée) est en général meilleure : lancer alors le suivi avec
  `measured_velocity:=false` ;
- **outliers** : mesures aberrantes ignorées. Des sauts de ω à ±150 rad/s quand le robot passe le cap ±π viennent
  d'un ancien driver TurtleBot3 en Humble (§ 9.8).

Robot du projet (Humble, 2026-10-23) : retard 250 ms (v) et 225 ms (ω), constante de temps 90 ms, accélération
1,8 m/s² et 14 rad/s², gains 1,00 et 0,96, odométrie à 25 Hz, bruit de vitesse 37 % (v) et 28 % (ω). Hors ligne,
`inh_smc_tuned` en `(cmd v)` reste sous 34 mm d'erreur en nominal (52 mm avec la vitesse mesurée).

### 9.5 Lancer le suivi de trajectoire

Poser le robot au **centre** de la zone libre (sa position et son cap deviennent le départ de la référence), puis :

```bash
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false   # recommandé pour le robot du projet
ros2 launch tb3_robust_control robot.launch.py                        # inh_smc_tuned, figure en huit, 75 s
ros2 launch tb3_robust_control robot.launch.py controller:=inh_smc    # loi du papier (gains de Rehman)
ros2 launch tb3_robust_control robot.launch.py scenario:=actuator_disturbance   # perturbation logicielle
ros2 launch tb3_robust_control robot.launch.py duration:=150.0        # deux tours
```

Le robot démarre 3 s après le lancement et s'arrête seul à la fin. Les résultats sont enregistrés dans
`~/rnc_results/` comme en simulation (§ 5) ; sur le robot réel, les colonnes `*_true` contiennent la pose mesurée par
l'odométrie. Pour l'essai suivant, reposer le robot au centre et relancer la commande : inutile de relancer le
driver, la référence repart de la nouvelle position. Répéter chaque essai **au moins 3 fois**.

Tous les arguments : `ros2 launch tb3_robust_control robot.launch.py --show-args`. Les scénarios de vent et de
poussée (`wind_*`, `push_lateral`, `combined`) sont refusés : la force est appliquée par Gazebo.

**Prédicteur de retard** (`predictor:=true`, à essayer) : le robot ne réagit à une commande qu'environ 0,21 s après
son envoi (moteurs), et la position mesurée arrive 0,03 s après la mesure : le contrôleur corrige donc une erreur
vieille de 0,24 s. Avec le prédicteur, la position mesurée est avancée avec les commandes déjà envoyées jusqu'à
l'instant où la nouvelle commande agira, et comparée à la référence à cet instant. Au lancement, la ligne
`Tracking started. Delay predictor: 0.24 s (reference 0.21 s ahead)` confirme qu'il est actif. Hors ligne, sur un
modèle du robot, il divise l'erreur de suivi par 2 et évite les oscillations quand le retard grandit (Wi-Fi
chargé) ; il ne réduit pas le bruit de la position LiDAR (c'est le rôle du lissage, § 9.7). Pour comparer, faire
les mêmes essais sans et avec :

```bash
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar run_name:=pred_off_1
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar predictor:=true run_name:=pred_on_1
```

Le retard vient de l'identification (§ 9.4) : `predictor_delay:=0.24` par défaut. En simulation, le scénario
`real_robot_delay` ajoute ce retard aux commandes pour tester le prédicteur dans Gazebo :
`ros2 launch tb3_robust_control simulation.launch.py controller:=inh_smc_tuned scenario:=real_robot_delay predictor:=true`.

### 9.6 Perturbations physiques

| Perturbation | Comment | Mesurée par l'odométrie ? | Par le LiDAR (§ 9.7) ? |
|---|---|---|---|
| Poussée dans l'axe du robot | pousser ou retenir le robot vers l'avant ou l'arrière | oui (les roues tournent) | oui |
| Rotation forcée | tourner le robot à la main | oui (IMU) | oui |
| Poussée latérale, vent (ventilateur, souffleur) | sur le côté du robot | **non** si le robot glisse | oui |
| Charge | ajouter une masse sur le plateau | effet sur la réponse des moteurs | effet sur la réponse des moteurs |
| Sol glissant | feuille de papier, tapis | non (glissement) | oui |

### 9.7 Poussées et vent : localisation LiDAR

L'odométrie ne voit pas le robot glisser. Avec `lidar:=true`, chaque scan du LiDAR (5 par seconde) est recalé sur
les scans précédents en partant de l'odométrie (nœud `lidar_pose_node`) : on obtient la position du robot par rapport
aux murs et aux meubles, depuis sa position au départ. Cette pose est enregistrée comme position « vraie » (colonnes
`*_true` du CSV, robot dans RViz) : les poussées et le vent sont **mesurés**. Avec `feedback:=lidar`, le contrôleur
l'utilise aussi : il peut alors les **corriger**.

Validation sur un tour enregistré sur le robot du projet (`record:=true`, rejoué sur le PC) : la pose LiDAR parcourt
0,95 fois la distance de l'odométrie, comme le mètre ruban (47 cm pour 50 cm d'odométrie), avec moins de 8 cm
d'écart au pire et 1 cm au retour au départ. `slam_toolbox` avait été essayé d'abord : en traitant un scan tous les
2 à 10 cm, sa pose n'avançait que de 0,5 à 0,6 fois la distance réelle.

```bash
# 1. Vérification sans perturbation : la pose LiDAR et l'odométrie doivent rester à 1-2 cm l'une de l'autre
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false lidar:=true run_name:=lidar_nominal_1

# 2. Poussées, contrôleur sur l'odométrie (il ne voit pas le glissement, le LiDAR le mesure)
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false lidar:=true run_name:=push_odom_1

# 3. Poussées, contrôleur sur le LiDAR (il voit le glissement et le corrige)
ros2 launch tb3_robust_control robot.launch.py measured_velocity:=false feedback:=lidar run_name:=push_lidar_1

# 4. Vent : ventilateur posé à côté de la trajectoire, mêmes commandes avec run_name:=fan_odom_1 / fan_lidar_1
```

**Résultat avec un souffleur de feuilles** (essais `fan_odom_1` et `fan_lidar_5`, même départ ; une personne
souffle sur le robot avec un souffleur sans fil en tournant autour ; figure `documentation/real_fan_odom_vs_lidar.png`,
vidéos synchronisées avec le replay RViz `documentation/real_fan_odom_1_video.mp4` et `real_fan_lidar_5_video.mp4`) :
vers 16-20 s, le souffleur fait glisser le robot d'environ 11 cm.
- Avec l'odométrie, le contrôleur ne le voit pas : il annonce 7 mm d'erreur alors que le robot reste à 5-15 cm de la
  trajectoire (erreur réelle 98 mm).
- Avec le LiDAR, chaque poussée est corrigée en moins de 4 s (erreur réelle 25 mm, quatre fois moins).

**Résultat avec des poussées au pied** (essai `push_lidar_2`, contrôleur sur le LiDAR ; figure
`documentation/real_push_lidar_2.png`, vidéo synchronisée `documentation/real_push_lidar_2_video.mp4`) : cinq
poussées brèves, de côtés différents, font glisser le robot de 4 à 6 cm chacune. Chaque poussée est vue et
corrigée : l'erreur culmine entre 26 et 55 mm, puis revient sous 2 cm 1 à 2 s après la poussée (sauf après la
quatrième, interrompue par la cinquième 3 s plus tard). Sur tout le tour : RMSE 19,5 mm, erreur maximale 55 mm,
aucun arrêt de sécurité. Les poussées se retrouvent dans le bag (`record:=true`) : saut de l'écart entre la pose
LiDAR et l'odométrie, pied vu à 20-25 cm du LiDAR, rotation mesurée par l'IMU.

Avant la troisième poussée (33-36 s), la vidéo montre la personne qui s'approche du robot **sans le toucher** : ses
jambes, à 50 cm du LiDAR, faussent pourtant le recalage. La pose LiDAR s'écarte d'environ 5 cm de l'odométrie et
l'erreur vue par le contrôleur monte de 11 à 41 mm, alors que le robot filmé suit l'odométrie.

Pour que l'essai odométrie montre une différence, le robot doit **glisser** : avec un ventilateur faible, les moteurs
tiennent leur vitesse et l'odométrie voit tout.

- **Poussée** : vers 20 s et 45 s, pousser le robot **sur le côté**, d'un coup bref et franc (quelques cm), puis
  s'écarter aussitôt. Les mêmes instants pour tous les essais permettent de comparer.
- **Pendant l'essai, rester à l'écart** : le LiDAR voit les jambes des personnes qui bougent autour du robot, ce qui
  perturbe le recalage (mesuré dans `push_lidar_2` : 5 cm d'erreur de pose quand une personne s'approche à 50 cm).
- La pièce doit avoir des murs et des meubles à moins de 3,5 m (portée du LDS-01).
- Le robot démarre 4 s après le lancement. Les arrêts de sécurité restent actifs.
- **LiDAR monté tourné** : `ros2 run tb3_robust_control check_lidar_scale` fait avancer le robot de 50 cm et
  recale les scans sur ce déplacement : il affiche l'orientation réelle du LiDAR sur le robot (`LiDAR yaw ... deg`).
  Si elle n'est pas nulle, ajouter `lidar_yaw:=<valeur en radians affichée>` à toutes les commandes avec `lidar:=true`
  ou `feedback:=lidar` (ou remettre le LiDAR droit sur son support).
- **Contrôle de cohérence** : les distances parcourues selon le LiDAR et selon l'odométrie sont comparées sur des
  fenêtres de 2 s. Si le rapport sort de 0,8-1,25 du même côté sur 3 fenêtres de suite (6 s), un **avertissement**
  est affiché et la pose LiDAR est **conservée** (§ 9.8). Une erreur d'échelle raccourcit toutes les fenêtres, mais
  un souffleur qui retient le robot aussi : les roues tournent et patinent, le robot n'avance pas (27 à 58 % de la
  distance de l'odométrie sur les essais du 9 décembre 2026). Retirer la pose LiDAR dans ce cas, comme le faisait la
  version de ces essais, faisait perdre les glissements pour le reste du tour (dès 24 à 34 s) : le robot réel
  finissait à environ 12 cm de son départ alors que RViz, qui montre alors l'odométrie, le remettait sur son départ.
  **Ne jamais lancer `feedback:=lidar`
  tant que l'essai 1 (vérification) n'a pas montré une pose LiDAR proche de l'odométrie.**
- **Grand glissement (relocalisation)** : le recalage part de la pose prévue par l'odométrie et refuse une
  correction de plus de 25 cm ou 17°. Avant, un glissement plus grand (vent fort), ou accumulé pendant que le
  souffleur masquait le LiDAR, n'était plus jamais corrigé : tous les scans suivants étaient refusés, sans message,
  et le contrôleur conduisait le robot avec une pose décalée (dans Gazebo, jusque dans le mur, où il restait bloqué).
  Maintenant, après 3 scans refusés de suite, la pose est cherchée à 0,6 m et 34° autour de l'odométrie et retenue
  seulement si une pose correspond nettement mieux que toutes les autres : message
  `LiDAR pose relocalized: correction of NN cm and NN deg`. Si aucun scan ne correspond pendant 3 s, la
  localisation est déclarée perdue (`LiDAR localization lost`).
- **LiDAR retiré** (localisation perdue, message d'erreur) : le robot ne s'arrête plus. La
  pose publiée suit l'odométrie des roues à partir de la dernière pose LiDAR, jusqu'à la fin de l'essai : avec
  `feedback:=lidar`, le robot continue la trajectoire comme avec `feedback:=odom`, mais ses glissements ne sont
  plus corrigés. Après une localisation perdue (robot poussé de plus de 0,6 m), le huit est décalé d'autant :
  garder la main sur Ctrl+C. Avant, plus aucune pose n'était publiée et le contrôleur arrêtait le robot
  (`Safety stop: no odometry`). Dans le CSV, la pose « vraie » est alors cette odométrie.
- **Lissage** (`lidar_smoothing`, 0,5 s par défaut) : à chaque scan, le recalage corrige la pose d'un coup
  (4 mm en médiane, jusqu'à 2 cm sur le robot du projet). Avec `feedback:=lidar`, chacun de ces sauts faisait sauter
  la commande de rotation d'environ 0,2 rad/s, cinq fois par seconde : le robot oscillait même sans perturbation
  (essai `fan_lidar_1`, figure `documentation/Figure__lidar.png`). La pose publiée suit maintenant l'odométrie et
  rejoint la pose LiDAR en 0,5 s environ : sur le tour enregistré, le plus grand saut passe de 16 mm à 1 mm, et la
  pose lissée reste à 3,5 mm (médiane) de la pose LiDAR. Une poussée est toujours vue, 0,3 s plus tard environ.
  `lidar_smoothing:=0` revient à la pose brute. **Vérifier au lancement** la ligne
  `LiDAR localization: smoothing 0.5 s, 10 keyframes, odometry taken at mid-scan` : si elle n'apparaît pas, le PC
  qui lance l'essai n'a pas la dernière version (`git pull`, puis recompiler). Les essais `fan_lidar_2` et
  `fan_lidar_3` ont été faits sans le lissage.
- **Instant des scans** : le LDS-01 date chaque scan à la fin de son tour (0,2 s). L'odométrie est prise au milieu du
  tour : sur les tours enregistrés, les plus grandes corrections de cap du recalage sont divisées par 1,4 à 2.
- **Assez de points LiDAR** : le recalage a besoin de murs et de meubles à moins de 3,5 m tout autour. Dans la pièce
  du projet, le LDS-01 renvoie environ 250 points par scan ; pendant `fan_lidar_3`, seulement 100 (même à l'arrêt) et
  ses corrections étaient deux fois plus bruitées. Placer le robot près des meubles, nettoyer la fenêtre du LiDAR.
- **Autres fusions odométrie + LiDAR** (`lidar_fusion`, `smoother` par défaut) : `lidar_fusion:=adaptive` adapte
  la constante de temps à la qualité de chaque scan (résidu du recalage, nombre de points appariés) ;
  `lidar_fusion:=ekf` est un filtre de Kalman étendu. L'odométrie (roues + cap de l'IMU) y prédit avec une
  incertitude qui grandit avec la distance, la rotation et le temps ; chaque scan corrige avec une incertitude
  qui grandit quand peu de points sont appariés. Sur les essais enregistrés, le bruit du recalage ne dépend pas du
  nombre de points (2 mm par scan à l'arrêt, de 103 à 259 points) : la version adaptative revient à choisir une
  constante de temps fixe plus longue, et l'EKF se comporte comme le lissage fixe, avec un cap un peu plus calme.
  Dans Gazebo (rafale de 20 N), l'EKF suit mieux que le lissage fixe (5,4 mm au lieu de 8,9 mm avant la rafale,
  retour sous 1 cm 4 s plus tôt) pour 10 % d'agitation en plus : c'est la fusion à essayer ensuite sur le robot,
  avec le même essai au souffleur que `fan_lidar_5` (`feedback:=lidar lidar_fusion:=ekf`).
  Pour comparer les trois sur un essai enregistré : `ros2 run tb3_robust_control lidar_replay <dossier>_bag --fusions`.
- **Contrôler un essai enregistré** (`record:=true`) : `ros2 run tb3_robust_control lidar_replay <dossier>_bag`
  affiche le nombre de points par scan, si la pose LiDAR publiée était lissée, et rejoue le recalage hors ligne.
- **Limites** : le LiDAR tourne à 5 Hz ; la pose est recalée sur les derniers scans (pas de carte globale), elle peut
  donc dériver lentement sur de longs essais. Elle reste bien meilleure que l'odométrie dès que le robot glisse.

Répétition sur un robot simulé avec LiDAR (deux glissements de 10 cm) : pose LiDAR à 5-6 mm en moyenne de la position
réelle ; avec `lidar:=true`, le robot restait à 8-10 cm de la trajectoire après une poussée (le contrôleur ne la voit
pas) ; avec `feedback:=lidar`, il revenait à environ 4 mm de la trajectoire en 8 à 12 s.

### 9.8 Dépannage sur le robot réel

| Problème | Solution |
|---|---|
| `ros2 launch turtlebot3_bringup robot.launch.py` sur le robot : `No such file or directory: ... turtlebot3_burger_cam.urdf` | Le modèle configuré est `burger_cam`, absent de l'installation. Sur le robot : `export TURTLEBOT3_MODEL=burger`, puis relancer ; pour le garder, corriger la ligne dans `~/.bashrc` : `sed -i 's/^export TURTLEBOT3_MODEL=.*/export TURTLEBOT3_MODEL=burger/' ~/.bashrc` |
| `identify_robot` signale des `yaw-rate sample(s) ignored` (sauts de ω de ±150 rad/s) | Le driver du robot est une ancienne version Humble qui ne ramène pas l'écart de cap dans [−π, π] : à chaque passage du cap par ±π, ω fait un pic et la position fait un petit saut (quelques mm quand le robot roule). Mettre le driver à jour sur le robot : `cd ~/turtlebot3_ws/src/turtlebot3 && git status && git pull`, puis `cd ~/turtlebot3_ws && colcon build --symlink-install --packages-select turtlebot3_node` (si `git status` montre des modifications locales, les sauvegarder d'abord) |
| `Package 'turtlebot3_bringup' not found` | La commande a été lancée sur le PC : le driver se lance **sur le robot**, après `ssh ubuntu@<IP_ROBOT>` |
| Le chien de garde affiche `Waiting for the TurtleBot3 driver` | Le driver n'est pas lancé sur le robot, ou il a un autre nom de nœud : forcer le type avec `python3 ~/cmd_vel_watchdog.py --type twist` (Humble) ou `--type stamped` (Jazzy) |
| Un autre PC ne voit pas le robot ou ne le fait pas bouger | Vérifier dans l'ordre, sur ce PC : (1) `ping 192.168.0.200` répond (même réseau ; un réseau « invités » isole les appareils) ; (2) `env \| grep -E "ROS_\|RMW_"` donne les valeurs du tableau du § 9.2, avec `ROS_DOMAIN_ID=30` ; (3) `ros2 daemon stop` puis `ros2 topic list` montre `/odom`, `/scan` et `/cmd_vel_watchdog` ; (4) sinon, pare-feu : `sudo ufw status`, et s'il est actif `sudo ufw allow from 192.168.0.0/24` ; (5) sinon, le Wi-Fi bloque la découverte automatique (multicast) : `export ROS_STATIC_PEERS=192.168.0.200` dans chaque terminal ; (6) les topics sont visibles mais le robot ne bouge pas : `ros2 topic info /cmd_vel_watchdog` doit afficher `Subscription count: 1` (chien de garde lancé sur le robot), et aucun autre PC ne doit commander le robot en même temps. Le paquet doit aussi être installé et compilé sur ce PC (§ 1), en Jazzy |
| `No module named 'ros_gz_interfaces'` (le robot ne bouge pas) | Sur un PC sans Gazebo, l'injecteur de perturbations plantait au démarrage et ne transmettait plus les commandes du contrôleur au robot. C'est corrigé : mettre le projet à jour (`git pull`) et recompiler (`cd ~/ros2_ws && colcon build --packages-select tb3_robust_control --symlink-install`). Les messages Gazebo ne sont plus nécessaires que pour le vent en simulation (`sudo apt install ros-jazzy-ros-gz-interfaces`). Plus généralement, sur un nouveau PC, `rosdep install --from-paths src --ignore-src -y` installe toutes les dépendances (§ 1) |
| `ros2 topic list` sur le PC ne montre pas `/odom` | Le driver tourne-t-il sur le robot ? Même `ROS_DOMAIN_ID` des deux côtés ? Même réseau ? Vérifier aussi `echo $ROS_AUTOMATIC_DISCOVERY_RANGE` (doit être vide ou `SUBNET` des deux côtés, pas `LOCALHOST`). Certains réseaux Wi-Fi (école, entreprise, invités) bloquent la découverte ROS : utiliser un routeur ou un partage de connexion dédié |
| `Nobody receives the commands on /cmd_vel_watchdog` ou `Nobody receives /cmd_vel_watchdog` | Lancer le chien de garde sur le robot (§ 9.3) |
| Le robot ne bouge pas, sans erreur | Sur le robot, `ros2 topic echo /cmd_vel` doit afficher des commandes pendant l'essai ; sinon vérifier le chien de garde et le `ROS_DOMAIN_ID` |
| `The LiDAR pose moved NN % of the distance measured by the odometry for 6 s` (`lidar:=true`) | La pose LiDAR n'a pas avancé comme l'odométrie pendant 6 s. Avertissement seulement (`... The LiDAR pose is kept.`) : la pose LiDAR reste utilisée et corrige toujours les glissements. Si le souffleur retenait le robot pendant ces 6 s, ce sont les roues qui ont patiné, rien à faire. Message en **erreur** suivi de `From now on the pose follows the wheel odometry` : ancienne version, qui retirait le LiDAR (le robot finissait alors loin de son départ alors que RViz le montrait revenu) ; mettre le projet à jour (`git pull`, puis recompiler). Si l'avertissement revient tout le long d'un essai sans perturbation, c'est une erreur d'échelle (avec slam_toolbox, la pose avançait de 60 % seulement). Trouver lequel des deux se trompe avec `ros2 run tb3_robust_control check_lidar_scale` : le robot avance tout droit de 50 cm (selon les roues), l'outil mesure de combien les obstacles se sont rapprochés selon le LiDAR, puis demande la distance réellement parcourue, mesurée au mètre ruban entre deux marques au sol (scotch au sol contre l'arrière du robot avant le mouvement, puis distance scotch-arrière du robot après). Vérifier aussi `LDS_MODEL` sur le robot (`LDS-01` ou `LDS-02`, selon l'étiquette du capteur) |
| Le robot oscille ou zigzague avec `feedback:=lidar`, même sans perturbation | La pose LiDAR saute à chaque scan (5 fois par seconde) et le contrôleur réagit à chaque saut. Vérifier au lancement la ligne `LiDAR localization: smoothing 0.5 s, ...` (sinon mettre le projet à jour sur ce PC). Vérifier aussi qu'il y a assez de points LiDAR (environ 250 par scan ; `lidar_replay` sur un essai `record:=true`). S'il oscille encore, essayer `lidar_smoothing:=0.8`, et rester à l'écart du robot pendant l'essai |
| Avec `feedback:=lidar`, après une forte perturbation, le robot ne bouge plus jusqu'à la fin, sans message | Ancienne version : un glissement de plus de 25 cm ou 17° faisait perdre le recalage LiDAR pour le reste de l'essai, et le contrôleur suivait une pose décalée (robot bloqué contre un meuble ou un mur). Mettre le projet à jour (`git pull`) : la pose est maintenant relocalisée ; sinon le LiDAR est retiré avec un message et le robot continue sur l'odométrie des roues |
| `LiDAR pose relocalized: correction of NN cm and NN deg` | Le robot a glissé plus loin que le recalage ne suit d'un scan à l'autre (ou pendant que le LiDAR était masqué) : la pose a été retrouvée autour de l'odométrie. Rien à faire ; si cela arrive sans perturbation, vérifier qu'il y a assez de points LiDAR (`lidar_replay`) |
| `LiDAR localization lost: no scan matched for 3.0 s` | Le robot a été déplacé de plus de 0,6 m ou 34° (vent très fort, robot soulevé) ou le LiDAR est resté masqué : le LiDAR est retiré, la pose suit l'odométrie des roues et le robot continue, mais sur un huit décalé du glissement non retrouvé (Ctrl+C s'il approche d'un obstacle). Remettre ensuite le robot sur sa marque pour l'essai suivant |
| `Safety stop: no odometry` | Wi-Fi trop faible ou coupé : rapprocher le robot du routeur. Ancienne version avec `feedback:=lidar` : si `LiDAR localization lost` ou `The LiDAR pose moved NN %` est affiché juste au-dessus, c'est le retrait du LiDAR qui arrêtait le robot ; mettre le projet à jour (`git pull`, puis recompiler) |
| `Safety stop: tracking error` ou `outside the robot area` | Le robot s'est trop écarté : vérifier l'espace libre, l'identification (§ 9.4) et les gains |
| Le robot manque ou saute dans RViz | Les horloges du PC et du robot diffèrent : comparer `date` sur les deux et les synchroniser (`sudo apt install chrony` des deux côtés) |
