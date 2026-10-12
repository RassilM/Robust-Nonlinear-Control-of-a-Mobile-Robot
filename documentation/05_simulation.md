# 05 — Simulation ROS 2 / Gazebo du TurtleBot3

> Mise en œuvre de la phase « simulation » : paquet ROS 2 [`tb3_robust_control`](../src/tb3_robust_control/README.md)
> (ROS 2 Jazzy, Gazebo Harmonic, TurtleBot3 Burger). Ce document explique les choix, la loi de Rehman et al. (2025)
> reconstruite, et **comment ajouter du bruit et des perturbations** pour tester la robustesse.

---

## 1. Architecture

```
 trajectoire ─► controller_node ─/cmd_vel_nominal─► disturbance_node ─/cmd_vel─────────────► Gazebo
               (inh_smc | fbsmc |                   côté actionneur : gain, biais,            (DiffDrive,
                kanayama)                           sinus, échelon, bruit, retard, 1er ordre   TurtleBot3)
                    ▲                               rafale de vent ─/world/rnc_world/wrench──►    │
                    └─────/odom_measured──────────  côté capteur : bruit, biais, dérive ◄─ /ground_truth/odom
                                                                                          ou /odom ─┘
```

| Nœud | Rôle |
|---|---|
| `controller_node` | Génère la référence, calcule la commande (30 Hz), applique la saturation « losange », publie les chemins pour RViz, enregistre un CSV et calcule les métriques à la fin |
| `disturbance_node` | **Point unique d'injection des perturbations**, entre le contrôleur et le robot (commande) et entre le robot et le contrôleur (mesure), plus les forces externes dans Gazebo |
| `gzserver` + bridge | Monde `rnc_world`, robot Burger modifié au spawn (frottement des roues, roulette sans frottement, odométrie « vérité terrain ») |
| RViz | Vue de dessus : référence (vert), trajectoire vraie (bleu), trajectoire mesurée (orange) |

**Pourquoi un nœud d'injection séparé ?** Le contrôleur ne sait pas qu'il est perturbé : il voit seulement une mesure
et envoie une commande, comme sur le robot réel. Le même contrôleur sera donc utilisé tel quel sur le TurtleBot3 réel.

## 2. Mondes de simulation

### 2.1 La chambre (`world:=room`, par défaut)

Une chambre meublée de 6 × 5 m (murs de 2,5 m), construite en formes simples (aucun téléchargement) :

| Élément | Position |
|---|---|
| Lit double, tête de lit et tableau au mur | coin nord-ouest |
| Table de nuit avec lampe | à côté du lit |
| Armoire | mur nord, côté est |
| Bureau avec écran, clavier et tasse, chaise de bureau | mur est |
| Bibliothèque garnie de livres | mur sud, côté ouest |
| Plante en pot | coin sud-est |
| Porte (mur sud), fenêtre (mur ouest) | décor uniquement |

La **zone du robot** est le carré libre de **2 × 2 m au centre de la pièce** : tapis clair, bordure jaune, grille de 0,5 m.
Tous les meubles sont à au moins 0,5 m de la zone, ce qui laisse une bande libre si une perturbation fait sortir le robot.
Au lancement, la caméra Gazebo se place automatiquement au-dessus du coin sud-ouest, tournée vers la zone. RViz affiche
le contour jaune de la zone.

Pour déplacer la zone, il faut modifier `zone.center_x/center_y` dans `config/controllers.yaml` **et** la disposition des
meubles dans `worlds/room.sdf`.

### 2.2 Le monde vide (`world:=empty`)

Sol gris avec une grille de 8 × 8 m (traits tous les 0,5 m), axe x en rouge et axe y en vert.

### 2.3 Physique commune aux deux mondes

- **Frottement** : le moteur physique (DART) retient le plus petit coefficient des deux surfaces en contact. Le sol a donc
  μ = 100, et c'est le frottement des roues (argument `wheel_friction`, 1,0 par défaut) qui fixe l'adhérence effective.
  La roulette arrière, non définie dans le modèle officiel, frottait comme un patin (≈ 40 % du poids) : elle est rendue
  quasi sans frottement (μ = 0,01) pour imiter une bille.
- **Vérité terrain** : un plugin `OdometryPublisher` ajouté au modèle publie la pose réelle (`/ground_truth/odom`, 50 Hz).
  Elle sert à évaluer le suivi et, par défaut, de mesure pour le contrôleur (comme une capture de mouvement).
- **Performances** : sur un portable hybride (Intel UHD + GTX 1650), afficher Gazebo avec la puce Intel ralentit toute la
  simulation (facteur temps réel ≈ 0,3). Avec `nvidia_gpu:=auto` (défaut), Gazebo et RViz s'affichent avec la carte NVIDIA
  et la simulation tourne en temps réel. Les résultats ne dépendent pas de ce facteur (tout est cadencé sur l'horloge
  simulée), seul le temps d'attente change.

## 3. Trajectoires de référence

Toutes sont **centrées sur la zone du robot** et restent à moins de 0,8 m de son centre (rayon du robot : 0,105 m). Le
robot apparaît au point de départ de la référence ; `x0`, `y0`, `yaw0` ajoutent un décalage pour tester une erreur
initiale. Les vitesses respectent le losange des vitesses de roue avec une marge d'environ 30 %.

| Nom | Définition | Taille | Vitesse |
|---|---|---|---|
| `figure8` (défaut) | $`x = 0{,}8\sin u`$, $`y = 0{,}6\sin 2u`$, période 75 s | 1,6 × 1,2 m | 0,05 à 0,12 m/s |
| `circle` | rayon 0,75 m, période 50 s | 1,5 × 1,5 m | 0,094 m/s |
| `lissajous` | $`x = 0{,}8\sin 2u`$, $`y = 0{,}8\sin 3u`$, période 140 s | 1,6 × 1,6 m | 0,03 à 0,13 m/s |

L'article ne précise pas sa trajectoire. Le huit est une forme classique pour ce type d'essai, et sa vitesse ne s'annule
jamais (pas de singularité $`v = 0`$).

## 4. Loi de Rehman et al. (2025) reconstruite

### 4.1 Problème dans l'article

Avec $`\ddot\Gamma_i = \nu_i + \varpi_i`$ (double intégrateur après linéarisation plate), la variété
$`\sigma_i = s_i + \mu_i|\dot s_i|^{\beta_i}\text{sign}(\dot s_i)`$ donne :

```math
\dot\sigma_i = \dot s_i + \mu_i\beta_i|\dot s_i|^{\beta_i - 1}\ddot s_i, \qquad
\ddot s_i = \kappa_{i1}(\nu_i + \varpi_i - \ddot\Gamma_{i,d}) + \kappa_{i2}\Phi_i|e_i|^{\Phi_i - 1}\dot e_i
```

La preuve du Théorème 1 utilise $`\dot\sigma_i = \mu_i\beta_i|\dot s_i|^{\beta_i - 1}\big(-\Upsilon_{i1}\sigma_i - \Upsilon_{i2}\text{sign}(\sigma_i) + \kappa_{i1}\varpi_i\big)`$.
Or la loi imprimée (Éq. 20–21) contient $`\dot\Gamma_{i,d}`$ (niveau vitesse, alors que $`\nu_i`$ est une accélération) et ne
compense ni $`\dot s_i`$, ni le terme en $`\dot e_i`$ : elle ne produit pas cette dynamique.

### 4.2 Loi cohérente avec la preuve

En imposant la dynamique de $`\dot\sigma_i`$ utilisée dans la preuve et en résolvant en $`\nu_i`$ :

```math
\nu_i = \ddot\Gamma_{i,d} - \frac{1}{\kappa_{i1}}\Big(\kappa_{i2}\Phi_i|e_i|^{\Phi_i - 1}\dot e_i
+ \frac{1}{\mu_i\beta_i}|\dot s_i|^{2-\beta_i}\text{sign}(\dot s_i)
+ \Upsilon_{i1}\sigma_i + \Upsilon_{i2}\text{sign}(\sigma_i)\Big)
```

- Les deux derniers termes sont **exactement** le terme de commutation de l'article (Éq. 21).
- Comme $`\beta_i \in (1, 2)`$, l'exposant $`2 - \beta_i \in (0, 1)`$ : le terme en $`\dot s_i`$ est continu et non singulier.
- $`|e_i|^{\Phi_i - 1}`$ est singulier en $`e_i = 0`$ (exposant −0,05) : $`|e_i|`$ est minoré par $`10^{-4}`$ m (effet négligeable).

### 4.3 Passage aux commandes du robot

```math
\dot v = \nu_x\cos\theta + \nu_y\sin\theta, \qquad \omega = \frac{-\nu_x\sin\theta + \nu_y\cos\theta}{v}, \qquad v = \int\dot v\,dt
```

- $`|v|`$ est minoré par 0,02 m/s au dénominateur (singularité de $`N^{-1}`$ en $`v = 0`$).
- $`v`$ est initialisé à $`v_r(0)`$, et $`\dot e`$ utilise la vitesse **mesurée**.
- Après saturation dans le losange, l'intégrateur reprend la valeur de $`v`$ effectivement envoyée (anti-emballement).

Gains par défaut = gains de l'article ($`\kappa_1 = 3`$, $`\kappa_2 = 0{,}1`$, $`\Phi = 0{,}95`$, $`\mu = 1{,}14`$, $`\beta = 1{,}28`$,
$`\Upsilon_1 = 0{,}04`$, $`\Upsilon_2 = 0{,}02`$). Avec ces gains faibles, la convergence depuis une **grande erreur initiale**
est lente (dizaines de secondes) : c'est cohérent avec les erreurs de suivi de l'ordre du décimètre montrées dans l'article.

**Broutement (*chattering*).** Avec `sign()`, comme dans l'article, et une commande à 30 Hz, $`\omega`$ oscille d'environ
±0,1 rad/s autour de sa valeur moyenne. Le paramètre `boundary_layer` de `config/controllers.yaml` remplace
$`\text{sign}(\sigma)`$ par $`\text{sat}(\sigma/\phi)`$. Sur le modèle simple avec perturbations, $`\phi = 0{,}005`$ divise par
environ 3 la variation totale de $`\omega`$, pour une erreur pratiquement inchangée (RMSE 25,1 → 25,5 mm). La valeur par
défaut reste 0, pour reproduire fidèlement l'article.

## 5. Ajouter du bruit et des perturbations

Il y a **trois façons**, combinables.

### 5.1 Choisir un scénario prêt à l'emploi

```bash
ros2 launch tb3_robust_control simulation.launch.py scenario:=wind_gust
```

| Scénario | Ce qu'il émule | Lien avec `04_plan_de_travail.md` |
|---|---|---|
| `nominal` | simulation idéale | P0 |
| `model_mismatch` | rayon de roue −5 %, entraxe ≈ −9 % : $`v_{réel} = 0{,}95\,v`$, $`\omega_{réel} = 1{,}10\,\omega`$ | P1 |
| `actuator_disturbance` | sinus sur $`v`$ (0,02 m/s) et $`\omega`$ (0,2 rad/s), échelon de 0,3 rad/s sur $`\omega`$ à 60–70 s, retard de 50 ms, retard du 1er ordre de 0,15 s | P2, P3, P4 |
| `sensor_noise` | bruit gaussien : 5 mm sur x, y ; 0,01 rad sur le cap ; 5 mm/s sur $`v`$ ; 0,02 rad/s sur $`\omega`$ | P6 |
| `wind_gust` | force latérale de 20 N pendant 2 s à $`t = 70`$ s (comme le souffleur de l'article) | perturbation externe |
| `combined` | tout à la fois, à des niveaux modérés | P8 |

### 5.2 Écrire son propre scénario (YAML)

Copier un fichier de `config/scenarios/`, garder les lignes utiles, puis lancer avec le chemin du fichier :

```yaml
# mon_test.yaml : glissement longitudinal de 10 % + bruit de cap + petite poussée
disturbance_injector:
  ros__parameters:
    actuator.gain_v: 0.90           # le robot n'exécute que 90 % de v
    sensor.yaw_noise_std: 0.02      # [rad]
    wind.enabled: true
    wind.start: 40.0                # [s] depuis le début du suivi
    wind.duration: 1.5              # [s]
    wind.force_x: 10.0              # [N], repère monde
```

```bash
ros2 launch tb3_robust_control simulation.launch.py scenario:=/chemin/vers/mon_test.yaml
```

| Famille | Paramètres | Ce que ça représente |
|---|---|---|
| **Actionneur** (ce que le robot exécute vraiment) | `actuator.gain_v/w` | erreur de modèle ($`r`$, $`L`$), glissement longitudinal moyen |
| | `actuator.bias_v/w` | biais constant (pente, roue usée) |
| | `actuator.sine_amp_v/w`, `actuator.sine_freq` | perturbation périodique |
| | `actuator.step_v/w`, `actuator.step_start`, `actuator.step_duration` | perturbation brusque sur une fenêtre de temps |
| | `actuator.noise_std_v/w` | bruit sur la commande exécutée |
| | `actuator.delay` | retard pur (Wi-Fi, DDS) |
| | `actuator.lag_tau` | dynamique non modélisée (boucle de vitesse des Dynamixel) |
| **Capteur** (ce que voit le contrôleur) | `sensor.pos_noise_std`, `sensor.yaw_noise_std` | bruit de localisation |
| | `sensor.vel_noise_std`, `sensor.yaw_rate_noise_std` | bruit sur les vitesses (codeurs, gyroscope) |
| | `sensor.pos_bias_x/y` | biais de position |
| | `sensor.yaw_drift_rate` | dérive du cap (gyroscope) |
| **Physique** (appliqué par Gazebo) | `wind.enabled`, `wind.start`, `wind.duration`, `wind.force_x/y` | rafale, poussée, choc |
| | `seed` | graine aléatoire : rend le bruit reproductible |

Les perturbations « actionneur » sont **adaptées** (*matched*) : elles entrent par $`v`$ et $`\omega`$, et une SMC peut les
rejeter. La force latérale est **non adaptée** : le robot ne peut pas l'annuler directement (non-holonomie), on vise
seulement une erreur bornée qui se résorbe (voir `02_modelisation_turtlebot3.md` § 5).

### 5.3 Arguments de lancement (effets physiques et conditions initiales)

| Argument | Effet |
|---|---|
| `wheel_friction:=0.3` | sol glissant : plus de glissement en virage et sous poussée |
| `feedback:=odom` | le contrôleur utilise l'odométrie des roues, qui **dérive** comme sur le robot réel, au lieu de la pose vraie |
| `x0:=0.3 y0:=-0.2 yaw0:=0.5` | erreur initiale (le robot ne démarre pas sur la référence) |
| `saturation:=box` | saturation indépendante de $`v`$ et $`\omega`$, comme dans l'article |

### 5.4 Conseils pour une campagne de tests

1. Tester **une perturbation à la fois**, puis la combinaison.
2. Garder la même `seed` pour comparer les contrôleurs sur **exactement le même bruit**.
3. Lancer les comparaisons sans interface, en lot :
   ```bash
   ros2 run tb3_robust_control run_experiments --controllers inh_smc fbsmc kanayama \
       --scenarios nominal model_mismatch actuator_disturbance sensor_noise wind_gust combined
   ros2 run tb3_robust_control plot_results ~/rnc_results/batch_<date>/*.csv
   ```
4. Comparer l'**indice de dégradation** $`\text{RMSE}_{P_i} / \text{RMSE}_{P_0}`$ (voir `04_plan_de_travail.md` § 4).

## 6. Phénomènes physiques observés en simulation

| Observation | Explication | Conséquence |
|---|---|---|
| L'odométrie des roues dérive d'environ 3 % en cap par rapport à la pose vraie | Contact cylindre-plan des roues dans Gazebo (largeur de contact) : l'entraxe effectif diffère de 0,160 m | Avec `feedback:=odom`, le contrôleur suit très bien l'odométrie, mais le robot réel s'écarte lentement de la référence. Même problème sur le vrai robot → prévoir une vérité terrain |
| Avec le frottement officiel ($`\mu = 10^5`$), le contact devient instable | Valeur non physique | $`\mu = 1`$ par défaut |
| Une force latérale < 7 N n'a pas d'effet ; au-delà, le robot glisse | Frottement statique : seules les roues (≈ 60 % du poids) adhèrent | Rafales calibrées : 10 N → 3 cm, 15 N → 5 cm, 20 N → 15 cm d'écart maximal |
| Selon l'endroit où la poussée de 20 N frappe le huit, l'écart va de 15 cm à près de 50 cm, et le robot peut tourner sur lui-même quelques secondes | Le robot, poussé **en avant** de la référence, doit ralentir : la loi plate commande $`v \approx 0`$, et $`\omega = (\dots)/v`$ explose jusqu'à la saturation (±2,6 rad/s). C'est la **singularité $`v = 0`$ de $`N^{-1}`$**, signalée mais non traitée dans l'article | Limite réelle de la méthode, pas un défaut d'implémentation. Pistes : basculer vers une loi cinématique (Kanayama) quand $`\lvert v\rvert`$ est petit, interdire $`v < v_{\min}`$, ou contraindre $`\omega`$ |
| À l'arrêt de la simulation, des processus `gz sim` (serveur ou fenêtre) pouvaient survivre | L'enveloppe Ruby de `gz`, lancée via un shell, ne reçoit pas le signal d'arrêt | Le serveur est lancé par `gzserver` (nœud ROS) et la fenêtre sans shell intermédiaire : tout s'arrête proprement |
| Une coupure du Wi-Fi a figé la simulation une dizaine de secondes (`Network is unreachable`) | La découverte multicast de Gazebo dépend de l'interface réseau | Le lancement force `GZ_IP=127.0.0.1` (boucle locale) |

## 7. Résultats de validation (première campagne)

Conditions : monde vide et **premier huit, plus grand** (1,5 × 3 m, période 90 s, avant le passage à la chambre et à la
zone de 2 × 2 m), 120 s par essai, retour par la pose vraie (`feedback:=ground_truth`), gains par défaut (gains de
l'article pour l'INH-SMC), saturation « losange », 2026-10-06. Métriques calculées sur la pose vraie.
« — » : essai non réalisé.

| Scénario | INH-SMC : RMSE / max [mm] | FBSMC : RMSE / max [mm] | Kanayama : RMSE / max [mm] | $`P_{avg}`$ INH / FBSMC / Kan. |
|---|---|---|---|---|
| `nominal` | **1,0** / 11,6 | 3,3 / 21,0 | 1,6 / 10,5 | 0,030 / 0,058 / 0,026 |
| `model_mismatch` | 1,1 / 10,2 | — | — | 0,028 / — / — |
| `sensor_noise` | 1,8 / 10,3 | — | — | 0,034 / — / — |
| `actuator_disturbance` | 57,6 / 203 | — | — | 0,070 / — / — |
| `combined` | 5,6 / 19,8 | **4,3** / 19,8 | 20,6 / 38,2 | 0,035 / 0,066 / 0,032 |
| `wind_gust` (20 N) | 147 / 489 | 35,5 / 278 | **31,9** / 242 | 0,214 / 0,083 / 0,028 |

**Lecture :**

1. **Sans perturbation**, l'INH-SMC est le plus précis (1 mm RMS), avec un effort de commande deux fois plus faible
   que la FBSMC. On retrouve la tendance du tableau 1 de l'article (FBSMC : $`P_{avg}`$ 0,097 ; INH-SMC : 0,029).
2. **Erreurs de modèle et bruit de mesure** : l'INH-SMC y est presque insensible (1,1 et 1,8 mm).
3. **Scénario combiné** : les deux SMC restent à environ 5 mm, contre 21 mm pour Kanayama. Les termes robustes
   rejettent bien les perturbations « adaptées », et l'INH-SMC le fait avec environ deux fois moins d'effort que la FBSMC.
4. **Perturbations d'actionneur fortes** (échelon de 0,3 rad/s sur $`\omega`$, retard, dynamique du 1er ordre) :
   l'INH-SMC se dégrade (58 mm RMS). C'est cohérent avec la théorie. Le Théorème 1 ne garantit la robustesse que si
   $`\lvert\kappa_1\varpi\rvert \le \Upsilon_2`$, soit $`\lvert\varpi\rvert \le 0{,}0067`$ m/s² avec les gains de l'article.
   L'échelon sur $`\omega`$ produit environ $`v\,\delta\omega \approx 0{,}03`$ m/s², hors de cette garantie.
5. **Forte poussée** : les deux lois plates souffrent de la singularité $`v = 0`$ (§ 6), surtout l'INH-SMC aux gains
   faibles. La loi de Kanayama, sans singularité, récupère le mieux.

**Pistes ouvertes par ces résultats :**

- **Gains de l'INH-SMC** : régler $`\Upsilon_2`$ selon la borne de perturbation visée, augmenter $`\kappa_2`$ pour accélérer la convergence, et activer la couche limite.
- **Singularité $`v = 0`$** : la traiter, par exemple avec une commande hybride qui bascule vers une loi cinématique quand $`\lvert v\rvert`$ est petit.
- **Campagne complète** : 3 lois × 6 scénarios, 180 s, plusieurs graines aléatoires, puis indice de dégradation (§ 5.4).
- **Robot réel** : identifier le TurtleBot3 (constantes de temps, retard) et recaler les scénarios avant les essais.
