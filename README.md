# Robust Nonlinear Control of a Mobile Robot (TurtleBot3)

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)

Commande **non linéaire robuste** pour le **suivi de trajectoire** d'un robot mobile à entraînement différentiel
(**TurtleBot3 Burger**), de la simulation (ROS 2 + Gazebo) jusqu'au robot réel.

Le projet reproduit et étend la commande **en temps fini par modes glissants sur modèle différentiellement plat**
de Rehman et al. (2025), puis l'évalue face à des perturbations quantifiées et la compare à des lois de référence.

---

## Sommaire

- [Objectifs](#objectifs)
- [Méthode de base : Rehman et al. 2025](#méthode-de-base--rehman-et-al-2025)
- [Notes de reproduction](#notes-de-reproduction)
- [Feuille de route](#feuille-de-route)
- [Environnement](#environnement)
- [Structure du dépôt](#structure-du-dépôt)
- [Documentation](#documentation)
- [Référence](#référence)
- [Licence](#licence)

---

## Objectifs

1. **Reproduire** en simulation (ROS 2 Jazzy, Gazebo, TurtleBot3) la loi de commande robuste de l'article de base.
2. **Comparer** avec une loi de suivi classique (Kanayama et al. 1990) et une SMC plate classique (FBSMC, comparaison de l'article).
3. **Évaluer la robustesse** avec un protocole de perturbations reproductible : erreurs de paramètres, retard,
   dynamique des actionneurs, perturbations additives, glissement, bruit de mesure.
4. **Valider sur le TurtleBot3 réel**, avec les mêmes scénarios et les mêmes métriques (IAE, ISE, RMSE, effort de commande).

## Méthode de base : Rehman et al. 2025

> I. U. Rehman, M. Labbadi, A. Abadi, L. L. Y. Voon, *Finite-Time Control Based on Differential Flatness for Wheeled
> Mobile Robots with Experimental Validation*, arXiv:2512.20229, 2025. — [arXiv](https://arxiv.org/abs/2512.20229)

**1. Modèle plat.** Avec les sorties plates $\Gamma = (x, y)$, le modèle unicycle perturbé s'écrit

$$
\ddot\Gamma = \underbrace{\begin{bmatrix}\cos\theta & -v\sin\theta\\ \sin\theta & v\cos\theta\end{bmatrix}}_{N(\theta, v)}
\begin{bmatrix}\dot v\\ \omega\end{bmatrix} + \varpi ,
$$

et la commande $[\dot v,\ \omega]^\top = N^{-1}[\nu_x,\ \nu_y]^\top$ (valable pour $v \neq 0$) le ramène à deux doubles
intégrateurs perturbés $\ddot\Gamma_i = \nu_i + \varpi_i$, avec $i \in \{x, y\}$. La vitesse $v$ s'obtient en intégrant $\dot v$ (extension dynamique).

**2. Surface intégrale terminale** (erreur $e_i = \Gamma_i - \Gamma_{i,d}$) :

$$
s_i = \kappa_{i1}\, e_i + \kappa_{i2} \int |e_i|^{\Phi_i}\operatorname{sign}(e_i)\,dt, \qquad \Phi_i \in (0{,}5;\ 1)
$$

**3. Variété « hyperplan » non singulière** :

$$
\sigma_i = s_i + \mu_i\, |\dot s_i|^{\beta_i}\operatorname{sign}(\dot s_i), \qquad \mu_i > 0,\ \beta_i > 1
$$

**4. Commande** = terme équivalent + terme de commutation $-\tfrac{1}{\kappa_{i1}}\big(\Upsilon_{i1}\sigma_i + \Upsilon_{i2}\operatorname{sign}(\sigma_i)\big)$.
Les auteurs démontrent une convergence en temps fini en cascade : $\sigma_i$, puis $\dot s_i$, puis $s_i$, puis $e_i$.

**Gains expérimentaux de l'article** (identiques en $x$ et en $y$) :

| $\kappa_{1}$ | $\kappa_{2}$ | $\Phi$ | $\mu$ | $\beta$ | $\Upsilon_{1}$ | $\Upsilon_{2}$ |
|---|---|---|---|---|---|---|
| 3 | 0,1 | 0,95 | 1,14 | 1,28 | 0,04 | 0,02 |

**Résultats expérimentaux rapportés** (TurtleBot3 réel, rafales de vent vers $t = 70$ s), qui servent de cible de comparaison :

| Contrôleur | IAE$_x$ | IAE$_y$ | ISE$_x$ | ISE$_y$ | $P_{avg}$ |
|---|---|---|---|---|---|
| FBSMC | 7,0131 | 6,9040 | 0,9719 | 0,5829 | 0,0967 |
| Proposé (INH-SMC) | 3,8904 | 6,4075 | 0,2465 | 0,3763 | 0,0293 |

## Notes de reproduction

Points relevés à la lecture de l'article, à traiter avant l'implémentation :

- **La trajectoire de référence n'est pas donnée** (seule une figure d'environ 150 s est fournie) : une trajectoire équivalente
  sera définie et documentée.
- **Les équations (20)–(21) imprimées ne sont pas cohérentes avec la preuve du Théorème 1**. Le terme équivalent fait apparaître
  $\dot\Gamma_{i,d}$ (niveau vitesse) alors que $\nu_i$ agit au niveau accélération, et les termes qui compensent $\dot s_i$
  dans $\dot\sigma_i$ manquent. Une loi cohérente avec la preuve sera reconstruite et documentée.
- **La singularité $v = 0$** de $N^{-1}$ et la **saturation des roues** (contrainte en losange
  $|v| + \tfrac{L}{2}|\omega| \le r\,\bar\omega_w$, voir la documentation) doivent être gérées explicitement.
  L'article sature $v$ et $\omega$ indépendamment (0,22 m/s ; 2,84 rad/s).

## Feuille de route

- [x] **Phase 0 — Recherche** : état de l'art, modélisation, choix de la méthode ([`documentation/`](documentation/README.md))
- [x] **Phase 1 — Dépôt** : README, licence, structure
- [ ] **Phase 2 — Simulation ROS 2 / Gazebo** : nœud de commande, générateur de trajectoires, injection de perturbations,
      enregistrement (rosbag2) et calcul des métriques
- [ ] **Phase 3 — Identification** du TurtleBot3 réel (constantes de temps, retard, $r$, $L$)
- [ ] **Phase 4 — Robot réel** : mêmes scénarios, vérité terrain, comparaison simulation/réel
- [ ] **Phase 5 — Rapport**

## Environnement

| Composant | Version |
|---|---|
| OS | Ubuntu 24.04 LTS |
| Middleware | ROS 2 Jazzy |
| Simulateur | Gazebo Harmonic (`ros_gz`) |
| Robot | TurtleBot3 Burger ($r$ = 0,033 m, $L$ = 0,160 m) |

Les instructions d'installation et de lancement seront ajoutées avec la phase 2.

> Le dépôt est destiné à être cloné dans un workspace colcon, par ex. `~/ros2_ws/src/Robust-Nonlinear-Control-of-a-Mobile-Robot`.
> Éviter les chemins contenant des espaces, qui posent problème à colcon/CMake.

## Structure du dépôt

```
Robust-Nonlinear-Control-of-a-Mobile-Robot/
├── documentation/              # Phase 0 : recherche
│   ├── 01_etat_de_l_art.md
│   ├── 02_modelisation_turtlebot3.md
│   ├── 03_strategies_de_commande.md
│   ├── 04_plan_de_travail.md
│   ├── references.bib
│   └── papers/                 # PDF non versionnés
├── README.md
└── LICENSE
```

Les paquets ROS 2 (`src/`), les scripts d'analyse et les résultats seront ajoutés à partir de la phase 2.

## Documentation

| Document | Contenu |
|---|---|
| [État de l'art](documentation/01_etat_de_l_art.md) | Panorama des commandes non linéaires robustes pour robots mobiles et travaux validés sur TurtleBot3 |
| [Modélisation du TurtleBot3](documentation/02_modelisation_turtlebot3.md) | Paramètres officiels, modèles cinématique / d'erreur / dynamique, saturation, incertitudes |
| [Stratégies de commande](documentation/03_strategies_de_commande.md) | Lois candidates, comparaison, décision |
| [Plan de travail](documentation/04_plan_de_travail.md) | Trajectoires de test, scénarios de perturbation, métriques |

## Référence

```bibtex
@misc{Rehman2025,
  author        = {Rehman, Imtiaz Ur and Labbadi, Moussa and Abadi, Amine and Voon, Lew Lew Yan},
  title         = {Finite-Time Control Based on Differential Flatness for Wheeled Mobile Robots with Experimental Validation},
  year          = {2025},
  eprint        = {2512.20229},
  archivePrefix = {arXiv}
}
```

## Licence

Code distribué sous licence [MIT](LICENSE). Les articles cités restent la propriété de leurs auteurs et éditeurs
et ne sont pas redistribués dans ce dépôt.
