# 04 — Plan de travail et protocole d'évaluation

> Feuille de route du projet, de la recherche bibliographique à l'implémentation sur le TurtleBot3 réel,
> et **protocole commun** (trajectoires, perturbations, métriques) pour comparer les lois de
> [`03_strategies_de_commande.md`](03_strategies_de_commande.md).

---

## 1. Phases du projet

| Phase | Contenu | Livrables | Statut |
|---|---|---|---|
| **0. Recherche** | État de l'art, modélisation, choix des lois | dossier `documentation/` | ✅ fait |
| **1. Dépôt** | `README.md` du projet, dépôt GitHub, structure du code, licence | dépôt initialisé | ✅ fait |
| **2. Simulation « modèle »** | Python (NumPy/SciPy) : unicycle + perturbations + saturation ; implémentation C0 → C1 → C2 (→ C3) ; réglage des gains ; premières comparaisons | scripts + figures + tableau des métriques | à faire |
| **3. Simulation ROS 2 / Gazebo** | Nœud ROS 2 de suivi (`/odom` → `/cmd_vel`), TurtleBot3 dans Gazebo, injection de perturbations (bruit, retard, erreurs de paramètres) | paquet ROS 2 + rosbags + figures | ✅ fait ([`05_simulation.md`](05_simulation.md)) |
| **4. Identification** | Protocole de `02` § 7 sur le robot réel : constantes de temps, retard, $r$, $L$, zones mortes | paramètres identifiés, modèle de simulation recalé | à faire |
| **5. Robot réel** | Mêmes lois et mêmes scénarios sur TurtleBot3 ; vérité terrain (mocap ou AMCL) | vidéos, rosbags, comparaison simulation/réel | à faire |
| **6. Rédaction** | Rapport / article : preuves, résultats, discussion | rapport final | à faire |

**Pile logicielle envisagée** : Ubuntu + ROS 2 `[Macenski2022]` (Humble, ou Jazzy selon la version supportée par l'image du robot),
`turtlebot3`, `turtlebot3_simulations`, Python (`rclpy`) pour démarrer puis C++ (`rclcpp`) si la fréquence l'exige,
CasADi pour le NMPC, `rosbag2` pour l'enregistrement, Matplotlib pour les figures.

---

## 2. Trajectoires de référence

Les références respectent les limites du robot **avec marge** : $v_r \le 0{,}15$ m/s et
$v_r + \tfrac{L}{2}|\omega_r| \le 0{,}7\,\bar v$ (Burger : $\le 0{,}15$ m/s) pour laisser au contrôleur une réserve de commande.

| ID | Trajectoire | Paramétrage indicatif | Ce qu'elle teste |
|---|---|---|---|
| T1 | Cercle | $x = R\cos(\Omega t),\ y = R\sin(\Omega t)$, $R = 1$ m, $\Omega = 0{,}1$ rad/s ⇒ $v_r = 0{,}1$ m/s | régime permanent, courbure constante |
| T2 | Huit (lemniscate de Gerono) | $x = A\sin(\Omega t),\ y = \tfrac{A}{2}\sin(2\Omega t)$, $A = 1$ m, $\Omega \approx 0{,}1$ rad/s | courbure variable, changement de sens de rotation |
| T3 | Lissajous 2:3 | $x = 1{,}2\sin(2\Omega t),\ y = 0{,}8\sin(3\Omega t)$, $\Omega = 0{,}04$ rad/s ⇒ $v_r \in [0{,}041;\ 0{,}136]$ m/s, période 157 s | courbure riche, vitesse jamais nulle |
| T4 | Carré à coins arrondis | côtés de 1,5 m, rayons 0,2 m | transitoires, saturation en virage |
| T5 | Erreur initiale importante | T1 avec décalage 0,5 m et 90° | convergence « grande erreur », saturation |
| T6 | Stress : Lissajous de `[Sawarkar2026]` ralentie (¹) | $x = 2{,}2 + 1{,}8\sin(0{,}023\pi t),\ y = 1{,}5 + 0{,}95\cos(0{,}015\pi t)$ | **quasi-arrêts** ($v_r$ min ≈ 0,003 m/s) et pics $\lvert\omega_r\rvert$ ≈ 3,2 rad/s ⇒ **sort volontairement du losange** : teste la saturation et les singularités en $v_r \to 0$ |

Vérification numérique (Burger, limite avec marge 0,148 m/s) : max de $v_r + \tfrac{L}{2}|\omega_r|$ = 0,108 (T1), 0,142 (T2),
0,136 (T3), **0,261 (T6)**.

> (¹) Avec les coefficients tels qu'imprimés dans `[Sawarkar2026]` ($0{,}23\pi$ et $0{,}15\pi$), la vitesse de référence
> atteindrait ≈ 1,3 m/s, ce qui contredit le $|v| \le 0{,}2$ m/s annoncé par les auteurs : une mise à l'échelle
> temporelle n'est probablement pas précisée. On divise donc les pulsations par 10.
>
> Vérifier numériquement, pour chaque trajectoire, que $v_r(t)$ et $\omega_r(t)$ restent dans le losange
> (le script de génération doit l'assurer automatiquement).

---

## 3. Scénarios de perturbation

Les mêmes scénarios sont appliqués **en simulation** (injection logicielle) et, autant que possible, **sur le robot réel**.

| ID | Perturbation | Simulation | Robot réel |
|---|---|---|---|
| P0 | Aucune (nominal) | modèle parfait | conditions normales |
| P1 | Erreurs paramétriques | $r$ réel = $r$ modèle × (1 ± 0,05) ; $L$ réel = $L$ modèle × (1 ± 0,10) | modifier $r$, $L$ dans le contrôleur |
| P2 | Dynamique d'actionneur | 1er ordre $\tau = 0{,}1\text{–}0{,}3$ s sur $(v, \omega)$ | intrinsèque |
| P3 | Retard | 50 puis 100 ms sur la commande | retard artificiel dans le nœud |
| P4 | Perturbation additive | $\delta_v = 0{,}02 + 0{,}03\sin(0{,}5t)$ m/s, échelon $\delta_\omega = 0{,}2$ rad/s à $t = 20$ s | poussée, câble tendu, pente |
| P5 | Glissement | $\delta_\perp$ aléatoire borné (≈ 0,02 m/s) + glissement longitudinal 5–10 % | sol lisse / revêtements variés |
| P6 | Bruit de mesure | $\sigma_{xy} = 5$ mm, $\sigma_\theta = 0{,}01$ rad | intrinsèque |
| P7 | Variation de charge | modèle dynamique avec masse + 1 kg | charge de 0,5–1 kg sur le robot |
| P8 | Combinaison | P1 + P2 + P3 + P6 | conditions réelles |

---

## 4. Métriques

Erreur de position $e_p(t) = \sqrt{(x - x_r)^2 + (y - y_r)^2}$, erreur d'orientation $e_\theta = \operatorname{wrap}(\theta_r - \theta)$,
sur $N$ échantillons de période $T_s$.

| Métrique | Définition | Mesure |
|---|---|---|
| RMSE position | $\sqrt{\tfrac{1}{N}\sum_k e_p(k)^2}$ | précision globale |
| Erreur max | $\max_k e_p(k)$ (après transitoire pour T1–T4) | pire cas |
| IAE / ISE | $\sum_k \lvert e_p(k)\rvert\,T_s$ / $\sum_k e_p(k)^2\,T_s$ | métriques de `[Rehman2025]` |
| Erreur en régime établi | moyenne de $e_p$ sur les 20 % finaux | biais résiduel |
| Temps de convergence | premier instant où $e_p < 2$ cm durablement | rapidité (T5) |
| Effort de commande | $\sum_k (v_k^2 + \omega_k^2)\,T_s$ | énergie |
| Variation totale (*chattering*) | $\sum_k \lvert u_{k+1} - u_k\rvert$ | régularité de la commande |
| Taux de saturation | % d'échantillons où la contrainte losange est active | marge de commande |
| Temps de calcul | moyenne et max par itération | faisabilité temps réel |
| Indice de dégradation | $\text{RMSE}_{P_i} / \text{RMSE}_{P_0}$ | **robustesse** (≈ 1 = insensible) |

Chaque essai réel est répété **au moins 3 fois** ; on rapporte moyenne et écart-type.

---

## 5. Risques identifiés et parades

| Risque | Parade |
|---|---|
| Chattering des SMC incompatible avec les Dynamixel | couche limite, super-twisting, filtrage ; mesurer la variation totale |
| Odométrie trompeuse (glissement invisible) | vérité terrain : capture de mouvement, ou AMCL + carte ; à défaut, marqueurs au sol |
| Latence Wi-Fi entre PC et robot | exécuter le contrôleur sur le Raspberry Pi, ou réseau dédié ; mesurer la latence |
| Écart simulation/réel (Gazebo trop idéal) | identification (phase 4), injection des perturbations dès la phase 2 |
| NMPC trop lent sur Raspberry Pi 4 | exécution sur PC distant, horizon réduit, acados |
| Singularité de certaines lois ($v_r \to 0$, dénominateurs) | trajectoires persistantes, protections numériques, tests unitaires |
