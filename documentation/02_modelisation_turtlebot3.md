# 02 — Modélisation du TurtleBot3

> Objectif : rassembler **tous les modèles et paramètres** nécessaires à la synthèse des lois de commande
> et à la simulation : modèle cinématique, modèle d'erreur de suivi, modèles dynamiques, contraintes
> d'actionneurs et sources d'incertitude propres au TurtleBot3.
>
> Sources des paramètres : [e-Manual ROBOTIS](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/),
> dépôt [`ROBOTIS-GIT/turtlebot3`](https://github.com/ROBOTIS-GIT/turtlebot3) (branche `humble` : fichiers `param/*.yaml` et URDF),
> firmware [`OpenCR`](https://github.com/ROBOTIS-GIT/OpenCR) (`turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp`),
> [`turtlebot3_simulations`](https://github.com/ROBOTIS-GIT/turtlebot3_simulations) (`model.sdf`).
> Valeurs relevées le 2026-10-06.

---

## 1. Paramètres de la plateforme

### 1.1 Fiche technique officielle

| Grandeur | Burger | Waffle Pi |
|---|---|---|
| Vitesse linéaire max (nominale) | 0,22 m/s | 0,26 m/s |
| Vitesse angulaire max (nominale) | 2,84 rad/s | 1,82 rad/s |
| Charge utile max | 15 kg | 30 kg |
| Dimensions (L × l × H) | 138 × 178 × 192 mm | 281 × 306 × 141 mm |
| Masse totale | ≈ 1 kg | ≈ 1,8 kg |
| Actionneurs | 2 × Dynamixel **XL430-W250** | 2 × Dynamixel **XM430-W210** |
| Calculateur embarqué | Raspberry Pi 4 | Raspberry Pi 4 |
| Microcontrôleur | OpenCR (ARM Cortex-M7, 216 MHz) | OpenCR |
| Capteurs | LiDAR 360° LDS-02, IMU 6 axes | LiDAR LDS-02, IMU 6 axes, caméra RPi v2.1 |
| Batterie | LiPo 11,1 V, 1800 mAh | LiPo 11,1 V, 1800 mAh |

### 1.2 Paramètres géométriques et inertiels (code source ROBOTIS)

| Paramètre | Symbole | Burger | Waffle / Waffle Pi | Source |
|---|---|---|---|---|
| Rayon de roue | $r$ | 0,033 m | 0,033 m | `param/*.yaml`, firmware |
| Entraxe des roues | $L$ (= $2b$) | 0,160 m | 0,287 m | `param/*.yaml`, firmware |
| Rayon de braquage (firmware) | $L/2$ | 0,080 m | 0,1435 m | firmware |
| Rayon d'encombrement | — | 0,105 m | 0,220 m | firmware |
| Vitesse max roue (firmware) | — | 61 tr/min | 77 tr/min | firmware |
| Masse châssis (`base_link`, URDF) | $m_c$ | 0,826 kg | 1,373 kg | URDF |
| Masse d'une roue (URDF) | $m_w$ | 0,0285 kg | 0,0285 kg | URDF |
| Inertie châssis autour de $z$ (URDF) | $I_{zz}$ | 2,01·10⁻³ kg·m² | 1,46·10⁻² kg·m² | URDF |
| Inertie roue autour de l'axe (URDF) | $I_w$ | 2,07·10⁻⁵ kg·m² | 2,07·10⁻⁵ kg·m² | URDF |

> ⚠️ Les valeurs inertielles de l'URDF sont **approximatives** (calculées par CAO). Elles suffisent pour la
> simulation, mais les paramètres utiles à la commande devront être **identifiés expérimentalement** (§ 5).

### 1.3 Actionneurs : conséquence directe sur l'architecture de commande

| | XL430-W250 (Burger) | XM430-W210 (Waffle Pi) |
|---|---|---|
| Réducteur | 258,5 : 1 | 212,6 : 1 |
| Couple de calage | 1,4 N·m (11,1 V) | 3,0 N·m (12 V) |
| Vitesse à vide | 57 tr/min (11,1 V) | 77 tr/min (12 V) |
| Résolution codeur | 4096 impulsions/tr | 4096 impulsions/tr |
| Modes de fonctionnement | vitesse (1), position (3), position étendue (4), **PWM (16)** | **courant/couple (0)**, vitesse (1), position (3, 4, 5), PWM (16) |
| Boucle de vitesse interne | PI (gains par défaut $K_I$ = 1000, $K_P$ = 100 en unités registre) | PI |

**Point clé :** le XL430 du **Burger n'a pas de mode couple**. Le firmware OpenCR pilote les roues en
**mode vitesse**, et le robot reçoit des consignes $(v, \omega)$ via le topic `/cmd_vel`.
Conséquences pour le projet :

1. La **commande naturelle** est une commande **cinématique** (sorties $v, \omega$) ;
   la dynamique des moteurs est cachée derrière la boucle PI interne des Dynamixel.
2. Une commande « dynamique » en couple (Fierro & Lewis 1997, Fukao 2000…) n'est réalisable sur le Burger
   qu'en mode PWM, ce qui impose de **modifier le firmware OpenCR**. Elle est plus accessible sur le Waffle Pi (mode courant).
3. Le modèle dynamique le plus pertinent pour le TurtleBot3 est donc le **modèle dynamique à entrées vitesse**
   (Martins et al. 2008, § 4.2), qui décrit justement la réponse du robot à une consigne de vitesse.

---

## 2. Modèle cinématique (unicycle)

### 2.1 Équations

État : pose $q = [x,\ y,\ \theta]^\top$ dans le repère monde ; entrées : vitesse linéaire $v$ et angulaire $\omega$.

$$
\dot x = v\cos\theta,\qquad
\dot y = v\sin\theta,\qquad
\dot\theta = \omega
$$

Contrainte non holonome (roulement sans glissement latéral) :

$$
\dot x \sin\theta - \dot y \cos\theta = 0
$$

### 2.2 Relation avec les vitesses des roues

Avec $\omega_R, \omega_L$ les vitesses angulaires des roues droite et gauche :

$$
v = \frac{r}{2}(\omega_R + \omega_L), \qquad \omega = \frac{r}{L}(\omega_R - \omega_L)
$$

$$
\omega_R = \frac{v + \tfrac{L}{2}\omega}{r}, \qquad \omega_L = \frac{v - \tfrac{L}{2}\omega}{r}
$$

### 2.3 Contraintes d'entrée : le « losange » des vitesses admissibles

La saturation porte sur **chaque roue** : $|\omega_{R}|, |\omega_{L}| \le \bar\omega_w$.
Dans le plan $(v,\omega)$, cela donne un domaine admissible en **losange** :

$$
|v| + \frac{L}{2}\,|\omega| \;\le\; r\,\bar\omega_w = \bar v
$$

| | Burger | Waffle / Waffle Pi |
|---|---|---|
| $\bar\omega_w$ (firmware) | 61 tr/min = 6,39 rad/s | 77 tr/min = 8,06 rad/s |
| $\bar v = r\,\bar\omega_w$ | **0,211 m/s** | **0,266 m/s** |
| $\bar\omega = \bar v / (L/2)$ (à $v = 0$) | **2,63 rad/s** | **1,85 rad/s** |
| Contrainte | $\lvert v\rvert + 0{,}080\,\lvert\omega\rvert \le 0{,}211$ | $\lvert v\rvert + 0{,}1435\,\lvert\omega\rvert \le 0{,}266$ |

> ⚠️ **On ne peut pas avoir simultanément $v_{\max}$ et $\omega_{\max}$.** Une loi de commande qui sature
> $v$ et $\omega$ indépendamment (boîte rectangulaire) produira des consignes **irréalisables**. Les valeurs
> « 0,22 m/s / 2,84 rad/s » de la fiche technique sont des valeurs nominales ; le firmware
> calcule ses propres limites à partir de 61 tr/min.
> → La gestion de cette saturation (mise à l'échelle des consignes, MPC avec contraintes, lois à
> saturation bornée type Lee et al. 2001) est un **critère de robustesse à part entière** du projet.

### 2.4 Propriétés structurelles importantes

- **Commandable** (le crochet de Lie des deux champs de vecteurs engendre la direction latérale), mais…
- **Théorème de Brockett (1983)** : il n'existe **aucune loi de retour d'état continue et invariante dans le temps**
  qui stabilise asymptotiquement une posture fixe. Conséquences :
  - **stabilisation de posture** → lois variant dans le temps (Samson 1995 ; Zuyev et al. 2026 sur TurtleBot3),
    discontinues, ou en coordonnées polaires ;
  - **suivi de trajectoire** → pas d'obstruction tant que la référence est « persistante » ($v_r \not\to 0$) :
    c'est le problème principal de ce projet.
- **Platitude différentielle** : les sorties plates sont $(x, y)$ ; toute trajectoire $(x_r(t), y_r(t))$ deux fois
  dérivable définit $v_r, \omega_r$ (utilisé par Oriolo et al. 2002, Rehman et al. 2025).

---

## 3. Modèle d'erreur de suivi (Kanayama et al. 1990)

### 3.1 Trajectoire de référence

Un robot virtuel génère $q_r = [x_r, y_r, \theta_r]^\top$ avec les mêmes équations cinématiques et des entrées
$(v_r, \omega_r)$. Pour une trajectoire plate $(x_r(t), y_r(t))$ :

$$
v_r = \sqrt{\dot x_r^2 + \dot y_r^2}, \qquad
\theta_r = \operatorname{atan2}(\dot y_r, \dot x_r), \qquad
\omega_r = \frac{\dot x_r \ddot y_r - \dot y_r \ddot x_r}{\dot x_r^2 + \dot y_r^2}
$$

### 3.2 Erreur exprimée dans le repère du robot

$$
\begin{bmatrix} e_1 \\ e_2 \\ e_3 \end{bmatrix}
=
\begin{bmatrix} \cos\theta & \sin\theta & 0 \\ -\sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix}
\begin{bmatrix} x_r - x \\ y_r - y \\ \theta_r - \theta \end{bmatrix}
$$

($e_1$ : erreur longitudinale, $e_2$ : erreur latérale, $e_3$ : erreur d'orientation — à normaliser dans $]-\pi, \pi]$.)

### 3.3 Dynamique de l'erreur

$$
\begin{aligned}
\dot e_1 &= \omega\, e_2 - v + v_r \cos e_3 \\
\dot e_2 &= -\omega\, e_1 + v_r \sin e_3 \\
\dot e_3 &= \omega_r - \omega
\end{aligned}
$$

C'est **le modèle de base de quasiment toutes les lois de la littérature** (Lyapunov, backstepping,
modes glissants, MPC sur modèle d'erreur).

### 3.4 Exemple : loi de Kanayama (référence de comparaison)

$$
v = v_r \cos e_3 + k_x e_1, \qquad
\omega = \omega_r + v_r\,(k_y e_2 + k_\theta \sin e_3), \qquad k_x, k_y, k_\theta > 0
$$

Avec la fonction de Lyapunov $V = \tfrac12(e_1^2 + e_2^2) + \tfrac{1}{k_y}(1 - \cos e_3)$ :

$$
\dot V = -k_x e_1^2 - \frac{v_r k_\theta}{k_y}\sin^2 e_3 \;\le\; 0 \quad (v_r > 0)
$$

La convergence asymptotique de $e_2$ s'obtient par le lemme de Barbalat sous condition d'excitation persistante
($v_r$ ou $\omega_r$ ne tendant pas vers 0). Cette loi sert de **ligne de base** pour mesurer l'apport des lois robustes.

---

## 4. Modèles dynamiques

### 4.1 Modèle de Lagrange (entrées en couple)

Pour un robot à entraînement différentiel dont le centre de masse est sur l'axe des roues ($d = 0$),
en négligeant les inerties des roues :

$$
m\,\dot v = \frac{1}{r}(\tau_R + \tau_L) - f_v(v) + \delta_v, \qquad
I\,\dot\omega = \frac{L}{2r}(\tau_R - \tau_L) - f_\omega(\omega) + \delta_\omega
$$

$m$ : masse totale, $I$ : inertie autour de l'axe vertical, $f_v, f_\omega$ : frottements, $\delta$ : perturbations.
La forme générale $\bar M\dot\nu + \bar V(\dot q)\nu + \bar F(\nu) + \bar\tau_d = \bar B\tau$ (Fierro & Lewis 1997)
ajoute les termes de Coriolis lorsque $d \neq 0$.
→ **Pertinent pour l'étude théorique et le Waffle Pi**, peu exploitable directement sur le Burger (pas de mode couple).

### 4.2 Modèle dynamique à entrées vitesse (Martins et al. 2008) — **recommandé pour le TurtleBot3**

Les entrées sont les **consignes** $(v_{ref}, \omega_{ref})$ envoyées au robot (= `/cmd_vel`),
les sorties sont les vitesses réellement atteintes $(v, \omega)$ :

$$
\begin{aligned}
\dot v &= \frac{\theta_3}{\theta_1}\,\omega^2 - \frac{\theta_4}{\theta_1}\,v + \frac{1}{\theta_1}\,v_{ref} \\
\dot\omega &= -\frac{\theta_5}{\theta_2}\,v\,\omega - \frac{\theta_6}{\theta_2}\,\omega + \frac{1}{\theta_2}\,\omega_{ref}
\end{aligned}
$$

Propriétés : **linéaire en les paramètres** $\theta = [\theta_1 \dots \theta_6]^\top$
(⇒ identification par moindres carrés et commande adaptative directe), matrice d'inertie
$H = \operatorname{diag}(\theta_1, \theta_2)$ symétrique définie positive.

**Approximation au premier ordre** (souvent suffisante en pratique, termes croisés négligés) :

$$
\tau_v\,\dot v = -v + K_v\,v_{ref}, \qquad \tau_\omega\,\dot\omega = -\omega + K_\omega\,\omega_{ref}
$$

→ Architecture en **cascade** : boucle externe cinématique robuste $\Rightarrow (v_c, \omega_c)$, puis
compensateur dynamique (éventuellement adaptatif) $\Rightarrow (v_{ref}, \omega_{ref})$.

---

## 5. Sources d'incertitude et de perturbation (spécifiques au TurtleBot3)

La « robustesse » du projet doit être définie **par rapport à des incertitudes concrètes**.
Modèle perturbé générique, utile pour la synthèse :

$$
\dot q = \begin{bmatrix}\cos\theta & 0\\ \sin\theta & 0 \\ 0 & 1\end{bmatrix}
\left(\begin{bmatrix} v \\ \omega \end{bmatrix} + \begin{bmatrix} \delta_v(t) \\ \delta_\omega(t) \end{bmatrix}\right)
+ \begin{bmatrix} -\sin\theta \\ \cos\theta \\ 0 \end{bmatrix} \delta_\perp(t)
$$

- $\delta_v, \delta_\omega$ : perturbations **adaptées** (*matched*) — erreurs de paramètres, dynamique d'actionneur, glissement longitudinal ;
- $\delta_\perp$ : perturbation **non adaptée** (*unmatched*) — glissement latéral, poussée externe — qui ne peut pas être
  compensée directement (le robot ne peut pas se déplacer latéralement).

| Source | Effet | Type | Ordre de grandeur / comment l'émuler |
|---|---|---|---|
| Erreur sur $r$ (usure, pression, charge) | facteur d'échelle sur $v$ | adaptée, paramétrique | ±2 à 10 % ; changer $r$ dans le modèle de simulation |
| Erreur sur $L$ (contact roue/sol réel) | facteur d'échelle sur $\omega$ | adaptée, paramétrique | ±5 à 10 % |
| Dynamique des Dynamixel + PI interne | retard du 1er ordre sur $(v, \omega)$ | adaptée, dynamique non modélisée | constante de temps à identifier (échelons de `/cmd_vel`) |
| Latence ROS 2 / DDS, Wi-Fi | retard pur sur la commande et la mesure | non modélisée | 10–100 ms ; tampon FIFO dans la simulation |
| Saturation des roues | losange § 2.3 | non-linéarité d'entrée | toujours active sur le robot réel |
| Glissement (sol lisse, accélérations) | $v, \omega$ effectifs ≠ commandés | adaptée + non adaptée | voir Wang & Low 2008, Burghi et al. 2024 |
| Charge utile / batterie | modification des $\theta_i$, couple disponible | paramétrique | masse ajoutée, essais à batterie faible |
| Bruit et dérive d'odométrie | erreur sur la pose mesurée | mesure | bruit gaussien + dérive ; vérité terrain par capture de mouvement |
| Quantification / échantillonnage | commande discrète (10–50 Hz) | numérique | discrétiser le contrôleur dès la simulation |

> ⚠️ **Piège de la simulation Gazebo** : dans le `model.sdf` officiel, le frottement des roues est
> $\mu = \mu_2 = 10^5$ (adhérence quasi parfaite) et le plugin `diff_drive` tourne à **30 Hz**
> (couple max 20 N·m, accélération max 1,0 rad/s²). Le robot simulé est donc **beaucoup plus idéal** que le réel :
> il faut **injecter les perturbations volontairement** (bruit, erreurs de paramètres, glissement, retards) pour évaluer la robustesse.
> Bruits simulés par défaut : gyroscope σ = 2·10⁻⁴ rad/s, accéléromètre σ = 1,7·10⁻² m/s² (IMU à 200 Hz), LiDAR σ = 0,01 m (5 Hz).

---

## 6. Mesure de l'état sur le robot réel

| Source | Données | Fréquence typique | Remarque |
|---|---|---|---|
| Odométrie roues + IMU (`/odom`) | $x, y, \theta, v, \omega$ | ~ 30 Hz | dérive cumulative ; le cap peut être fusionné avec le gyroscope (`use_imu: true`) |
| IMU (`/imu`) | $\omega$ (gyro), accélérations | jusqu'à ~ 200 Hz | mesure directe de $\omega$, utile pour un observateur |
| LiDAR + carte (AMCL / SLAM) | pose globale | 5 Hz (LDS-02) | corrige la dérive, mais lent et bruité |
| Système de capture de mouvement (si disponible) | pose « vérité terrain » | 100 Hz + | **indispensable pour quantifier honnêtement l'erreur de suivi** |

> Évaluer un contrôleur uniquement avec `/odom` mesure l'erreur **par rapport à l'odométrie**, pas l'erreur réelle :
> le glissement est alors invisible. Prévoir une vérité terrain (capture de mouvement, marqueurs ArUco + caméra plafond,
> ou au minimum AMCL) pour la phase réelle.

---

## 7. Protocole d'identification proposé (avant la phase réelle)

1. **Échelons de `/cmd_vel`** sur $v$ seul puis $\omega$ seul (plusieurs amplitudes, robot sur sol réel)
   → constantes de temps $\tau_v, \tau_\omega$, gains statiques $K_v, K_\omega$, retard pur.
2. **Trajectoires riches** (sinus, chirp, combinaisons $v$/$\omega$) → identification des $\theta_1 \dots \theta_6$
   du modèle de Martins par moindres carrés (modèle linéaire en les paramètres).
3. **Étalonnage odométrique** de $r$ et $L$ (test du carré UMBmark, `[Borenstein1996]`) pour séparer erreurs
   systématiques et non systématiques.
4. **Validation croisée** sur un jeu de données non utilisé pour l'identification.
5. Reporter les paramètres identifiés dans le modèle de simulation → réduction de l'écart simulation/réel.
