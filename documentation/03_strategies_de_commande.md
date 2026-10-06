# 03 — Stratégies de commande candidates et choix pour le projet

> Ce document traduit l'état de l'art ([`01_etat_de_l_art.md`](01_etat_de_l_art.md)) en **lois concrètes**
> à implémenter, toutes écrites sur le modèle d'erreur de [`02_modelisation_turtlebot3.md`](02_modelisation_turtlebot3.md) § 3.
> Les lois robustes ci-dessous sont des **points de départ** issus de la littérature : leur preuve complète
> (conditions sur les gains, domaine de validité) fait partie du travail de conception du projet.

Rappel du modèle d'erreur avec perturbations *matched* $\delta_v, \delta_\omega$ (vitesses réelles $= v + \delta_v$, $\omega + \delta_\omega$) :

$$
\begin{aligned}
\dot e_1 &= (\omega + \delta_\omega)\, e_2 - (v + \delta_v) + v_r \cos e_3 \\
\dot e_2 &= -(\omega + \delta_\omega)\, e_1 + v_r \sin e_3 \\
\dot e_3 &= \omega_r - (\omega + \delta_\omega)
\end{aligned}
$$

---

## 1. Architecture générale

```
 trajectoire        ┌──────────────────┐ (v_c, ω_c) ┌──────────────┐ (v_cmd, ω_cmd) ┌───────────────────┐
 de référence ─────▶│ loi de suivi      │───────────▶│ saturation   │──── /cmd_vel ──▶│ OpenCR + Dynamixel │
 (x_r, y_r, v_r, ω_r)│ (cinématique      │            │ « losange »  │                 │ (PI de vitesse)    │
                    │  robuste)         │            └──────────────┘                 └─────────┬─────────┘
                    └────────▲─────────┘                                                       │
                             │  (x, y, θ)   ┌───────────────────────────────┐                   │
                             └──────────────│ estimation d'état             │◀──── /odom, /imu ─┘
                                            │ (odométrie, AMCL, mocap, ESO) │
                                            └───────────────────────────────┘
```

- **Boucle externe** (ce projet) : loi de suivi cinématique robuste, 20–50 Hz, nœud ROS 2.
- **Boucle interne** (existante) : PI de vitesse des Dynamixel dans le firmware OpenCR — vue comme une **dynamique
  non modélisée** à laquelle la boucle externe doit être robuste.
- **Option** : compensateur dynamique adaptatif sur les consignes de vitesse (modèle de Martins, `02` § 4.2) entre la
  loi de suivi et la saturation.

### Saturation dans le losange (à appliquer à toutes les lois sauf le MPC)

Calculer les vitesses de roues $\omega_R, \omega_L$ ; si $m = \max(|\omega_R|, |\omega_L|) > \bar\omega_w$,
multiplier $(v, \omega)$ par $\bar\omega_w / m$. Cette mise à l'échelle **conserve la courbure** $\omega / v$
(le robot garde la bonne direction) contrairement à une saturation indépendante de $v$ et $\omega$.

---

## 2. C0 — Loi de Kanayama (ligne de base)

$$
v = v_r \cos e_3 + k_x e_1, \qquad \omega = \omega_r + v_r (k_y e_2 + k_\theta \sin e_3)
$$

- Stabilité : Lyapunov (voir `02` § 3.4). **Aucune robustesse explicite** : en présence de $\delta_v, \delta_\omega$,
  l'erreur reste bornée (proportionnellement à la perturbation) mais ne converge pas vers 0.
- Rôle : **référence** pour quantifier l'apport des lois robustes.
- Réglage typique (à affiner) : $k_x \approx 1\ \text{s}^{-1}$, $k_y \approx 5\text{–}25\ \text{m}^{-2}$, $k_\theta \approx 2\text{–}5\ \text{m}^{-1}$.

---

## 3. C1 — Modes glissants cinématiques (SMC)

### 3.1 Surfaces de glissement

Inspirées de `[Yang1999]` (version cinématique) :

$$
s_1 = e_1, \qquad s_2 = e_3 + \arctan(k_0\, v_r\, e_2), \qquad k_0 > 0
$$

**Sur la surface** ($s_1 = s_2 = 0$) : $e_3 = -\arctan(k_0 v_r e_2)$ et

$$
\dot e_2 = v_r \sin e_3 = -\frac{k_0\, v_r^2\, e_2}{\sqrt{1 + (k_0 v_r e_2)^2}} \;\Rightarrow\; e_2 \to 0 \text{ si } v_r \not\to 0, \text{ puis } e_3 \to 0.
$$

### 3.2 Loi de commande (loi d'atteinte « exponentielle + constante »)

En notant $\alpha = \dfrac{k_0}{1 + (k_0 v_r e_2)^2}$ :

$$
v = \omega\, e_2 + v_r \cos e_3 + Q_1 s_1 + P_1 \operatorname{sat}\!\left(\frac{s_1}{\phi_1}\right)
$$

$$
\omega = \frac{\omega_r + \alpha\,\dot v_r\, e_2 + \alpha\, v_r^2 \sin e_3 + Q_2 s_2 + P_2 \operatorname{sat}\!\left(\frac{s_2}{\phi_2}\right)}{1 + \alpha\, v_r\, e_1}
$$

($\omega$ est calculé d'abord, puis injecté dans $v$.) On obtient $\dot s_i = -Q_i s_i - P_i \operatorname{sat}(s_i/\phi_i) + \Delta_i$
où $\Delta_i$ regroupe les perturbations : la condition d'atteinte est $P_i > \sup |\Delta_i|$.

**Points d'attention à traiter en conception :**
- le dénominateur $1 + \alpha v_r e_1$ doit rester éloigné de 0 (borner $e_1$ via une initialisation raisonnable,
  ou saturer le terme) ;
- $\operatorname{sat}(\cdot/\phi)$ (couche limite) remplace $\operatorname{sign}(\cdot)$ : on perd la convergence exacte
  (erreur bornée dans une couche d'épaisseur $\sim\phi$) mais on supprime le *chattering* ;
- robustesse garantie contre les perturbations **matched** uniquement.

### 3.3 C1-ST — Variante super-twisting (continue, recommandée)

Remplacer le terme $P_i \operatorname{sat}(s_i/\phi_i)$ par l'algorithme super-twisting `[Levant2003]` :

$$
u_{st,i} = \lambda_i |s_i|^{1/2} \operatorname{sign}(s_i) + \xi_i, \qquad \dot\xi_i = \beta_i \operatorname{sign}(s_i)
$$

Commande **continue**, convergence en temps fini vers $s_i = 0$ pour des perturbations à **dérivée bornée** —
bien adaptée à des actionneurs en mode vitesse. Variantes plus avancées : NTSM `[Feng2002]`, INH-SMC
`[Rehman2025]` (validée sur TurtleBot3).

---

## 4. C2 — Loi nominale + observateur d'état étendu (ADRC / ESO)

Idée `[Han2009]`, `[Chen2016]` : regrouper incertitudes et perturbations dans un terme $d_i$ estimé en ligne.

**Canaux compensables** (perturbations *matched*) :

$$
\dot e_1 = \underbrace{\omega e_2 + v_r \cos e_3}_{f_1} - v + d_1, \qquad
\dot e_3 = \underbrace{\omega_r}_{f_3} - \omega + d_3
$$

**ESO linéaire** pour chaque canal $i \in \{1, 3\}$ (états estimés $\hat e_i$, $\hat d_i$) :

$$
\dot{\hat e}_i = f_i - u_i + \hat d_i + l_{1}(e_i - \hat e_i), \qquad
\dot{\hat d}_i = l_{2}(e_i - \hat e_i), \qquad u_1 = v,\ u_3 = \omega
$$

Paramétrage par bande passante `[Gao2003]` : $l_1 = 2\omega_o$, $l_2 = \omega_o^2$ (un seul réglage : $\omega_o$,
borné par la fréquence d'échantillonnage et le bruit).

**Commande composite :**

$$
v = v_{C0} + \hat d_1, \qquad \omega = \omega_{C0} + \hat d_3
$$

(où $v_{C0}, \omega_{C0}$ sont la loi de Kanayama, ou une loi de backstepping.)

- L'erreur latérale $e_2$ (perturbation **non adaptée**) n'est pas compensée directement : elle est corrigée via $\omega$
  par le terme $v_r k_y e_2$ de la loi nominale.
- Avantages : pas de *chattering*, estimation explicite des perturbations (utile pour le diagnostic), réglage intuitif.
- Implémentation discrète efficace : `[Herbst2021]` ; lien avec les PID existants : `[Stankovic2023]`.
- Variante : observateur à modes glissants + performance prescrite `[Xi2023]`.

---

## 5. C3 — Commande prédictive non linéaire (NMPC) — comparaison

$$
\min_{u_0,\dots,u_{N-1}} \sum_{k=0}^{N-1} \|q_k - q_{r,k}\|_Q^2 + \|u_k - u_{r,k}\|_R^2 + \|q_N - q_{r,N}\|_P^2
$$

sous contraintes : $q_{k+1} = F_{RK4}(q_k, u_k)$ (unicycle discrétisé), **losange** $|v_k| + \tfrac{L}{2}|\omega_k| \le \bar v$
(4 inégalités linéaires), limites d'accélération $|u_{k+1} - u_k| \le \Delta \bar u$.

- Paramètres de départ : $T_s = 0{,}05\text{–}0{,}1$ s, $N = 10\text{–}20$.
- Outils : CasADi `[Andersson2019]` + IPOPT (prototypage), acados (temps réel).
- Stabilité : coût/région terminale `[Gu2006]` ; robustesse : tube-MPC `[Sun2017]`.
- Rôle dans le projet : **référence « optimale avec contraintes »** pour situer les lois robustes, pas le cœur du sujet.

---

## 6. C4 — Filtre de sécurité CBF (extension optionnelle)

Après la loi de suivi : $u^\star = \arg\min_u \|u - u_{\text{suivi}}\|^2$ s.t. $\dot h(x, u) \ge -\gamma\, h(x)$
(un QP par pas, `[Ames2019]`, `[Tayal2024]`). À n'envisager qu'une fois le suivi robuste validé.

---

## 7. Comparaison qualitative

| Critère | C0 Kanayama | C1 SMC (couche limite) | C1-ST super-twisting | C2 nominale + ESO | C3 NMPC |
|---|---|---|---|---|---|
| Robustesse perturbations *matched* | faible | **forte** | **forte** | **forte** | moyenne (tube-MPC : forte) |
| Perturbations *unmatched* (glissement latéral) | bornée | bornée | bornée | bornée | bornée |
| Chattering | aucun | faible (si $\phi$ adapté) | très faible | aucun | aucun |
| Contraintes (losange) | a posteriori | a posteriori | a posteriori | a posteriori | **natives** |
| Coût de calcul | très faible | très faible | très faible | faible | **élevé** |
| Nombre de réglages | 3 | 6–8 | 6–8 | 3 + $\omega_o$ | $Q, R, P, N$ |
| Difficulté de preuve | faible | moyenne | moyenne/élevée | moyenne | élevée |
| Validé sur TurtleBot3 dans la littérature | oui (nombreux) | oui `[Rehman2025]`, `[Sawarkar2026]` | — | — | oui `[Tang2024]` |

---

## 8. Recommandation pour le projet

> **Décision (2026-10-06)** : le projet se base sur la loi **INH-SMC sur modèle plat** de `[Rehman2025]`
> (famille C1, variante terminale/intégrale), d'abord en simulation ROS 2 Jazzy + Gazebo + TurtleBot3.
> Comparaisons prévues : C0 (Kanayama) et la SMC plate classique (FBSMC) utilisée dans l'article.
> Les lois C2 et C3 ci-dessous restent des extensions possibles.

1. **C0 Kanayama** — ligne de base, implémentée en premier (valide toute la chaîne simulation → ROS 2 → robot).
2. **C1-ST (SMC super-twisting)** — loi robuste « dominante », famille la mieux documentée sur TurtleBot3.
3. **C2 (Kanayama/backstepping + ESO)** — loi robuste « par estimation », peu documentée sur TurtleBot3
   → **contribution intéressante** ; possibilité d'une version composite **SMC + ESO** (gain de commutation réduit
   grâce à l'estimation).
4. **C3 NMPC** — en comparaison, si le temps le permet (sur PC distant).
5. **Saturation losange** appliquée de façon identique à C0–C2 pour une comparaison équitable.

Chaque loi est évaluée sur **le même protocole** (trajectoires, perturbations, métriques) défini dans
[`04_plan_de_travail.md`](04_plan_de_travail.md).
