# 01 — État de l'art : commande non linéaire robuste des robots mobiles à roues

> Synthèse bibliographique du projet *Robust Nonlinear Control of a Mobile Robot (TurtleBot3)*.
> Les clés entre crochets (ex. `[Kanayama1990]`) renvoient à [`references.bib`](references.bib).
> Les articles marqués 📄 sont en **libre accès** (arXiv ou page des auteurs) : URL dans [`references.bib`](references.bib).
> Les articles marqués 🐢 ont été **validés sur TurtleBot3** (simulation ou robot réel).

---

## 1. Problématique

Le TurtleBot3 est un robot à **entraînement différentiel**, modélisé comme un **unicycle**
(voir [`02_modelisation_turtlebot3.md`](02_modelisation_turtlebot3.md)). Trois difficultés structurent la littérature :

1. **La non-holonomie.** Le robot ne peut pas se déplacer latéralement. Le système est commandable,
   mais le **théorème de Brockett** `[Brockett1983]` interdit de stabiliser une posture fixe avec un retour
   d'état continu et stationnaire. Le panorama `[Kolmanovsky1995]` distingue trois problèmes :
   - **stabilisation de posture** (atteindre une pose fixe) : le plus difficile ;
   - **suivi de chemin** (*path following*) : suivre une courbe géométrique sans contrainte de temps ;
   - **suivi de trajectoire** (*trajectory tracking*) : suivre une référence paramétrée par le temps.
     **C'est l'objectif principal de ce projet.**
2. **Les non-linéarités** : couplage par $\cos\theta, \sin\theta$, saturation des roues, frottements, glissement.
3. **Les incertitudes** : paramètres mal connus ($r$, $L$, masse, inertie), dynamique d'actionneur non modélisée,
   retards de communication, perturbations externes et bruit de mesure.

La **commande non linéaire robuste** cherche à garantir la convergence (ou la bornitude) de l'erreur de suivi
**malgré** ces incertitudes, avec des preuves de stabilité (Lyapunov) et non par simple réglage empirique.

---

## 2. Fondements : commande cinématique (sans robustesse explicite)

| Référence | Contribution | Intérêt pour le projet |
|---|---|---|
| `[Kanayama1990]` | Modèle d'erreur dans le repère du robot + loi de suivi prouvée par Lyapunov | **Ligne de base** de comparaison ; modèle d'erreur réutilisé partout |
| `[Samson1995]` | Forme chaînée, retours variant dans le temps, suivi de chemin et stabilisation | Cadre théorique de la stabilisation de posture |
| `[Lee2001]` | Loi de suivi à **saturation bornée** (suivi global avec entrées bornées) | Gestion explicite des limites de vitesse |
| `[DeLuca2001]` 📄 | **Comparaison expérimentale** de lois de suivi et de stabilisation sur un même robot (SuperMARIO) | **Modèle méthodologique** pour notre étude comparative |
| `[Oriolo2002]` | Linéarisation par retour d'état **dynamique** (DFL), validation expérimentale | Loi performante, mais **singulière à $v = 0$** |
| `[Morin2008]` 📄 | Chapitre de synthèse du *Springer Handbook of Robotics* | Référence pédagogique complète |
| `[Hampsey2023]` 📄 | Erreur de groupe « spatiale » sur SE(2) : dynamique d'erreur sans dérive, stabilité presque globale | Vision géométrique moderne du suivi |
| `[Zuyev2026]` 📄 🐢 | Lois **variant dans le temps** (oscillantes) pour la stabilisation, testées sur **TurtleBot3 Burger** (ROS 2 Humble, OptiTrack) | Confirme que le Burger a des **zones mortes et non-linéarités moteur** non négligeables |

**À retenir.** Les lois cinématiques classiques supposent un modèle parfait : vitesses commandées = vitesses réelles.
Sur le TurtleBot3 réel, cette hypothèse est violée (dynamique Dynamixel, glissement, retard). C'est la motivation
des sections suivantes.

---

## 3. Backstepping et commande adaptative : de la cinématique à la dynamique

Idée : la loi cinématique fournit une **vitesse virtuelle** $(v_c, \omega_c)$, puis un second étage
(backstepping) calcule le couple ou la consigne qui fait converger les vitesses réelles vers $(v_c, \omega_c)$.

| Référence | Contribution |
|---|---|
| `[Jiang1997]` | Backstepping pour le suivi, local et **global**, sur les modèles cinématique et dynamique simplifié |
| `[Fierro1997]` 📄 | « *Backstepping kinematics into dynamics* » : loi en couple avec preuve de Lyapunov, applicable au suivi, au suivi de chemin et à la stabilisation |
| `[Fukao2000]` | Commande **adaptative** : estimation en ligne des paramètres dynamiques inconnus |
| `[Fierro1998]` | Backstepping + **réseau de neurones** qui apprend la dynamique en ligne |
| `[Martins2008]` | **Modèle dynamique à entrées vitesse** + compensateur dynamique adaptatif en boucle interne (variation de charge, paramètres mal identifiés) |
| `[Dixon2001]` | Ouvrage de référence : suivi/régulation, commande adaptative, retour de sortie, expérimentations |
| `[Caran2026]` 📄 | Loi **PI-like issue d'une synthèse de Lyapunov** avec action intégrale, bornes de bornitude ultime explicites (robot 4 roues, validation expérimentale) |

**Lien avec le TurtleBot3.** Le Burger n'a pas de mode couple (voir modélisation § 1.3) : l'architecture
de `[Martins2008]` (boucle externe cinématique + compensateur sur les **consignes de vitesse**) est la plus directement
transposable. L'action intégrale de `[Caran2026]` est une piste simple contre les biais constants (erreur sur $r$, pente).

---

## 4. Commande par modes glissants (SMC)

La SMC force l'état sur une **surface de glissement** $s = 0$, sur laquelle la dynamique est insensible aux
**perturbations adaptées (*matched*) bornées**. C'est la famille « robuste » la plus étudiée pour ce problème.

| Référence | Variante | Points clés |
|---|---|---|
| `[Yang1999]` | SMC classique | Deux surfaces de glissement non linéaires pour suivre 3 sorties malgré la contrainte non holonome ; référence historique |
| `[Chwa2004]` | SMC en **coordonnées polaires** | Gère simultanément suivi et convergence en orientation |
| `[Feng2002]` | **Terminal non singulier** (NTSM) | Convergence en **temps fini** sans singularité (formulée pour les manipulateurs, très reprise pour les robots mobiles) |
| `[Levant2003]` | **Ordre supérieur / super-twisting** + différentiateur exact | Commande **continue** ⇒ réduit fortement le *chattering* |
| `[Rehman2025]` 📄 🐢 | **INH-SMC** (surface intégrale non linéaire + NTSM) sur modèle **plat** | Expérience réelle **TurtleBot3** : obstacles en mousse au sol + **souffleur (rafales de vent)** ; comparaison à une SMC plate classique ; métriques **IAE, ISE, effort de commande moyen** |
| `[Sawarkar2026]` 📄 🐢 | SMC (NTSM sur TurtleBot3) + filtre de sécurité **C3BF** | Robot réel **TurtleBot3**, trajectoire de **Lissajous** ($\lvert v\rvert \le 0{,}2$ m/s) ; perturbation bornée $\bar d = 0{,}1$, gain $K = 0{,}3$ ; évitement d'obstacles mobiles |
| `[Kayacan2019]` 📄 | Linéarisation + **apprentissage par modes glissants** en parallèle | Validé expérimentalement sur un robot à chenilles ; idée transposable (apprentissage de l'erreur résiduelle) |

**Avantages** : robustesse forte (insensibilité aux perturbations *matched*), convergence en temps fini (variantes terminales),
loi peu coûteuse à calculer (compatible Raspberry Pi 4).
**Limites** : **chattering** (commutation haute fréquence), mal toléré par la boucle de vitesse PI des Dynamixel et par
l'échantillonnage lent (~ 30 Hz) ; robustesse non garantie face aux perturbations **non adaptées** (glissement latéral).
**Remèdes** : couche limite ($\operatorname{sat}(s/\phi)$ au lieu de $\operatorname{sign}(s)$), super-twisting, gain adaptatif,
combinaison avec un observateur de perturbation (section 5).

---

## 5. Observateurs de perturbation et ADRC

Plutôt que de **dominer** la perturbation par un gain élevé (SMC), on l'**estime** puis on la **compense**.

| Référence | Contribution |
|---|---|
| `[Han2009]` | **ADRC** : un observateur d'état étendu (ESO) estime la « perturbation totale » (incertitudes + perturbations externes), compensée en ligne |
| `[Chen2016]` | Panorama des méthodes **DOBC** (observateurs de perturbation, ADRC, UDE…) : outil pour choisir la structure d'observateur |
| `[Xi2023]` 📄 | **Observateur de perturbation à modes glissants adaptatif** sur le modèle cinématique + backstepping à **performance prescrite** |
| `[Stankovic2023]` 📄 | Équivalence formelle **PI/PID ↔ ADRC** : procédure pas à pas pour passer d'un PID à un ADRC |
| `[Herbst2021]` 📄 | Implémentation **discrète à empreinte minimale** de l'ADRC linéaire (systèmes embarqués) |

Dans la littérature des robots mobiles, on trouve aussi des schémas ADRC/ESO couplés à la platitude, au glissement des roues
ou au MPC (dual-loop ADRC + MPC), ainsi que des commandes $H_\infty$ non linéaires avec observateur de perturbation.

**Intérêt pour le TurtleBot3** : approche **composite** naturelle — loi nominale (Kanayama, backstepping ou SMC à faible gain)
+ ESO qui compense les erreurs paramétriques, la dynamique Dynamixel et les biais. Chattering réduit par rapport à une SMC pure,
et les PI internes des moteurs restent dans leur domaine de fonctionnement.

---

## 6. Commande prédictive (MPC / NMPC)

Le MPC résout en ligne un problème d'optimisation sur un horizon glissant. Avantage décisif ici :
**prise en compte explicite des contraintes** (losange des vitesses de roues, accélérations, obstacles).

| Référence | Contribution |
|---|---|
| `[Kuhne2004]` 📄 | MPC linéaire par **linéarisations successives** du modèle d'erreur, résolu par QP |
| `[Gu2006]` | MPC à horizon glissant avec **pénalité et région terminales** ⇒ **stabilité garantie** |
| `[Klancar2007]` | MPC sur modèle d'erreur de suivi, **temps réel** |
| `[Mayne2005]` | **Tube-MPC** : robustesse aux perturbations bornées (cas linéaire) |
| `[Sun2017]` 📄 | **Tube-MPC et MPC robuste nominal** pour robots non holonomes : faisabilité récursive et stabilité ISS (simulations) |
| `[Tang2024]` 📄 🐢 | **MPC géométrique** sur groupe de Lie (convexification par l'algèbre de Lie, solveur QP) ; simulations PyBullet + **expériences physiques sur TurtleBot3 et Scout mini à 50 Hz** |
| `[Ali2024]` 📄 | MPC **linéaire** sur modèle linéarisé par retour dynamique + **CBF** pour l'évitement d'obstacles (expériences numériques) |

**Avantages** : contraintes natives, anticipation de la référence, performance optimale.
**Limites** : coût de calcul (NMPC à 20–50 Hz sur Raspberry Pi 4 : à vérifier ; possible sur un PC distant via ROS 2),
robustesse **non garantie** par défaut (d'où le tube-MPC), dépendance au modèle.
**Outils** : CasADi `[Andersson2019]` (+ IPOPT), acados, OSQP.

---

## 7. Glissement des roues et incertitudes de contact

| Référence | Contribution |
|---|---|
| `[Wang2008]` | Modélisation du **glissement longitudinal (*slipping*) et latéral (*skidding*)** et analyse pour la synthèse de commande |
| `[Burghi2024]` 📄 | Loi cinématique **adaptative** compensant le glissement longitudinal ; erreurs **uniformément ultimement bornées** sous glissement latéral variant dans le temps |
| `[Naveed2023]` 📄 | **Tutoriel** sur la modélisation et la commande du glissement des robots mobiles à roues |

Le glissement latéral est une perturbation **non adaptée** : aucune loi ne peut l'annuler exactement, on vise une
**bornitude ultime** de l'erreur. À intégrer comme scénario de test (sol lisse, accélérations fortes).

---

## 8. Sécurité : fonctions barrières de commande (CBF)

| Référence | Contribution |
|---|---|
| `[Ames2019]` 📄 | Introduction et panorama des **CBF** et des filtres de sécurité **CBF-QP** |
| `[Tayal2024]` 📄 🐢 | **CBF à cône de collision** pour obstacles mobiles ; matériel : **TurtleBot3 Burger**, Stoch-Jeep, Crazyflie |
| `[Han2024]` 📄 | Stabilisation **CLF-CBF** de robots non holonomes commandés en force (backstepping de CBF) |
| `[Tariq2026]` 📄 🐢 | Linéarisation dynamique reformulée en **QP avec variable d'écart** ⇒ supprime la singularité à $v = 0$ ; simulations **ROS 2–Gazebo sur TurtleBot3 Waffle Pi** (code disponible) |

**Intérêt** : extension naturelle du projet — un filtre CBF-QP placé **après** le contrôleur robuste garantit l'absence
de collision sans modifier sa preuve de suivi (architecture de `[Sawarkar2026]`).

---

## 9. Approches par apprentissage (pour mémoire)

Réseaux de neurones `[Fierro1998]`, logique floue adaptative, processus gaussiens (estimation de l'écart de modèle avec borne
d'incertitude), apprentissage par opérateur de Koopman (`[Sah2026]` 🐢, validé sur TurtleBot3 réel).
Ces méthodes sont **hors du périmètre principal** (commande non linéaire robuste « à modèle »), mais peuvent servir de
compensateurs additionnels en perspective.

---

## 10. Travaux validés sur TurtleBot3 : synthèse

| Réf. | Problème | Méthode | Modèle | Validation | Perturbations testées |
|---|---|---|---|---|---|
| `[Zuyev2026]` | Stabilisation de posture | Lois variant dans le temps (oscillantes) | Cinématique | **Burger réel**, ROS 2 Humble, OptiTrack | — (non-linéarités moteur constatées) |
| `[Rehman2025]` | Suivi de trajectoire | INH-SMC + platitude | Cinématique (plat) | **TurtleBot3 réel**, ROS | Obstacles au sol, **rafales de vent** |
| `[Sawarkar2026]` | Suivi + obstacles mobiles | NTSM-SMC + C3BF-QP | Cinématique | **TurtleBot3 réel** | Perturbation bornée de conception $\bar d = 0{,}1$ |
| `[Tang2024]` | Suivi de trajectoire | MPC géométrique (Lie) | Cinématique sur SE(2) | Simulation + **TurtleBot3 réel** (50 Hz) | — |
| `[Tayal2024]` | Évitement d'obstacles mobiles | CBF cône de collision | Cinématique | PyBullet + **Burger réel** | Obstacles mobiles |
| `[Tariq2026]` | Suivi avec passages à $v = 0$ | DFL + QP relaxé | Cinématique étendu | **Gazebo**, Waffle Pi | — |
| `[Macenski2023]` | Suivi de chemin (Nav2) | *Regulated Pure Pursuit* | Géométrique | **Gazebo**, TurtleBot3 | — |
| `[Molina2023]` | Suivi + évitement d'obstacles | — (implémentation ROS 2) | — | **Burger**, ROS 2 | Obstacles |
| `[Sah2026]` | Commande sûre apprise | Koopman + contraction | Appris | **TurtleBot3 réel** | Perturbations, variations de modèle |

---

## 11. Analyse critique et positionnement du projet

### 11.1 Constats tirés du corpus

1. **Validation souvent limitée à la simulation** (ou à des simulations « idéales ») ; quand il y a expérience réelle, les
   perturbations sont souvent **qualitatives** (souffleur, mousse) et difficiles à reproduire.
2. **Saturation des roues rarement traitée explicitement** : les limites sont généralement prises comme une **boîte**
   ($\lvert v\rvert \le 0{,}22$, $\lvert\omega\rvert \le 2{,}84$) alors que la contrainte réelle est un **losange** ; les seules
   approches qui la traitent nativement sont le MPC et les lois à saturation bornée `[Lee2001]`.
3. **Peu de comparaisons systématiques** de plusieurs familles robustes (Lyapunov, SMC, observateur, MPC) **sur la même
   plateforme et avec le même protocole** — `[DeLuca2001]` reste l'exemple de référence, mais il est ancien et non robuste.
4. **Vérité terrain** : les travaux sérieux utilisent la capture de mouvement (OptiTrack) ; l'odométrie seule masque le glissement.
5. Le **chattering** des SMC est rarement quantifié vis-à-vis des actionneurs en mode vitesse (Dynamixel), alors qu'il conditionne
   l'usure et la faisabilité réelle.

### 11.2 Positionnement proposé

> **Concevoir, prouver et comparer expérimentalement des lois de commande non linéaires robustes pour le suivi de
> trajectoire du TurtleBot3, avec un protocole de perturbations quantifié et reproductible, de la simulation au robot réel.**

Contributions visées :

- un **contrôleur de référence** (Kanayama) et **au moins deux contrôleurs robustes** de familles différentes
  (ex. SMC super-twisting et backstepping + ESO/ADRC), avec preuve de stabilité ;
- une **gestion explicite de la saturation des roues** (mise à l'échelle dans le losange ou MPC) ;
- un **banc de perturbations quantifiées** (erreurs paramétriques, retard, glissement, perturbation additive) commun à la
  simulation et au réel ;
- des **métriques standardisées** (RMSE, IAE, ISE, erreur max, effort et variation totale de la commande) ;
- un **code ROS 2 open source** reproductible.

Le détail des lois candidates et le choix argumenté sont dans [`03_strategies_de_commande.md`](03_strategies_de_commande.md) ;
le plan d'exécution est dans [`04_plan_de_travail.md`](04_plan_de_travail.md).

---

## 12. Ouvrages de référence

- **Khalil**, *Nonlinear Systems* `[Khalil2002]` — stabilité de Lyapunov, bornitude, ISS, backstepping.
- **Slotine & Li**, *Applied Nonlinear Control* `[Slotine1991]` — modes glissants, commande adaptative (très pédagogique).
- **Shtessel, Edwards, Fridman, Levant**, *Sliding Mode Control and Observation* `[Shtessel2014]` — super-twisting, observateurs.
- **Rawlings, Mayne, Diehl**, *Model Predictive Control* `[Rawlings2017]` — MPC/NMPC, tube-MPC (PDF gratuit sur le site des auteurs).
- **Siegwart, Nourbakhsh, Scaramuzza**, *Introduction to Autonomous Mobile Robots* `[Siegwart2011]` — cinématique, localisation.
- **Lynch & Park**, *Modern Robotics* `[Lynch2017]` — chap. 13 *Wheeled Mobile Robots* (préprint gratuit).
- **Dixon et al.**, *Nonlinear Control of Wheeled Mobile Robots* `[Dixon2001]`.
