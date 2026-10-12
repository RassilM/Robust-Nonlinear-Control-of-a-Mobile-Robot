# Documentation — Robust Nonlinear Control of a Mobile Robot (TurtleBot3)

Dossier de recherche du projet : état de l'art, modélisation, choix des lois de commande et plan d'évaluation
pour la **commande non linéaire robuste en suivi de trajectoire** d'un TurtleBot3, de la simulation au robot réel.

*Phase 0 (recherche) — dernière mise à jour : 2026-10-06.*

## Contenu

| Fichier | Contenu |
|---|---|
| [`01_etat_de_l_art.md`](01_etat_de_l_art.md) | Synthèse bibliographique : commande cinématique, backstepping, modes glissants, observateurs/ADRC, MPC, glissement, CBF ; travaux validés sur TurtleBot3 ; lacunes et positionnement du projet |
| [`02_modelisation_turtlebot3.md`](02_modelisation_turtlebot3.md) | Paramètres officiels (Burger / Waffle Pi), modèle cinématique, **contrainte « losange »** des vitesses, modèle d'erreur, modèles dynamiques, sources d'incertitude, protocole d'identification |
| [`03_strategies_de_commande.md`](03_strategies_de_commande.md) | Lois candidates avec équations : Kanayama (référence), SMC / super-twisting, loi nominale + ESO, NMPC, filtre CBF ; comparaison et recommandation |
| [`04_plan_de_travail.md`](04_plan_de_travail.md) | Phases du projet, trajectoires de test, scénarios de perturbation, métriques, risques |
| [`05_simulation.md`](05_simulation.md) | Simulation ROS 2 / Gazebo : architecture, loi de Rehman reconstruite, **ajout de bruit et de perturbations**, phénomènes observés, résultats |
| [`references.bib`](references.bib) | Bibliographie BibTeX (56 références) |
| `papers/` | PDF de l'article de base (Rehman et al. 2025) — **non versionné** (licence arXiv non redistribuable), voir ci-dessous |

## Points clés issus de la recherche

1. **Le Burger n'a pas de mode couple** (Dynamixel XL430 : vitesse, position ou PWM uniquement) : la commande se fait
   naturellement au niveau **cinématique** via `/cmd_vel`, et la dynamique des moteurs est une incertitude à laquelle
   la loi doit être robuste.
2. **La saturation est un losange**, pas une boîte : $|v| + 0{,}08\,|\omega| \le 0{,}211$ m/s pour le Burger
   (firmware : 61 tr/min par roue). On ne peut pas avoir simultanément $v_{\max}$ et $\omega_{\max}$.
3. **Gazebo est trop idéal** (frottement de roue $\mu = 10^5$, plugin à 30 Hz) : les perturbations doivent être injectées
   volontairement pour évaluer la robustesse.
4. **Méthode de base retenue** : la commande en temps fini par modes glissants sur modèle plat (INH-SMC) de
   **Rehman et al. 2025** `[Rehman2025]`, validée sur TurtleBot3 réel. Elle sera comparée à la loi de Kanayama
   (ligne de base) et à une SMC plate classique (comparaison de l'article), avec le protocole de `04_plan_de_travail.md`.
5. **Vérité terrain** : l'odométrie masque le glissement ; prévoir une capture de mouvement ou au minimum AMCL pour les essais réels.

## Récupérer l'article de base

```bash
wget https://arxiv.org/pdf/2512.20229 -O documentation/papers/Rehman2025_Finite_Time_Flatness_SMC_TurtleBot3.pdf
```

Les autres articles en libre accès sont listés avec leur URL dans [`references.bib`](references.bib).

## Étapes suivantes

1. ~~`README.md` du projet et dépôt GitHub.~~
2. ~~Simulation ROS 2 Jazzy / Gazebo / TurtleBot3 de la loi de Rehman et al. 2025 et des lois de comparaison.~~ → [`05_simulation.md`](05_simulation.md)
3. Identification et essais sur le TurtleBot3 réel.
