# Cours 00 — Vue d'ensemble et choix d'architecture

## Projet Robot Voiture EEIA 2026

> **Mise à jour architecture.** Ce document décrit l'architecture
> d'origine : cartographie par scan TF-Luna, planification par A\*,
> pilotage par interface web. Sur le terrain, le TF-Luna monté bas ne
> porte qu'à ~24 cm avant de ne voir que le sol (voir cours 01, section
> 1.9) — le scan de cartographie n'est donc plus praticable tel que
> décrit ici. Le projet s'oriente vers une **navigation à la caméra avec
> des marqueurs ArUco**, sans A\* ni interface web (pilotage en VNC/SSH
> à la place, voir `README.md`). Ce document reste la meilleure
> référence pour les principes généraux (séparation Pi/ESP32, choix de
> conception) mais ses sections 4, 7 et 8 (capteurs de cartographie,
> phases de mission, carte du code) décrivent l'ancienne cible, pas
> l'implémentation en cours.

Ce document ouvre une série qui explique l'intégralité du système, du
principe physique de chaque capteur jusqu'à la dernière ligne de
l'interface web. L'objectif est qu'après lecture, on puisse non seulement
utiliser le code mais **justifier chaque choix** et le modifier en
connaissance de cause.

### Plan de la série

| Fichier | Contenu |
|---|---|
| 00 | Vue d'ensemble, architecture, choix fondamentaux |
| 01 | Les capteurs : physique, formules, avantages et limites |
| 02 | Les drivers ESP32 expliqués ligne à ligne |
| 03 | Communication Pi ↔ ESP32 |
| 04 | Cartographie, repères et géométrie |
| 05 | L'interface web |

---

## 1. Le problème à résoudre

Un robot doit, dans une arène fermée de 2 m × 2 m :

1. découvrir son environnement sans aucune carte préalable,
2. localiser quatre poubelles alignées contre un mur,
3. identifier des objets dispersés au sol,
4. les saisir et les déposer dans la bonne poubelle,
5. le tout sans intervention humaine.

Chacune de ces étapes soulève une question technique distincte, et
c'est cette décomposition qui structure tout le projet.

| Étape | Question | Réponse retenue |
|---|---|---|
| Découvrir | Où sont les obstacles ? | LIDAR 1D sur servo rotatif |
| Localiser | Où suis-je ? | Encodeurs + gyroscope, recalage sur les poubelles |
| Identifier | Qu'est-ce que c'est ? | Caméra + réseau de neurones |
| Planifier | Par où passer ? | Grille d'occupation + algorithme A\* |
| Agir | Comment bouger précisément ? | PWM + asservissement par capteurs |

---

## 2. Pourquoi deux microcontrôleurs

C'est le premier choix d'architecture, et il conditionne tout le reste.

### La contrainte du temps réel

Un moteur qui doit tourner exactement 90° a besoin qu'on lise son
gyroscope **toutes les quelques millisecondes** et qu'on coupe le
courant au bon instant. Si la lecture arrive 200 ms trop tard, le robot
a déjà dépassé de plusieurs degrés.

Le Raspberry Pi tourne sous Linux, qui n'est **pas un système temps
réel**. Le noyau peut suspendre un programme à tout moment pour
s'occuper du réseau, du disque ou d'un autre processus. La plupart du
temps le délai est de quelques millisecondes, mais rien ne le garantit —
et un pic de 100 ms suffit à rater un arrêt moteur.

L'ESP32, lui, n'exécute qu'une chose. Son PWM est généré par un
**périphérique matériel** : une fois programmé, le signal sort avec une
précision de l'ordre de la microseconde, sans intervention du
processeur.

### La contrainte de calcul

À l'inverse, faire tourner un réseau de neurones de détection d'objets
demande des centaines de mégaoctets de mémoire et des milliards
d'opérations. L'ESP32 dispose de **520 Ko de RAM**. C'est
structurellement impossible.

### La répartition qui en découle

```
Raspberry Pi 5                      ESP32
────────────────                    ─────
Vision (YOLO)                       Moteurs (PWM)
Cartographie                        Servos (PWM)
Planification A*                    Lecture TF-Luna
Interface web                       Lecture gyroscope
Décisions                           Comptage encodeurs
                                    Asservissement position
```

La règle qui a guidé chaque décision : **ce qui doit réagir en moins de
10 ms va sur l'ESP32, ce qui demande de la mémoire ou du calcul va sur
le Pi.**

### Ce que ça coûte

Cette séparation n'est pas gratuite. Il faut un protocole de
communication, gérer les erreurs de liaison, et le débogage devient plus
difficile puisqu'un problème peut venir de trois endroits — le Pi,
l'ESP32, ou la liaison entre les deux.

Une architecture monolithique sur un seul microcontrôleur aurait été
plus simple, mais aurait rendu la vision impossible. Une architecture
tout-Pi aurait rendu le contrôle moteur imprécis.

---

## 3. Pourquoi Python pur et non ROS2

ROS2 est le framework standard en robotique. Il fournit gratuitement le
SLAM, la navigation, la gestion des cartes, la planification de chemin.
Nous ne l'utilisons pas, pour deux raisons.

### La raison pédagogique

Avec ROS2, un participant écrirait :

```python
nav2.navigate_to_pose(pose)
```

et le robot irait quelque part. Il n'aurait rien appris sur la façon dont
une carte se construit, ni sur ce qu'est un algorithme de plus court
chemin. La difficulté déplacée serait celle de **configurer un
framework**, pas celle de comprendre un problème.

En Python pur, chaque étape est visible. On écrit la conversion polaire,
on écrit le tracé de rayon, on écrit A\*. Les concepts transférables sont
les algorithmes, pas les fichiers de configuration.

### La raison pratique

La courbe d'apprentissage de ROS2 — nœuds, topics, services, actions,
fichiers de lancement, `colcon build` — représente plusieurs semaines
avant d'être à l'aise. Le projet dispose de trois semaines de
préparation.

### Ce que ça coûte

Nous réimplémentons des choses déjà résolues, parfois moins bien. Notre
localisation est plus fruste qu'un SLAM professionnel. Notre A\* est
basique. C'est un compromis assumé : on échange de la performance contre
de la compréhension.

---

## 4. Les choix de capteurs

### Ce qu'on aurait voulu

Un LIDAR 2D — type RPLidar A1 — qui scanne 360° à 5 Hz et permet un
SLAM quasi automatique. Coût : environ 100 €.

### Ce qu'on a

Un TF-Luna, LIDAR **1D**, qui mesure une seule direction. Coût : environ
20 €.

### Comment on comble l'écart

En montant le TF-Luna sur un servo qui le fait pivoter. À chaque angle,
on lit une distance ; en accumulant, on reconstruit un scan 2D.

```
LIDAR 2D            : rotation interne, 8000 mesures/seconde
TF-Luna + servo     : rotation externe, 1 mesure tous les 250 ms
```

Le résultat est **200 fois plus lent** mais produit exactement le même
type de données. Pour une cartographie qui n'a lieu qu'une fois en début
de mission, 50 secondes sont acceptables.

Et pédagogiquement, c'est un gain : voir le servo tourner pas à pas rend
tangible ce qu'un LIDAR fait à l'intérieur de son boîtier.

### Le tableau complet des capteurs

| Capteur | Mesure | Rôle dans le projet |
|---|---|---|
| TF-Luna | distance dans une direction | cartographie, détection d'obstacle |
| MPU6050 gyroscope | vitesse de rotation | rotations précises, cap |
| MPU6050 accéléromètre | accélération | détection de secousses (peu utilisé) |
| Encodeurs optiques | rotation des roues | distance parcourue |
| Caméra USB | image | identification des formes |

Le détail physique de chacun fait l'objet du fichier 01.

---

## 5. Trois principes de conception

Trois règles reviennent partout dans le code. Les comprendre permet de
prédire comment le système se comporte.

### 5.1 Un seul accès au matériel à la fois

Le port série, les GPIO, les moteurs — un seul demandeur à la fois. Ce
principe est appliqué à trois niveaux :

```
ESP32   → drapeau _occupe, réponse BUSY si une commande arrive
Pi      → verrous mission / manuel / test mutuellement exclusifs
Interface → boutons grisés selon l'état
```

La garde côté serveur est celle qui compte réellement. Le grisage des
boutons est du confort ; il protège contre l'erreur humaine, pas contre
un appel direct à l'API.

### 5.2 Le retour d'information vaut mieux que le calcul théorique

Deux façons de faire avancer un robot de 30 cm :

```
Théorique  : vitesse × temps = distance
             → dépend des piles, du sol, du poids
             → erreur mesurée : ±7 %

Mesurée    : compter les tours de roue jusqu'à 30 cm
             → indépendant de tout ça
             → erreur : moins de 1 %
```

Ce principe explique le passage du chronométrage aux encodeurs, l'usage
du gyroscope pour les rotations, et la médiane sur cinq mesures du
TF-Luna.

À chaque fois qu'un capteur peut confirmer ce qu'un calcul prédit, on
utilise le capteur.

### 5.3 Échouer bruyamment, jamais silencieusement

Un robot qui s'arrête en affichant une erreur est réparable. Un robot
qui continue avec des données fausses produit un comportement
incompréhensible.

D'où les vérifications systématiques : amplitude du signal TF-Luna,
présence des impulsions d'encodeur après 300 ms, bornes des angles de
servo, cohérence de l'espacement des poubelles. Chaque étape valide ce
qu'elle reçoit avant de l'utiliser.

---

## 6. Les cinq grandes phases d'une mission

```
┌──────────────────────────────────────────────────────┐
│ PHASE 0 — VEILLE                                     │
│ Le Pi démarre, l'interface est accessible.            │
│ Rien ne bouge tant que l'opérateur ne lance pas.      │
└──────────────────────┬───────────────────────────────┘
                       │
┌──────────────────────▼───────────────────────────────┐
│ PHASE 1 — MANŒUVRE INITIALE                          │
│ Le robot est contre un mur, mauvaise position pour     │
│ cartographier. Il mesure l'espace libre devant et      │
│ avance d'une fraction de cette distance.               │
└──────────────────────┬───────────────────────────────┘
                       │
┌──────────────────────▼───────────────────────────────┐
│ PHASE 2 — SCAN                                       │
│ Servo 0°→180°, puis rotation du robot de 180°,         │
│ puis second scan. Fusion → nuage de 360°.              │
└──────────────────────┬───────────────────────────────┘
                       │
┌──────────────────────▼───────────────────────────────┐
│ PHASE 3 — TRAITEMENT                                 │
│ Grille d'occupation, détection des murs, localisation  │
│ des poubelles, construction du repère, dilatation,     │
│ calcul de l'itinéraire A*.                             │
└──────────────────────┬───────────────────────────────┘
                       │
┌──────────────────────▼───────────────────────────────┐
│ PHASE 4 — COLLECTE                                   │
│ Pour chaque objet : naviguer, identifier par caméra,   │
│ saisir, transporter, déposer, recalculer.              │
└──────────────────────────────────────────────────────┘
```

Chaque phase est indépendante et testable séparément. C'est délibéré :
un participant peut travailler sur la phase 3 avec un scan enregistré,
sans toucher au robot.

---

## 7. Carte du code

```
pi/                                Rôle
├── config.py                      paramètres, valeurs mesurées
├── communication/esp32_link.py    parle à l'ESP32, gère les LEDs
├── mission/etat.py                état partagé entre threads
├── mission/sequence.py            enchaînement des phases
├── web/serveur.py                 API HTTP
├── web/tests_runner.py            lance les tests en sous-processus
├── mapping/occupancy_grid.py      grille 2D, tracé de rayon, dilatation
├── mapping/pattern_detector.py    murs, poubelles, repère
├── navigation/astar.py            plus court chemin
├── navigation/motion_planner.py   chemin → commandes
├── vision/yolo_detector.py        identification des formes
├── arm_control/                   modèle par renforcement
└── leds/status_leds.py            retour visuel

esp32/                             Rôle
├── main.py                        point d'entrée
├── communication/pi_link.py       reçoit et exécute les commandes
└── drivers/
    ├── motors.py                  PWM des 4 moteurs
    ├── tf_luna.py                 trame UART du LIDAR
    ├── mpu6050.py                 I2C, intégration du gyroscope
    ├── encodeur.py                interruptions, comptage
    ├── servo.py                   PWM du servo de scan
    ├── arm.py                     3 servos du bras, persistance
    └── deplacement.py             avancer/tourner précis
```

Une règle de lecture : les modules dans `drivers/` ne connaissent que
leur capteur. `deplacement.py` les combine. `pi_link.py` route les
commandes. Aucun module ne dépend d'un autre du même niveau.

---

## 8. Ce qui est résolu et ce qui reste ouvert

### Résolu et testé

Les sept drivers ESP32 fonctionnent. La liaison Pi ↔ ESP32 fonctionne.
Le scan produit 181 points fiables. La grille d'occupation se construit
avec tracé de rayon et dilatation. L'interface web pilote tout depuis un
téléphone.

### Écrit mais non validé sur le terrain

La détection des poubelles et la construction du repère sont conçues et
documentées, mais pas encore codées ni testées sur un scan réel dans
l'arène.

### Non résolu

**La localisation pendant la navigation.** Le robot suit sa position par
odométrie, qui **dérive** : chaque mouvement ajoute une petite erreur, et
rien ne la corrige. Après quinze déplacements, l'écart peut atteindre
15 cm — soit trois cellules de grille.

La solution identifiée est le recalage sur le mur des poubelles, qui
constitue un repère fixe et reconnaissable. Elle n'est pas encore
implémentée. C'est le point faible connu du système, et il est important
de le présenter comme tel plutôt que de le découvrir en démonstration.

**La détection des sphères.** Une surface courbe disperse le faisceau
laser ; très peu d'énergie revient au capteur. L'amplitude risque de
tomber sous le seuil de validité. À tester avant de compter dessus.

---

## Ce qu'il faut retenir

Le projet repose sur trois idées.

**Séparer par contrainte temporelle.** Ce qui doit réagir vite va sur
l'ESP32, ce qui doit calculer va sur le Pi.

**Mesurer plutôt que supposer.** Chaque grandeur importante est
confirmée par un capteur, jamais déduite d'un calcul théorique seul.

**Comprendre plutôt que déléguer.** Chaque algorithme est écrit
explicitement, au prix d'une performance moindre qu'un framework
professionnel.

Le fichier suivant, `cours_01_capteurs.md`, détaille le principe
physique, les formules et les limites de chaque capteur.
