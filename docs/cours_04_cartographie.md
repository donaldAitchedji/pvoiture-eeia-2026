# Cours 04 — Cartographie, repères et géométrie

## Des points de scan à une carte exploitable

> **Mise à jour architecture.** Le scan TF-Luna 0°-180° décrit ici n'est
> plus praticable : monté bas, le capteur n'a qu'environ 24 cm de portée
> utile avant de ne voir que le sol (voir cours 01, section 1.9). La
> cartographie et la navigation passent à une approche par **caméra +
> marqueurs ArUco**, encore à concevoir. Les sections 1 à 3 (repères,
> conversion polaire, grille d'occupation) et 4 à 6 (Bresenham, priorité
> des cellules, dilatation) restent une bonne référence mathématique —
> une grille d'occupation reste probable même en repartant de
> l'information ArUco. Les sections 7 à 12 (double scan TF-Luna, détection
> des murs par régression, détection des poubelles par renflements) sont
> spécifiques à l'ancien capteur et devront être repensées pour la
> nouvelle source de données.

C'est le document le plus mathématique de la série. Il part d'une liste de
couples (angle, distance) et arrive à une carte où le robot sait où il est,
où sont les poubelles, laquelle est laquelle, et par où passer.

Chaque formule est démontrée et vérifiée sur un exemple numérique.

---

## Table des matières

1. [Le problème des repères](#1-le-problème-des-repères)
2. [Conversion polaire vers cartésien](#2-conversion-polaire-vers-cartésien)
3. [La grille d'occupation](#3-la-grille-doccupation)
4. [L'algorithme de Bresenham](#4-lalgorithme-de-bresenham)
5. [La règle de priorité des cellules](#5-la-règle-de-priorité-des-cellules)
6. [La dilatation et l'espace des configurations](#6-la-dilatation-et-lespace-des-configurations)
7. [Le double scan et la fusion](#7-le-double-scan-et-la-fusion)
8. [Détection des murs par régression](#8-détection-des-murs-par-régression)
9. [Détection des poubelles par renflements](#9-détection-des-poubelles-par-renflements)
10. [Le repère de l'arène et l'ordre des poubelles](#10-le-repère-de-larène-et-lordre-des-poubelles)
11. [Extrapolation et vérification](#11-extrapolation-et-vérification)
12. [De la grille à l'itinéraire](#12-de-la-grille-à-litinéraire)

---

## 1. Le problème des repères

Un repère est un système de coordonnées : une origine, des axes, une
unité. Le projet en manipule **trois**, et confondre deux d'entre eux est
la source d'erreur la plus fréquente en robotique mobile.

### 1.1 Le repère du capteur

Origine au TF-Luna, angle mesuré depuis sa position à 0°.

```
        Ce que le capteur produit :
        (0°, 145 cm), (1°, 143 cm), (2°, 143 cm), ...
```

C'est un repère **polaire** : un angle et une distance, pas des
coordonnées x et y.

### 1.2 Le repère du robot

Origine au centre du robot, axe x vers l'avant, axe y vers la gauche.

```
                 y
                 ↑
                 │
        ─────────●─────────→ x    ● = centre du robot
                 │
```

C'est un repère **cartésien mobile** : il se déplace et tourne avec le
robot.

### 1.3 Le repère de l'arène

Origine dans un coin de l'arène, axes le long des murs, unité en
centimètres.

```
        y
        ↑
    200 ┌──────────────────┐
        │                  │
        │                  │
      0 └──────────────────┘──→ x
        0                200
```

C'est un repère **cartésien fixe**. La grille d'occupation vit dans ce
repère.

### 1.4 Pourquoi il faut les trois

Le robot mesure dans le repère du capteur. Il doit stocker dans le repère
de l'arène. Il commande ses moteurs dans son propre repère.

```
Capteur → Robot   : conversion polaire → cartésien
Robot   → Arène   : translation (position) + rotation (cap)
Arène   → Robot   : transformation inverse, pour naviguer
```

Une erreur classique consiste à raisonner en « à gauche du robot » alors
qu'on manipule des coordonnées d'arène. La gauche du robot dépend de son
orientation ; celle de l'arène n'en dépend pas. Nous y reviendrons en
section 10, car c'est exactement le piège que la construction du repère
des poubelles évite.

---

## 2. Conversion polaire vers cartésien

### 2.1 Les formules

```
        x = d × cos(θ)
        y = d × sin(θ)
```

où `d` est la distance et `θ` l'angle. Ces deux formules viennent
directement de la définition du cosinus et du sinus dans le triangle
rectangle.

```
                    ┌ P = (x, y)
                  ╱ │
              d ╱   │ y = d·sin(θ)
              ╱     │
            ╱  θ    │
        ──●─────────┘
             x = d·cos(θ)
```

### 2.2 Vérification numérique

| θ | d | cos θ | sin θ | x | y |
|---|---|---|---|---|---|
| 0° | 100 | 1 | 0 | 100 | 0 |
| 90° | 100 | 0 | 1 | 0 | 100 |
| 180° | 100 | −1 | 0 | −100 | 0 |
| 270° | 100 | 0 | −1 | 0 | −100 |
| 45° | 100 | 0,707 | 0,707 | 70,7 | 70,7 |

Le cas à 45° se vérifie par Pythagore : √(70,7² + 70,7²) = √9997 ≈ 100.

### 2.3 Le piège des radians

Les fonctions trigonométriques de Python attendent des **radians**, pas
des degrés.

```
        1 tour = 360° = 2π radians
        donc  radians = degrés × π / 180
```

```python
import math

def polaire_vers_cartesien(angle_deg, distance_cm):
    angle_rad = math.radians(angle_deg)     # conversion obligatoire
    return (
        distance_cm * math.cos(angle_rad),
        distance_cm * math.sin(angle_rad),
    )
```

Oublier `math.radians()` ne provoque **aucune erreur** : `cos(90)` est
parfaitement calculable — c'est le cosinus de 90 radians, soit environ
−0,45. Le résultat est faux mais plausible, ce qui rend le bug difficile à
repérer.

Une vérification simple : à 90°, `x` doit valoir 0. Si ce n'est pas le
cas, la conversion en radians manque.

### 2.4 De la position relative à la position absolue

La conversion donne un déplacement **relatif au robot**. Pour obtenir la
position dans l'arène, on additionne la position du robot :

```python
dx, dy = polaire_vers_cartesien(angle_deg, distance_cm)
x_cm   = self.robot_x_cm + dx
y_cm   = self.robot_y_cm + dy
```

C'est une **translation**. Elle suppose que les axes du robot sont
alignés avec ceux de l'arène — ce qui n'est vrai que si le robot est
orienté à 0°.

Dans le cas général, il faudrait aussi une **rotation** :

```
        x_arène = x_robot + dx·cos(φ) − dy·sin(φ)
        y_arène = y_robot + dx·sin(φ) + dy·cos(φ)
```

où φ est le cap du robot. Notre implémentation actuelle ne fait que la
translation, ce qui revient à supposer φ = 0. C'est une simplification à
lever quand la localisation sera écrite — c'est noté comme limitation
connue.

---

## 3. La grille d'occupation

### 3.1 Le principe

Découper l'arène en cellules carrées, et attribuer à chacune un état.

```
        Arène 200 × 200 cm, cellules de 5 cm
        → 40 × 40 = 1600 cellules
```

```
        j →  0    1    2    3  ...  39
        i
        ↓
        0  ┌────┬────┬────┬────┬────┐
        1  ├────┼────┼────┼────┼────┤
        2  ├────┼────┼────┼────┼────┤
       ... │    │    │    │    │    │
       39  └────┴────┴────┴────┴────┘
```

### 3.2 Le choix de la résolution

```
Résolution fine (1 cm)   → 200 × 200 = 40 000 cellules
                           précis mais lourd, et faussement précis
                           car le TF-Luna n'est pas meilleur que ±1 cm

Résolution grossière (10 cm) → 20 × 20 = 400 cellules
                           léger, mais un objet de 5 cm disparaît

Résolution retenue (5 cm) → 40 × 40 = 1600 cellules
                           cohérente avec la précision du capteur
```

Le principe : **la résolution de la grille doit correspondre à la
précision du capteur**. Plus fin serait une illusion de précision ; plus
grossier perdrait de l'information réelle.

### 3.3 Les quatre états d'une cellule

```python
INCONNU  = 0   # jamais observée
LIBRE    = 1   # traversée par un faisceau, rien dedans
OBSTACLE = 2   # un faisceau s'y est arrêté
DILATE   = 3   # trop proche d'un obstacle pour le centre du robot
```

La distinction entre `INCONNU` et `LIBRE` est essentielle. Une cellule
inconnue n'est pas forcément vide : elle peut contenir un obstacle qu'on
n'a pas encore vu, par exemple derrière un autre objet.

Le robot ne doit donc **jamais planifier un chemin à travers une zone
inconnue** :

```python
def est_navigable(self, i, j):
    return self.valeur(i, j) == LIBRE     # INCONNU exclu
```

### 3.4 Conversion centimètres vers cellule

```
        j = ⌊x_cm / résolution⌋
        i = ⌊y_cm / résolution⌋
```

Le symbole ⌊ ⌋ désigne la partie entière — `int()` en Python, qui tronque
vers zéro.

```python
def cm_vers_cellule(self, x_cm, y_cm):
    j = int(x_cm / self.resolution_cm)
    i = int(y_cm / self.resolution_cm)
    return (i, j)
```

Vérification :

```
x = 0 cm    → j = int(0/5)   = 0     ← première colonne
x = 4,9 cm  → j = int(0,98)  = 0     ← encore la première
x = 5 cm    → j = int(1)     = 1     ← deuxième colonne
x = 199 cm  → j = int(39,8)  = 39    ← dernière colonne
```

La cellule 0 couvre donc l'intervalle [0, 5[ centimètres.

### 3.5 Conversion inverse

Pour repasser d'une cellule à des centimètres, on prend le **centre** de
la cellule :

```
        x_cm = (j + 0,5) × résolution
        y_cm = (i + 0,5) × résolution
```

```python
def cellule_vers_cm(self, i, j):
    x_cm = (j + 0.5) * self.resolution_cm
    y_cm = (i + 0.5) * self.resolution_cm
    return (x_cm, y_cm)
```

Le `+ 0,5` compte. Sans lui, on obtiendrait le **coin** de la cellule, ce
qui biaiserait toute la géométrie de 2,5 cm systématiquement — la moitié
d'une cellule.

```
Cellule j = 3, résolution 5 cm

Sans le +0,5 :  x = 3 × 5 = 15 cm    ← coin gauche
Avec le +0,5 :  x = 3,5 × 5 = 17,5 cm ← centre  ✓

        │        │        │        │
        │   j=3  │        │        │
        └────────┴────────┴────────┘
        15      20
             ↑
           17,5 = centre
```

### 3.6 L'indexation i, j

Convention adoptée : **i indexe y, j indexe x**.

```python
self.grille = np.full((self.nb_lignes, self.nb_colonnes), INCONNU)
#                       ↑ i, donc y     ↑ j, donc x
```

Cet ordre — ligne d'abord, colonne ensuite — est la convention des
matrices en mathématiques et des images en informatique. Elle est
contre-intuitive quand on vient de la géométrie, où on écrit toujours
(x, y).

Un point supplémentaire : dans notre grille, **i = 0 correspond à y = 0**,
c'est-à-dire le **bas** de l'arène. Or un SVG dessine la ligne 0 en
**haut** de l'écran. D'où l'inversion à l'export :

```python
def exporter(self):
    lignes = []
    for i in range(self.nb_lignes - 1, -1, -1):    # de 39 à 0
        lignes.append([...])
    return lignes
```

C'est exactement le genre de détail qui, oublié, produit une carte
retournée verticalement — et une longue séance de perplexité.

---

## 4. L'algorithme de Bresenham

### 4.1 Le problème

Chaque point de scan porte **deux** informations, et non une seule.

```
        « Obstacle à 145 cm dans la direction 30° »
        
        signifie aussi :
        
        « Rien entre 0 et 145 cm dans la direction 30° »
```

La seconde information est aussi précieuse que la première : c'est elle
qui remplit la carte d'espace navigable. Sans elle, la grille ne
contiendrait que des obstacles isolés dans un océan d'inconnu, et A\*
n'aurait nulle part où planifier.

Il faut donc marquer **toutes les cellules traversées** par le faisceau.

```
        robot                              obstacle
          ●───────────────────────────────────■
          ↑                                   ↑
          │  toutes ces cellules sont LIBRE   │ celle-ci est OBSTACLE
```

### 4.2 Pourquoi pas une interpolation simple

L'approche naïve serait d'interpoler :

```python
for t in range(0, 101):
    i = i0 + (t/100) * (i1 - i0)
    j = j0 + (t/100) * (j1 - j0)
    marquer(int(i), int(j))
```

Trois problèmes. Cela utilise des **flottants**, plus lents et sujets aux
arrondis. Le nombre de pas est arbitraire — trop peu et on saute des
cellules, trop et on en marque plusieurs fois. Et rien ne garantit que la
chaîne de cellules soit **connexe** : on peut sauter en diagonale et
laisser un trou par lequel A\* croirait pouvoir passer.

### 4.3 L'idée de Bresenham

L'algorithme, publié par Jack Bresenham en 1962, n'utilise que des
**entiers**. Son principe :

> Avancer d'une cellule à la fois sur l'axe dominant. Accumuler l'écart
> par rapport à la droite idéale. Quand cet écart dépasse un seuil,
> avancer aussi sur l'autre axe.

C'est une gestion d'erreur cumulée, sans division ni flottant.

### 4.4 Le code

```python
def _tracer_rayon(self, i0, j0, i1, j1):
    di = abs(i1 - i0)
    dj = abs(j1 - j0)

    pas_i = 1 if i0 < i1 else -1
    pas_j = 1 if j0 < j1 else -1

    erreur = dj - di
    i, j   = i0, j0

    while True:
        if i == i1 and j == j1:
            break                       # arrivée : ne pas marquer LIBRE

        self._marquer(i, j, LIBRE)

        erreur2 = 2 * erreur

        if erreur2 > -di:
            erreur -= di
            j      += pas_j

        if erreur2 < dj:
            erreur += dj
            i      += pas_i
```

### 4.5 Déroulé complet sur un exemple

Traçons de la cellule (0, 0) à la cellule (2, 5).

```
Initialisation :
    di = |2 − 0| = 2
    dj = |5 − 0| = 5
    pas_i = +1,  pas_j = +1
    erreur = dj − di = 5 − 2 = 3
    i = 0,  j = 0
```

| Étape | i, j | marque | erreur2 = 2×erreur | erreur2 > −di ? | erreur2 < dj ? | nouvelle erreur | nouveaux i, j |
|---|---|---|---|---|---|---|---|
| 1 | 0, 0 | LIBRE | 6 | 6 > −2 oui → j+1 | 6 < 5 non | 3−2 = 1 | 0, 1 |
| 2 | 0, 1 | LIBRE | 2 | 2 > −2 oui → j+1 | 2 < 5 oui → i+1 | 1−2+5 = 4 | 1, 2 |
| 3 | 1, 2 | LIBRE | 8 | 8 > −2 oui → j+1 | 8 < 5 non | 4−2 = 2 | 1, 3 |
| 4 | 1, 3 | LIBRE | 4 | 4 > −2 oui → j+1 | 4 < 5 oui → i+1 | 2−2+5 = 5 | 2, 4 |
| 5 | 2, 4 | LIBRE | 10 | 10 > −2 oui → j+1 | 10 < 5 non | 5−2 = 3 | 2, 5 |
| 6 | 2, 5 | — | — | — | — | — | arrivée, `break` |

Le chemin tracé :

```
        j →  0    1    2    3    4    5
        i
        0   [·]  [·]   ·    ·    ·    ·
        1    ·    ·   [·]  [·]   ·    ·
        2    ·    ·    ·    ·   [·]  [■]

        [·] = marqué LIBRE
        [■] = l'obstacle, non marqué par cette fonction
```

Cinq cellules marquées, une chaîne connexe, aucun trou, aucune division.
C'est exactement ce qu'on voulait.

### 4.6 Le break avant de marquer

```python
if i == i1 and j == j1:
    break                    # sortir AVANT de marquer
self._marquer(i, j, LIBRE)
```

L'ordre est crucial. La cellule d'arrivée contient l'**obstacle**. La
marquer `LIBRE` l'effacerait — et le mur disparaîtrait de la carte.

C'est `ajouter_scan()` qui la marque, juste après :

```python
self._tracer_rayon(i_robot, j_robot, i, j)   # les cellules avant
self._marquer(i, j, OBSTACLE)                 # la cellule d'arrivée
```

---

## 5. La règle de priorité des cellules

### 5.1 Le problème du bord d'objet

Un même point de l'espace est traversé par plusieurs faisceaux, sous des
angles différents. Sur le bord d'un objet, cela crée un conflit.

```
        Faisceau A  ───────────────► ■  s'arrête sur l'objet
        Faisceau B  ─────────────────────►  passe juste à côté

        Les deux traversent la cellule marquée ↑
```

Si le faisceau B est traité après A, il pourrait effacer l'obstacle
détecté par A. Les bords des objets seraient **rongés**, et la carte les
montrerait plus petits qu'ils ne sont.

### 5.2 La règle

```
        OBSTACLE  >  LIBRE  >  INCONNU
```

Un obstacle détecté ne peut jamais être dégradé.

```python
def _marquer(self, i, j, valeur):
    if not self.est_dans_grille(i, j):
        return

    actuel = self.grille[i][j]

    if valeur == OBSTACLE:
        self.grille[i][j] = OBSTACLE          # toujours accepté

    elif valeur == LIBRE and actuel == INCONNU:
        self.grille[i][j] = LIBRE             # seulement si inconnu
```

Un `LIBRE` n'écrase donc qu'un `INCONNU`, jamais un `OBSTACLE`.

### 5.3 Le choix conservateur

Cette règle est **pessimiste** : en cas de doute, on garde l'obstacle.
C'est le bon choix en robotique. Une carte qui surestime légèrement les
obstacles fait perdre un peu d'espace navigable. Une carte qui les
sous-estime fait heurter des murs.

Le principe général : **quand deux informations se contredisent, retenir
celle dont l'erreur est la moins grave.**

---

## 6. La dilatation et l'espace des configurations

### 6.1 Le problème

Sur la carte, on ne suit qu'**un point** : le centre du robot. Mais le
robot occupe 30 × 20 cm.

```
        ████████  mur
        ┌──────┐
        │  ●   │   ← le centre est dans une cellule LIBRE
        └──────┘      mais la carrosserie touche le mur
```

Un chemin qui passe par cette cellule est déclaré valide et provoque une
collision.

### 6.2 Les deux solutions possibles

**Vérifier l'encombrement à chaque cellule.** Pour chaque position
candidate, tester si le rectangle complet du robot entre en collision.
Correct, mais coûteux : A\* explore des centaines de cellules, et il
faudrait tester une trentaine de cellules à chacune. Et il faudrait tenir
compte de l'orientation du robot, qui change en cours de route.

**Grossir les obstacles une fois pour toutes.** On épaissit chaque
obstacle du rayon du robot. Ensuite, A\* peut traiter le robot comme un
point.

C'est la seconde qu'on retient. Elle est plus rapide, plus simple, et
c'est la solution standard en robotique.

### 6.3 Le concept

Cette transformation s'appelle le passage à l'**espace des
configurations**. L'idée générale :

> Transformer un problème difficile — déplacer un objet étendu — en un
> problème simple — déplacer un point — en payant le prix une seule fois
> au moment de construire la carte.

```
Grille réelle                Grille dilatée (celle qu'A* utilise)

████████████████             ████████████████
█              █             ████▒▒▒▒▒▒▒▒████    ▒ interdit au CENTRE
█      ■       █      →      ████▒▒▓▓▓▒▒▒████    ▓ obstacle grossi
█              █             ████▒▒▒▒▒▒▒▒████
████████████████             ████████████████

Si le centre est dans une cellule blanche,
le robot entier passe. Garanti.
```

Un point qui surprend souvent : la carrosserie du robot a parfaitement le
droit de **survoler** les cellules dilatées. L'objet réel n'est qu'au
centre du renflement. Ce sont les positions du **centre** qui sont
interdites, pas les positions de la carrosserie.

### 6.4 Le calcul du rayon

```
        Dimensions du robot : 30 × 20 cm
        Demi-plus-grande-dimension : 30 / 2 = 15 cm
        Marge de sécurité : 5 cm
        ─────────────────────────────────
        Rayon de dilatation : 20 cm = 4 cellules
```

Un choix plus rigoureux prendrait la **demi-diagonale**, qui garantit la
sûreté quelle que soit l'orientation :

```
        demi-diagonale = √(15² + 10²) = √325 ≈ 18 cm
```

Nous retenons 20 cm, qui couvre ce cas avec une marge. Une valeur plus
grande sécurise davantage mais réduit l'espace navigable ; une valeur plus
petite risque les frottements.

### 6.5 La dilatation circulaire

```python
def dilater(self, rayon_cm=RAYON_DILATATION_CM):
    rayon_cellules = int(math.ceil(rayon_cm / self.resolution_cm))

    obstacles = np.argwhere(self.grille == OBSTACLE)     # instantané

    for i_obs, j_obs in obstacles:
        for di in range(-rayon_cellules, rayon_cellules + 1):
            for dj in range(-rayon_cellules, rayon_cellules + 1):

                distance = math.hypot(di, dj) * self.resolution_cm
                if distance > rayon_cm:
                    continue                 # hors du disque

                i, j = i_obs + di, j_obs + dj
                if not self.est_dans_grille(i, j):
                    continue
                if self.grille[i][j] == OBSTACLE:
                    continue                 # ne pas écraser un vrai obstacle
                if self.grille[i][j] != DILATE:
                    self.grille[i][j] = DILATE
```

Le test `math.hypot(di, dj)` — qui calcule √(di² + dj²) — donne une
dilatation **circulaire** et non carrée.

```
Dilatation carrée              Dilatation circulaire
▓▓▓▓▓                            ▓▓▓
▓▓▓▓▓                           ▓▓▓▓▓
▓▓■▓▓                           ▓▓■▓▓
▓▓▓▓▓                           ▓▓▓▓▓
▓▓▓▓▓                            ▓▓▓

Les coins seraient interdits    Les coins restent libres
inutilement (√2 × rayon)        → plus d'espace navigable
```

### 6.6 Pourquoi photographier les obstacles d'abord

```python
obstacles = np.argwhere(self.grille == OBSTACLE)     # AVANT la boucle
```

Sans cette photographie préalable, la dilatation se **propagerait
indéfiniment** : les cellules dilatées seraient à leur tour prises pour
des obstacles à dilater, et de proche en proche toute la grille
deviendrait interdite.

C'est un piège classique quand on modifie une structure pendant qu'on la
parcourt.

### 6.7 Pourquoi DILATE et non OBSTACLE

Les cellules dilatées gardent une valeur **distincte**. On aurait pu les
marquer `OBSTACLE`, ce qui aurait simplifié `est_navigable()`.

La raison est la détection des murs, qui vient ensuite. Elle a besoin des
obstacles **réels** :

```python
def obstacles_cm(self):
    return [self.cellule_vers_cm(i, j) for i, j in self.obstacles()]
    #                                       ↑ uniquement OBSTACLE
```

Si tout était confondu, la régression linéaire porterait sur des murs
artificiellement épaissis de 20 cm, et la droite trouvée serait décalée.

---

## 7. Le double scan et la fusion

### 7.1 Le problème

Le servo SG90 ne dépasse pas 180°. Dans une arène fermée où le robot peut
être orienté n'importe comment, la moitié de l'environnement reste dans
son dos.

### 7.2 La solution

Le robot lui-même pivote.

```
Scan 1         : servo de 0° à 180°
Rotation 180°  : le robot pivote, mesuré au gyroscope
Scan 2         : servo de 0° à 180°
Fusion         : nuage de 360°
```

### 7.3 La formule de fusion

Les points du second scan doivent être décalés de l'angle de rotation
réellement effectué :

```
        θ_fusionné = θ_scan2 + Δφ
```

où Δφ est la rotation **mesurée**, pas la valeur théorique.

```python
# rotation demandée : 180°
# rotation réellement mesurée par le gyroscope : 178,4°
delta_phi = 178.4

points_fusionnes = points_scan1 + [
    ((angle + delta_phi) % 360, distance)
    for angle, distance in points_scan2
]
```

### 7.4 Pourquoi l'angle mesuré et non 180

Le robot ne tourne jamais exactement de 180°. La marge d'inertie de
`deplacement.py` l'arrête volontairement 3° avant la cible, et le
dépassement réel varie.

```
Avec Δφ = 180 supposé, alors que la rotation réelle vaut 178,4° :
    → tous les points du scan 2 sont décalés de 1,6°
    → à 150 cm, cela représente une erreur latérale de :
      150 × sin(1,6°) ≈ 4,2 cm
```

Quatre centimètres, soit presque une cellule de grille. En utilisant
l'angle mesuré, l'erreur retombe sous le degré.

Le principe déjà rencontré : **mesurer plutôt que supposer**.

### 7.5 Le modulo 360

```python
(angle + delta_phi) % 360
```

Un angle de 190° + 178,4° donne 368,4°, ce qui n'a pas de sens comme
indice. Le modulo le ramène à 8,4°, ce qui désigne la même direction.

---

## 8. Détection des murs par régression

### 8.1 Le problème

Parmi les centaines de points obstacles, lesquels appartiennent à un
mur ? Un mur est une **droite** : ses points sont alignés.

Il faut donc pouvoir répondre à deux questions : quelle est la meilleure
droite passant par un ensemble de points, et ces points sont-ils
suffisamment alignés pour qu'on parle d'un mur ?

### 8.2 La régression linéaire classique et sa limite

La formule habituelle cherche une droite `y = ax + b` minimisant la
somme des carrés des écarts :

```
        a = (n·Σxy − Σx·Σy) / (n·Σx² − (Σx)²)
        b = (Σy − a·Σx) / n
```

Cette formule a un défaut fatal ici : elle **échoue pour un mur
vertical**. Si tous les points ont le même x, le dénominateur
`n·Σx² − (Σx)²` vaut zéro, et la pente `a` tend vers l'infini.

Or dans une arène carrée, deux murs sur quatre sont verticaux.

### 8.3 La méthode robuste — direction principale

On cherche plutôt le **vecteur directeur** de la droite, ce qui
fonctionne dans toutes les orientations.

**Étape 1 — le centre de gravité.**

```
        x̄ = (Σ x_k) / n
        ȳ = (Σ y_k) / n
```

La droite cherchée passe nécessairement par ce point.

**Étape 2 — les moments centrés.**

```
        S_xx = Σ (x_k − x̄)²
        S_yy = Σ (y_k − ȳ)²
        S_xy = Σ (x_k − x̄)(y_k − ȳ)
```

Ces trois quantités décrivent comment le nuage de points est étalé.
`S_xx` mesure l'étalement horizontal, `S_yy` le vertical, `S_xy` la
corrélation entre les deux.

**Étape 3 — l'angle de la direction principale.**

```
        α = ½ · atan2(2·S_xy , S_xx − S_yy)

        u = (cos α , sin α)
```

Le vecteur `u` est unitaire et pointe le long de la droite. Cette formule
fonctionne pour toute orientation, y compris verticale.

```python
import math

def direction_principale(points):
    n = len(points)
    x_moy = sum(p[0] for p in points) / n
    y_moy = sum(p[1] for p in points) / n

    s_xx = sum((p[0] - x_moy) ** 2 for p in points)
    s_yy = sum((p[1] - y_moy) ** 2 for p in points)
    s_xy = sum((p[0] - x_moy) * (p[1] - y_moy) for p in points)

    alpha = 0.5 * math.atan2(2 * s_xy, s_xx - s_yy)
    u = (math.cos(alpha), math.sin(alpha))

    return (x_moy, y_moy), u
```

### 8.4 Le test d'alignement

Une droite existe toujours ; encore faut-il que les points y soient
vraiment. On mesure leur **écart à la droite**.

Le vecteur **normal** à la droite s'obtient par rotation de 90° du
vecteur directeur :

```
        u = (u_x , u_y)      →      n = (−u_y , u_x)
```

L'écart d'un point à la droite est alors la projection sur cette
normale :

```
        écart_k = |(x_k − x̄)·n_x + (y_k − ȳ)·n_y|
```

On agrège par la moyenne quadratique :

```
        écart_RMS = √( Σ écart_k² / n )
```

```python
def ecart_rms(points, centre, u):
    n_vec = (-u[1], u[0])           # normale
    x_moy, y_moy = centre

    somme = 0.0
    for x, y in points:
        d = (x - x_moy) * n_vec[0] + (y - y_moy) * n_vec[1]
        somme += d * d

    return math.sqrt(somme / len(points))
```

Le critère de décision :

```
        écart_RMS < TOLERANCE_ALIGNEMENT_CM   →  c'est un mur
        écart_RMS ≥ TOLERANCE_ALIGNEMENT_CM   →  ce n'est pas une droite
```

Avec une tolérance de 5 cm — une cellule de grille — le test est
raisonnable : il accepte le bruit du capteur et la discrétisation, mais
rejette un nuage désorganisé.

### 8.5 Vérification numérique

Prenons cinq points parfaitement alignés à la verticale, en x = 100 :

```
Points : (100,20) (100,40) (100,60) (100,80) (100,100)

x̄ = 100,  ȳ = 60

S_xx = 0 + 0 + 0 + 0 + 0 = 0
S_yy = (−40)² + (−20)² + 0 + 20² + 40² = 1600+400+0+400+1600 = 4000
S_xy = 0  (car tous les x − x̄ sont nuls)

α = ½ · atan2(0 , 0 − 4000)
  = ½ · atan2(0, −4000)
  = ½ · π
  = π/2  =  90°

u = (cos 90°, sin 90°) = (0, 1)      ← vertical ✓
```

La méthode trouve correctement une direction verticale, là où la
régression classique aurait divisé par zéro.

L'écart RMS vaut ici exactement 0, puisque les points sont parfaitement
alignés.

### 8.6 Distinguer mur et objet

Deux critères se combinent, et le premier est le plus simple :

| Type | Points consécutifs | Alignement |
|---|---|---|
| Mur | plus de 15 | oui |
| Objet isolé | moins de 8 | non pertinent |

Un mur de 2 m vu à un mètre occupe une large plage angulaire et génère
des dizaines de points. Un objet de 5 cm en génère deux ou trois.

Le seuil sur le **nombre** de points filtre donc l'essentiel avant même
de tester l'alignement — ce qui économise du calcul et évite de tester
l'alignement de trois points, ce qui n'aurait aucun sens statistique.

---

## 9. Détection des poubelles par renflements

### 9.1 L'idée clé

Les poubelles sont **collées au mur**. Elles ne forment donc pas des
objets isolés au milieu de l'arène : elles forment des **saillies** dans
le profil du mur.

C'est ce qui rend la détection robuste, et c'est la conséquence directe
d'une contrainte physique de l'arène.

### 9.2 Le changement de coordonnées

Une fois la droite du mur connue — centre `(x̄, ȳ)` et direction `u` — on
exprime chaque point obstacle dans le repère du mur.

```
        s = (x − x̄)·u_x + (y − ȳ)·u_y        position LE LONG du mur
        h = (x − x̄)·n_x + (y − ȳ)·n_y        distance AU mur
```

Ce sont deux **produits scalaires**. Le premier projette sur la
direction du mur, le second sur sa normale.

```python
def coordonnees_mur(point, centre, u):
    n_vec = (-u[1], u[0])
    dx = point[0] - centre[0]
    dy = point[1] - centre[1]

    s = dx * u[0]     + dy * u[1]        # le long du mur
    h = dx * n_vec[0] + dy * n_vec[1]    # perpendiculaire

    return s, h
```

### 9.3 Le profil

En traçant `h` en fonction de `s`, on obtient le profil du mur.

```
h (distance au mur)
    │
21,5├──┐  ┌────┐  ┌────┐  ┌────┐  ┌────┐
    │  │  │    │  │    │  │    │  │    │
   0├──┴──┘    └──┘    └──┘    └──┘    └────  ← ligne du mur
    │     P1       P2       P3       P4
    └─────────────────────────────────────► s (le long du mur)
```

Les poubelles apparaissent comme quatre plateaux à `h ≈ 21,5 cm`.

**Un point qui surprend** : dans les distances **mesurées** par le
TF-Luna, ces saillies apparaissent comme des **creux**, puisqu'un objet
plus proche donne une distance plus petite. C'est en changeant de repère —
en passant à `h`, la distance au mur — qu'on retrouve des bosses.

### 9.4 Les critères de détection

Un groupe de points forme une poubelle si les trois conditions sont
réunies.

**Saillie du bon ordre de grandeur.** `h` proche de la profondeur
attendue.

```
        |h − POUBELLE_PROFONDEUR_CM| < tolérance
        |h − 21,5| < 8
```

**Largeur du bon ordre de grandeur.** L'étendue en `s` proche de la
largeur attendue.

```
        |Δs − POUBELLE_LARGEUR_CM| < tolérance
        |Δs − 22,4| < 8
```

**Assez de points.** Pour éliminer les mesures isolées.

```
        nombre de points ≥ POINTS_MIN_POUBELLE
        nombre de points ≥ 5
```

### 9.5 L'espacement régulier

Le quatrième critère porte sur l'ensemble des groupes détectés : leurs
espacements doivent être réguliers.

```
        Entraxe = largeur + espacement bord à bord
                = 22,4 + 30
                = 52,4 cm
```

```python
ENTRAXE_CM = POUBELLE_LARGEUR_CM + POUBELLE_ESPACEMENT_CM
```

Pour quatre poubelles triées par `s`, on calcule les trois écarts
consécutifs et on vérifie qu'ils sont tous proches de l'entraxe.

### 9.6 Vérification de la géométrie de l'arène

```
        Rangée complète = 4 × 22,4 + 3 × 30
                        = 89,6 + 90
                        = 179,6 cm

        Marge sur un mur de 200 cm = (200 − 179,6) / 2
                                   = 10,2 cm de chaque côté
```

La rangée occupe **90 % du mur**. C'est une signature massive.

Calculons ce qu'elle représente dans le scan, vue depuis un mètre :

```
        Angle occupé par une poubelle :
        2 · atan(11,2 / 100) = 12,8°

        Angle occupé par un intervalle :
        2 · atan(15 / 100) = 17,1°
```

Douze à dix-sept degrés par élément. Avec une résolution effective de
1,71° par pas de servo, cela fait sept à dix points de mesure par
élément — largement au-dessus du seuil de cinq.

La détection est donc confortable, et ce n'est pas un hasard : c'est la
géométrie de l'arène qui la rend facile.

### 9.7 Robustesse à l'occultation

Un objet posé devant une poubelle **n'est pas en contact avec le mur**.
Dans le profil, il apparaît à une valeur de `h` qui ne correspond ni à 0
— la ligne du mur — ni à 21,5 cm — la ligne des poubelles.

```
h
    │
 40 │           ▓▓          ← objet détaché, h ≈ 40 : écarté
21,5├──┐  ┌────┐  ┌────┐  ┌────┐
    │  │  │    │  │    │  │    │
   0├──┴──┘    └──┘    └──┘    └───
    │     P1       P2       P3
```

Il est donc **écarté par le critère de saillie**, pas confondu avec une
poubelle.

Et si un objet masque complètement une poubelle, l'extrapolation prend le
relais.

---

## 10. Le repère de l'arène et l'ordre des poubelles

C'est la partie la plus élégante du raisonnement, et celle qui répond à
la question : comment le robot sait-il **laquelle** des quatre poubelles
est laquelle, depuis n'importe quelle position ?

### 10.1 La propriété d'invariance

Le robot est **toujours à l'intérieur de l'arène**. Il regarde donc
toujours le mur des poubelles **depuis le même côté**.

```
                mur des poubelles
        ──[P1]──[P2]──[P3]──[P4]──────
        │                            │
        │   ●B                       │
        │              ●A            │
        │                        ●C  │
        └────────────────────────────┘

  Depuis A → P1 P2 P3 P4
  Depuis B → P1 P2 P3 P4
  Depuis C → P1 P2 P3 P4
```

L'analogie est celle d'un texte écrit sur un mur : il se lit dans le même
sens depuis n'importe quel point de la pièce. Il ne s'inverserait qu'en
passant **derrière** le mur — ce que le robot ne peut jamais faire.

### 10.2 Le piège à éviter

L'ordre perçu est invariant, mais la notion de « gauche du robot » ne
l'est **pas** : elle dépend de son orientation, qui est arbitraire au
départ.

```
Robot orienté vers le nord  → P1 est à sa gauche
Robot orienté vers le sud   → P1 est à sa droite
```

Il faut donc raisonner dans le **repère de l'arène**, pas dans celui du
robot. C'est exactement le genre de confusion annoncée en section 1.

### 10.3 L'ambiguïté du vecteur directeur

La régression fournit un vecteur `u` le long du mur. Mais **son sens est
arbitraire** : la formule `α = ½·atan2(...)` peut retourner `u` ou `−u`
selon la disposition des points.

```
        u possible :  ────────►
        ou            ◄────────
```

Sans lever cette ambiguïté, l'ordre des poubelles serait aléatoire d'un
scan à l'autre. Il faut donc une règle **déterministe**.

### 10.4 La normale intérieure

L'astuce consiste à utiliser une information dont on est certain : **le
robot est dedans**.

On construit le vecteur qui va du mur vers le robot :

```
        n_int = position_robot − centre_du_mur
```

Ce vecteur pointe **toujours** vers l'intérieur de l'arène, quelle que
soit la position du robot.

### 10.5 Le produit vectoriel comme arbitre

En deux dimensions, le produit vectoriel de deux vecteurs se réduit à un
seul nombre — la composante selon z :

```
        u × n = u_x · n_y − u_y · n_x
```

Son **signe** indique si le couple `(u, n)` tourne dans le sens direct
— antihoraire — ou indirect.

```
Signe positif  →  (u, n) est une base directe
Signe négatif  →  (u, n) est une base indirecte
```

On impose donc arbitrairement, mais de façon fixe, que la base soit
directe :

```python
sens = u[0] * n_int[1] - u[1] * n_int[0]

if sens < 0:
    u = (-u[0], -u[1])          # inverser pour rendre la base directe
```

Ce test tient en une ligne, et il **détermine complètement** le sens de
`u`. Le même mur, vu depuis n'importe quelle position intérieure, donnera
toujours le même `u`.

### 10.6 Le tri par projection

Une fois `u` fixé, on trie les poubelles par leur **projection** sur `u` —
c'est-à-dire leur coordonnée `s` le long du mur :

```python
poubelles_ordonnees = sorted(
    poubelles_detectees,
    key=lambda p: (p[0] - centre[0]) * u[0] + (p[1] - centre[1]) * u[1]
)
```

L'index 0 correspond alors toujours à la même poubelle physique.

### 10.7 La correspondance avec les formes

```python
ORDRE_POUBELLES = ['cube', 'pave', 'sphere', 'cylindre']
```

Cette liste, dans `config.py`, associe chaque position à un type d'objet.
Elle est modifiable depuis l'interface web — ce qui permet de changer la
disposition de l'arène sans toucher au code.

### 10.8 Vérification numérique complète

Prenons une situation concrète. Le mur des poubelles est le mur du haut,
en y = 200. Le robot est au centre de l'arène, en (100, 100).

```
Étape 1 — points du mur détectés, centre de gravité :
        centre = (100, 200)

Étape 2 — direction principale trouvée par régression :
        u = (−1, 0)          ← la formule a pu retourner ce sens

Étape 3 — normale intérieure :
        n_int = (100 − 100 , 100 − 200) = (0, −100)

Étape 4 — produit vectoriel :
        sens = u_x · n_y − u_y · n_x
             = (−1)·(−100) − (0)·(0)
             = 100
             > 0  →  base directe, u conservé

Étape 5 — projection des poubelles sur u = (−1, 0) :
        P située à x = 40  →  s = (40 − 100)·(−1) + 0 = +60
        P située à x = 92  →  s = (92 − 100)·(−1) = +8
        P située à x = 144 →  s = (144 − 100)·(−1) = −44
        P située à x = 196 →  s = (196 − 100)·(−1) = −96

Étape 6 — tri par s croissant :
        −96 → x=196    (index 0)
        −44 → x=144    (index 1)
        +8  → x=92     (index 2)
        +60 → x=40     (index 3)
```

L'ordre obtenu va de x = 196 vers x = 40, c'est-à-dire de la droite vers
la gauche de l'arène. C'est un ordre **arbitraire mais déterministe** : la
même règle appliquée depuis n'importe quelle position intérieure donnera
toujours ce même ordre.

Il suffit alors que `ORDRE_POUBELLES` corresponde à cette convention, ce
qui se vérifie une fois lors de la première mise en service.

### 10.9 Vérification que la position du robot ne change rien

Reprenons avec le robot en (30, 50), près du coin inférieur gauche.

```
        n_int = (30 − 100 , 50 − 200) = (−70, −150)

        sens = u_x · n_y − u_y · n_x
             = (−1)·(−150) − (0)·(−70)
             = 150
             > 0  →  même conclusion, u conservé
```

Le signe est le même. L'ordre des poubelles est identique.

C'est la démonstration de l'invariance : tant que le robot est du même
côté du mur — donc à l'intérieur — le produit vectoriel garde le même
signe.

---

## 11. Extrapolation et vérification

### 11.1 Reconstruire une poubelle occultée

L'espacement étant régulier, **deux poubelles vues suffisent** à
reconstruire les quatre positions.

```
Vues        : P1 ....... P3 ... P4
Écart P1→P3 : 104,8 cm  =  2 × entraxe
Pas déduit  : 104,8 / 2 = 52,4 cm
Reconstruit : P2 = P1 + 52,4 le long de u
```

```python
def extrapoler(poubelles_s, entraxe_cm, tolerance_cm):
    """
    Insère les positions manquantes détectées par un écart
    multiple de l'entraxe.
    """
    complet = [poubelles_s[0]]

    for k in range(1, len(poubelles_s)):
        ecart = poubelles_s[k] - poubelles_s[k - 1]
        multiple = round(ecart / entraxe_cm)

        # Insérer les positions intermédiaires manquantes
        for m in range(1, multiple):
            complet.append(poubelles_s[k - 1] + m * entraxe_cm)

        complet.append(poubelles_s[k])

    return complet
```

Le `round(ecart / entraxe_cm)` identifie combien d'entraxes séparent deux
poubelles vues :

```
        écart 52,4  → 52,4/52,4  = 1,0  → round = 1  → aucune manquante
        écart 104,8 → 104,8/52,4 = 2,0  → round = 2  → une manquante
        écart 157,2 → 157,2/52,4 = 3,0  → round = 3  → deux manquantes
```

### 11.2 Le contrôle de cohérence

Après tri et extrapolation, on vérifie les trois écarts :

| Observation | Interprétation | Action |
|---|---|---|
| trois écarts ≈ entraxe | détection complète | continuer |
| un écart ≈ 2 × entraxe | une poubelle occultée | extrapoler |
| écarts incohérents | faux positif | relancer un scan ailleurs |

Le troisième cas est important à prévoir. Si la détection a confondu un
objet avec une poubelle, les écarts ne seront ni des entraxes simples ni
des multiples. Mieux vaut alors **refuser la carte** que de partir sur une
correspondance fausse — un déchet déposé dans la mauvaise poubelle est
plus dommageable qu'un scan supplémentaire.

C'est encore le principe « échouer bruyamment » : détecter l'incohérence
et le signaler, plutôt que de continuer avec des données douteuses.

---

## 12. De la grille à l'itinéraire

### 12.1 Ce que la grille fournit à A\*

```python
def est_navigable(self, i, j):
    return self.valeur(i, j) == LIBRE
```

Une seule fonction. A\* n'a besoin de rien d'autre : pour chaque cellule
candidate, il demande « puis-je y aller ? » et la grille répond.

Toute la complexité — tracé de rayon, dilatation, distinction entre
inconnu et libre — est **encapsulée** derrière ce booléen. C'est ce qui
rend A\* simple à écrire.

### 12.2 Pourquoi INCONNU n'est pas navigable

Une cellule jamais observée peut contenir un obstacle. Autoriser A\* à la
traverser produirait des chemins qui semblent valides mais mènent droit
dans un mur invisible.

Le choix est conservateur : **le robot ne s'aventure que là où il a vu**.

Cela a une conséquence pratique : si la couverture du scan est
insuffisante, A\* peut ne trouver aucun chemin alors qu'il en existe un.
La réponse est alors de scanner davantage, pas d'assouplir le critère.

### 12.3 Le lien avec la suite

A\* mérite son propre traitement — heuristique, file de priorité,
reconstruction du chemin. Il sera couvert avec son code.

Ce qu'il faut retenir ici : **la qualité du chemin dépend entièrement de
la qualité de la grille**. Un A\* parfait sur une carte fausse produit un
chemin faux. C'est pourquoi ce document est plus long que celui qui
traitera de l'algorithme lui-même.

---

## Récapitulatif des formules

| Objet | Formule |
|---|---|
| Polaire → cartésien | `x = d·cos θ` , `y = d·sin θ` |
| Degrés → radians | `rad = deg × π/180` |
| Centimètres → cellule | `j = ⌊x/r⌋` , `i = ⌊y/r⌋` |
| Cellule → centimètres | `x = (j+0,5)·r` , `y = (i+0,5)·r` |
| Bresenham, erreur initiale | `e = dj − di` |
| Bresenham, test | `e2 = 2e` ; `e2 > −di` → pas en j ; `e2 < dj` → pas en i |
| Dilatation, distance | `√(di² + dj²) × r` |
| Centre de gravité | `x̄ = Σx/n` , `ȳ = Σy/n` |
| Moments centrés | `S_xx = Σ(x−x̄)²` , `S_xy = Σ(x−x̄)(y−ȳ)` |
| Direction principale | `α = ½·atan2(2S_xy , S_xx − S_yy)` |
| Vecteur directeur | `u = (cos α , sin α)` |
| Normale | `n = (−u_y , u_x)` |
| Position le long du mur | `s = (x−x̄)u_x + (y−ȳ)u_y` |
| Distance au mur | `h = (x−x̄)n_x + (y−ȳ)n_y` |
| Écart quadratique moyen | `√(Σ h² / n)` |
| Produit vectoriel 2D | `u × n = u_x n_y − u_y n_x` |
| Entraxe des poubelles | `largeur + espacement = 22,4 + 30 = 52,4` |
| Angle occupé par un objet | `2·atan(demi_largeur / distance)` |
| Fusion double scan | `θ_fusionné = θ_scan2 + Δφ_mesuré` |

---

## Ce qu'il faut retenir

**Trois repères, jamais confondus.** Capteur en polaire, robot en
cartésien mobile, arène en cartésien fixe. Chaque conversion est
explicite.

**Un point de scan porte deux informations.** L'obstacle à la fin, et le
vide sur tout le trajet. Bresenham exploite la seconde.

**La dilatation transforme un problème difficile en un problème simple.**
Déplacer un rectangle devient déplacer un point, en payant une fois le
coût au moment de construire la carte.

**La régression classique échoue sur les murs verticaux.** La direction
principale par `atan2` fonctionne dans toutes les orientations.

**Le produit vectoriel lève l'ambiguïté du repère.** Une ligne de code,
et l'ordre des poubelles devient invariant — parce que le robot est
toujours à l'intérieur de l'arène.

**Une carte douteuse doit être refusée, pas rafistolée.** Les contrôles de
cohérence existent pour ça.

Le dernier fichier, `cours_05_interface.md`, traite de Flask, du modèle à
un processus et deux fils d'exécution, et de l'état partagé.
