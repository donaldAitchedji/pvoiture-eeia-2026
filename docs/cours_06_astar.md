# Cours 06 — A\* et la planification de chemin

## Du plus court chemin à la tournée complète

> **Obsolète — A\* n'est plus utilisé dans ce projet.** La cartographie
> par grille d'occupation, dont A\* dépendait, était construite à partir
> du scan TF-Luna — devenu impraticable (portée utile ~24 cm avec le
> montage actuel, voir cours 01 section 1.9). La navigation passe à une
> approche par caméra + marqueurs ArUco, dont l'algorithme de
> planification reste à définir. Ce document est conservé pour sa valeur
> algorithmique — Dijkstra, heuristiques admissibles, tas binaire,
> problème du voyageur de commerce — mais son code ne sera pas intégré
> tel quel.

Ce document traite de code **non encore écrit**. Il présente les
algorithmes, les formules et les choix de conception avant
l'implémentation, de sorte que la lecture du code qui viendra soit une
confirmation plutôt qu'une découverte.

Deux problèmes distincts, souvent confondus, y sont traités.

**Aller d'un point à un autre** en évitant les obstacles. C'est A\*, un
problème bien résolu.

**Passer par tous les objets** dans le meilleur ordre. C'est le problème
du voyageur de commerce, qui est d'une autre nature — et beaucoup plus
difficile.

---

## Table des matières

1. [Le problème](#1-le-problème)
2. [Le graphe caché dans la grille](#2-le-graphe-caché-dans-la-grille)
3. [Dijkstra, pour comprendre A\*](#3-dijkstra-pour-comprendre-a)
4. [A\* et l'heuristique](#4-a-et-lheuristique)
5. [Le choix de l'heuristique](#5-le-choix-de-lheuristique)
6. [La file de priorité](#6-la-file-de-priorité)
7. [L'algorithme complet](#7-lalgorithme-complet)
8. [Déroulé sur un exemple](#8-déroulé-sur-un-exemple)
9. [Le lissage du chemin](#9-le-lissage-du-chemin)
10. [Le problème de la tournée](#10-le-problème-de-la-tournée)
11. [La replanification dynamique](#11-la-replanification-dynamique)

---

## 1. Le problème

La grille est construite. Le robot est en (10, 10), un objet en (30, 25).
Entre les deux, des murs, des poubelles, d'autres objets.

```
        ████████████████████████
        ██▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒██
        ██▒·····················██
        ██▒·····▓▓▓▓▓··········██
        ██▒·····▓▓▓▓▓·····◎····██     ◎ objectif
        ██▒·····▓▓▓▓▓··········██     ▓ obstacle dilaté
        ██▒····················██     ● robot
        ██▒··●·················██
        ████████████████████████
```

Quel chemin suivre ? Et surtout : comment trouver le **plus court** sans
essayer tous les chemins possibles, dont le nombre est astronomique ?

---

## 2. Le graphe caché dans la grille

### 2.1 Le changement de point de vue

Une grille est un **graphe** : chaque cellule est un sommet, chaque
voisinage une arête.

```
        Grille                    Graphe équivalent

        ┌───┬───┬───┐             (0,0)──(0,1)──(0,2)
        │   │   │   │               │      │      │
        ├───┼───┼───┤             (1,0)──(1,1)──(1,2)
        │   │   │   │               │      │      │
        └───┴───┴───┘             (2,0)──(2,1)──(2,2)
```

Ce changement de point de vue est essentiel : il permet d'appliquer des
algorithmes de graphes vieux de soixante ans, parfaitement maîtrisés.

### 2.2 Connexité 4 ou 8

Deux façons de définir le voisinage.

```
Connexité 4                      Connexité 8

        ·  N  ·                      NO  N  NE
        O  ●  E                      O   ●  E
        ·  S  ·                      SO  S  SE
```

Avec la connexité 4, le robot ne peut aller que dans quatre directions.
Les chemins ont un aspect en escalier, plus longs que nécessaire.

Avec la connexité 8, il peut couper en diagonale. Les chemins sont plus
courts et plus naturels.

**Notre choix : connexité 8**, avec une nuance importante sur le coût.

### 2.3 Le coût d'une arête

Un déplacement diagonal est plus long qu'un déplacement orthogonal.

```
        Déplacement orthogonal : 1 cellule       → coût 1
        Déplacement diagonal   : √2 ≈ 1,414      → coût √2
```

C'est le théorème de Pythagore : la diagonale d'un carré de côté 1 vaut
√2.

Ignorer cette distinction — donner le coût 1 à tous les déplacements —
conduirait A\* à préférer systématiquement les diagonales, produisant des
chemins réellement plus longs qu'annoncé.

```python
COUT_ORTHOGONAL = 1.0
COUT_DIAGONAL   = 1.41421356      # racine de 2

VOISINS = [
    (-1,  0, COUT_ORTHOGONAL),    # nord
    ( 1,  0, COUT_ORTHOGONAL),    # sud
    ( 0, -1, COUT_ORTHOGONAL),    # ouest
    ( 0,  1, COUT_ORTHOGONAL),    # est
    (-1, -1, COUT_DIAGONAL),      # nord-ouest
    (-1,  1, COUT_DIAGONAL),      # nord-est
    ( 1, -1, COUT_DIAGONAL),      # sud-ouest
    ( 1,  1, COUT_DIAGONAL),      # sud-est
]
```

### 2.4 Le passage entre deux obstacles diagonaux

Un cas subtil qu'il faut traiter explicitement.

```
        ·  ▓
        ▓  ·        Le robot peut-il passer de la case
                    en bas à gauche à celle en haut à droite ?
```

Géométriquement, il devrait frôler exactement le coin des deux obstacles.
En pratique, avec la dilatation déjà appliquée, ce serait rasant.

La règle prudente est d'**interdire ce passage** :

```python
def _diagonale_autorisee(grille, i, j, di, dj):
    """
    Une diagonale n'est autorisée que si les deux cellules
    orthogonales adjacentes sont libres.
    """
    if di == 0 or dj == 0:
        return True                            # pas une diagonale

    return (grille.est_navigable(i + di, j) and
            grille.est_navigable(i, j + dj))
```

Ce test coûte deux vérifications supplémentaires par diagonale, et évite
des chemins que le robot ne peut pas réellement suivre.

---

## 3. Dijkstra, pour comprendre A\*

A\* est une amélioration de l'algorithme de Dijkstra. Comprendre le second
rend le premier évident.

### 3.1 Le principe de Dijkstra

> Explorer les cellules par ordre croissant de distance depuis le départ.
> La première fois qu'on atteint l'objectif, on a le plus court chemin.

```
Étape 1 : le départ est à distance 0
Étape 2 : ses voisins sont à distance 1 ou √2
Étape 3 : les voisins des voisins, et ainsi de suite
          en traitant toujours la cellule connue la plus proche
```

Visuellement, l'exploration forme un **cercle qui grandit** autour du
départ.

```
        Exploration de Dijkstra

              ░░░
            ░░░░░░░
           ░░░░●░░░░        ● départ
            ░░░░░░░         ░ zone explorée
              ░░░
```

### 3.2 Le défaut de Dijkstra

Il explore dans **toutes les directions**, y compris à l'opposé de
l'objectif.

```
              ░░░░░░░
            ░░░░░░░░░░░
           ░░░░●░░░░░░░░  ◎     ← l'objectif est à droite,
            ░░░░░░░░░░░          mais on explore aussi à gauche
              ░░░░░░░
```

Sur une grille 40 × 40, cela peut représenter des centaines de cellules
inutiles. Le résultat est correct, mais le travail est excessif.

---

## 4. A\* et l'heuristique

### 4.1 L'idée

A\* ajoute une information que Dijkstra ignore : **la direction de
l'objectif**.

Au lieu de choisir la cellule la plus proche du départ, on choisit celle
qui minimise :

```
        f(n) = g(n) + h(n)

où  g(n) = coût réel du départ jusqu'à n         (connu, mesuré)
    h(n) = coût estimé de n jusqu'à l'objectif   (deviné, heuristique)
    f(n) = coût total estimé du chemin passant par n
```

### 4.2 L'effet

L'exploration se déforme **vers l'objectif**.

```
        Dijkstra                       A*

              ░░░░░░░                    ░░░
            ░░░░░░░░░░░                ░░░░░░░
           ░░░░●░░░░░░░░ ◎             ░░●░░░░░░░░░ ◎
            ░░░░░░░░░░░                ░░░░░░░
              ░░░░░░░                    ░░░

        exploration circulaire         exploration dirigée
```

Sur un terrain dégagé, A\* explore parfois dix fois moins de cellules que
Dijkstra pour le même résultat.

### 4.3 La condition d'optimalité

A\* garantit le plus court chemin **si et seulement si** l'heuristique est
**admissible** :

```
        h(n) ≤ coût réel de n à l'objectif        pour tout n
```

Autrement dit : **l'heuristique ne doit jamais surestimer**.

La raison intuitive : si `h` surestime, A\* peut écarter un chemin qui
paraît mauvais alors qu'il était optimal. Il trouvera un chemin, mais pas
forcément le meilleur.

À l'inverse, `h(n) = 0` pour tout `n` est admissible — c'est
précisément Dijkstra. Optimal, mais sans guidage.

Le bon compromis : une heuristique aussi **grande que possible** tout en
restant admissible. Plus elle est serrée, plus A\* est efficace.

---

## 5. Le choix de l'heuristique

### 5.1 Les candidates

Notons `dx = |j − j_but|` et `dy = |i − i_but|`.

**Distance de Manhattan** — somme des déplacements orthogonaux.

```
        h = dx + dy
```

**Distance euclidienne** — la ligne droite.

```
        h = √(dx² + dy²)
```

**Distance de Chebyshev** — le plus grand des deux écarts.

```
        h = max(dx, dy)
```

**Distance octile** — adaptée à la connexité 8 avec diagonales à √2.

```
        h = max(dx, dy) + (√2 − 1) × min(dx, dy)
```

### 5.2 Laquelle choisir

Le critère est l'admissibilité pour **notre** modèle de déplacement :
connexité 8, coût 1 en orthogonal, √2 en diagonal.

Prenons un cas test : `dx = 3`, `dy = 3`, sans obstacle.

```
Le chemin réel optimal : 3 diagonales
Coût réel = 3 × √2 = 4,243

Manhattan  : 3 + 3 = 6                    → 6 > 4,243   SURESTIME ✗
Euclidienne: √(9+9) = 4,243               → égal        admissible
Chebyshev  : max(3,3) = 3                 → 3 < 4,243   admissible
Octile     : 3 + (0,414 × 3) = 4,243      → égal        admissible
```

Manhattan est donc **inadmissible** avec les diagonales : elle
surestimerait et A\* pourrait manquer le chemin optimal.

Second cas test : `dx = 5`, `dy = 2`.

```
Chemin réel optimal : 2 diagonales + 3 orthogonaux
Coût réel = 2 × 1,414 + 3 = 5,828

Euclidienne : √(25+4) = 5,385             → sous-estime de 0,44
Chebyshev   : max(5,2) = 5                → sous-estime de 0,83
Octile      : 5 + 0,414 × 2 = 5,828       → EXACT
```

L'octile est **exacte** en terrain dégagé. C'est la meilleure heuristique
admissible pour notre modèle.

### 5.3 La formule retenue

```python
import math

SQRT2 = math.sqrt(2)

def _heuristique(i, j, i_but, j_but):
    """
    Distance octile — heuristique admissible et serrée
    pour une connexité 8 avec coût diagonal √2.

    Principe : effectuer min(dx,dy) déplacements diagonaux,
    puis |dx − dy| déplacements orthogonaux.

        h = √2 · min(dx,dy) + (max(dx,dy) − min(dx,dy))
          = max(dx,dy) + (√2 − 1) · min(dx,dy)
    """
    dx = abs(j - j_but)
    dy = abs(i - i_but)
    return max(dx, dy) + (SQRT2 - 1) * min(dx, dy)
```

La démonstration de l'équivalence des deux écritures :

```
        √2·min + (max − min)
      = max + √2·min − min
      = max + (√2 − 1)·min                       ✓
```

### 5.4 Pourquoi ne pas gonfler l'heuristique

On pourrait multiplier `h` par un facteur supérieur à 1 pour accélérer
encore la recherche. C'est l'**A\* pondéré**.

```
        f(n) = g(n) + w × h(n)        avec w > 1
```

L'exploration devient beaucoup plus dirigée, donc plus rapide. Mais le
chemin trouvé peut être jusqu'à `w` fois plus long que l'optimal.

Sur notre grille 40 × 40, A\* exact met quelques millisecondes. Il n'y a
aucune raison de sacrifier l'optimalité. On garde `w = 1`.

---

## 6. La file de priorité

### 6.1 Le besoin

À chaque étape, A\* doit extraire la cellule de **plus petit f** parmi
toutes les cellules connues mais non traitées.

Avec une liste ordinaire, il faudrait la parcourir entièrement — coût
proportionnel au nombre d'éléments, à chaque étape.

### 6.2 Le tas binaire

Le module `heapq` de Python fournit un **tas binaire**, structure qui rend
cette opération efficace.

```
Opération                    Liste        Tas binaire
──────────────────────────   ──────       ───────────
Insérer                      O(1)         O(log n)
Extraire le minimum          O(n)         O(log n)
```

Sur 1600 cellules, `log₂(1600) ≈ 11`. Onze comparaisons au lieu de mille
six cents.

### 6.3 L'usage

```python
import heapq

file = []
heapq.heappush(file, (f, i, j))       # insérer
f, i, j = heapq.heappop(file)         # extraire le plus petit
```

`heapq` compare les tuples élément par élément. En plaçant `f` en
**première position**, on obtient exactement le tri voulu.

En cas d'égalité sur `f`, la comparaison passe à `i` puis `j`. Cela
départage arbitrairement mais de façon déterministe — deux exécutions
identiques donnent le même chemin, ce qui est précieux pour déboguer.

### 6.4 Les doublons dans la file

Une même cellule peut être insérée plusieurs fois, avec des `f`
différents, si on découvre un meilleur chemin vers elle.

Deux stratégies possibles. Chercher et modifier l'entrée existante —
`heapq` ne le permet pas directement. Ou **insérer un doublon** et ignorer
les entrées obsolètes à l'extraction.

La seconde est plus simple et suffisamment efficace :

```python
if (i, j) in fermees:
    continue          # déjà traitée par une meilleure entrée
```

Le coût est une file un peu plus grande. Sur notre taille de grille, c'est
sans conséquence.

---

## 7. L'algorithme complet

```python
import heapq
import math

SQRT2 = math.sqrt(2)

VOISINS = [
    (-1,  0, 1.0),  ( 1,  0, 1.0),
    ( 0, -1, 1.0),  ( 0,  1, 1.0),
    (-1, -1, SQRT2), (-1,  1, SQRT2),
    ( 1, -1, SQRT2), ( 1,  1, SQRT2),
]


def calculer_chemin(grille, depart, arrivee):
    """
    Calcule le plus court chemin entre deux cellules.

    Paramètres :
      grille  : objet GrilleOccupation
      depart  : (i, j) de départ
      arrivee : (i, j) d'arrivée

    Retourne la liste des cellules du chemin, départ et arrivée
    inclus, ou None si aucun chemin n'existe.
    """
    i_but, j_but = arrivee

    # Coût réel connu depuis le départ
    g = {depart: 0.0}

    # Cellule d'où l'on vient, pour reconstruire le chemin
    parent = {depart: None}

    # Cellules définitivement traitées
    fermees = set()

    # File de priorité, ordonnée par f = g + h
    file = []
    h_depart = _heuristique(depart[0], depart[1], i_but, j_but)
    heapq.heappush(file, (h_depart, depart[0], depart[1]))

    while file:
        f_courant, i, j = heapq.heappop(file)

        # Entrée obsolète — déjà traitée par un meilleur chemin
        if (i, j) in fermees:
            continue
        fermees.add((i, j))

        # Objectif atteint
        if (i, j) == arrivee:
            return _reconstruire(parent, arrivee)

        for di, dj, cout in VOISINS:
            vi, vj = i + di, j + dj

            if not grille.est_navigable(vi, vj):
                continue

            if not _diagonale_autorisee(grille, i, j, di, dj):
                continue

            g_candidat = g[(i, j)] + cout

            # Ne retenir que si c'est mieux que ce qu'on savait
            if (vi, vj) in g and g_candidat >= g[(vi, vj)]:
                continue

            g[(vi, vj)]      = g_candidat
            parent[(vi, vj)] = (i, j)

            h = _heuristique(vi, vj, i_but, j_but)
            heapq.heappush(file, (g_candidat + h, vi, vj))

    return None          # aucun chemin


def _reconstruire(parent, arrivee):
    """
    Remonte la chaîne des parents depuis l'arrivée
    jusqu'au départ, puis inverse la liste.
    """
    chemin = []
    courant = arrivee
    while courant is not None:
        chemin.append(courant)
        courant = parent[courant]
    chemin.reverse()
    return chemin
```

### 7.1 Le dictionnaire des parents

C'est le mécanisme de reconstruction. Pendant la recherche, on note pour
chaque cellule **d'où l'on y est arrivé** par le meilleur chemin connu.

```
parent = {
    (10,10) : None,        ← le départ n'a pas de parent
    (10,11) : (10,10),
    (11,12) : (10,11),
    ...
    (30,25) : (29,24),     ← l'arrivée
}
```

À la fin, on remonte la chaîne depuis l'arrivée. On obtient le chemin à
l'envers, d'où le `reverse()`.

### 7.2 Le test d'amélioration

```python
if (vi, vj) in g and g_candidat >= g[(vi, vj)]:
    continue
```

Cette ligne est le cœur de la correction de l'algorithme. Elle dit : « si
je connais déjà un chemin au moins aussi bon vers cette cellule, ne rien
faire ».

Sans elle, l'algorithme écraserait de bons chemins par de moins bons, et
le résultat ne serait pas optimal.

### 7.3 Le retour None

Aucun chemin peut arriver dans trois situations, et il faut savoir les
distinguer.

L'objectif est **entouré d'obstacles** — un objet collé contre un mur,
dont l'accès est bloqué par la dilatation.

L'objectif est dans une **zone inconnue** — jamais observée par le scan,
donc non navigable par principe.

Le départ lui-même est **non navigable** — le robot est dans une zone
dilatée, ce qui arrive s'il est trop près d'un mur.

Ce dernier cas mérite un traitement particulier : plutôt que d'échouer, on
peut chercher la cellule navigable la plus proche du robot et partir de
là.

---

## 8. Déroulé sur un exemple

Prenons une grille minuscule 5 × 5, sans obstacle, du coin (0,0) au coin
(0,4).

```
        j →   0    1    2    3    4
        i
        0    [D]   ·    ·    ·   [A]
        1     ·    ·    ·    ·    ·
        2     ·    ·    ·    ·    ·
```

Heuristique octile depuis chaque cellule vers (0,4) :

```
        h(0,0) = max(4,0) + 0,414 × min(4,0) = 4 + 0 = 4
        h(0,1) = 3
        h(0,2) = 2
        h(1,1) = max(3,1) + 0,414 × 1 = 3,414
```

Déroulement :

| Étape | Extrait | g | h | f | Voisins ajoutés |
|---|---|---|---|---|---|
| 1 | (0,0) | 0 | 4 | 4 | (0,1) f=1+3=4 ; (1,0) f=1+4,17=5,17 ; (1,1) f=1,414+3,414=4,83 |
| 2 | (0,1) | 1 | 3 | 4 | (0,2) f=2+2=4 ; (1,2) f=2,414+2,414=4,83 |
| 3 | (0,2) | 2 | 2 | 4 | (0,3) f=3+1=4 |
| 4 | (0,3) | 3 | 1 | 4 | (0,4) f=4+0=4 |
| 5 | (0,4) | 4 | 0 | 4 | **arrivée** |

Cinq extractions. A\* a suivi la ligne droite sans dévier.

**L'observation à retenir** : `f` est resté **constant à 4** tout le long
du chemin optimal. C'est une propriété générale — quand l'heuristique est
exacte, `f` ne varie pas le long du chemin optimal, puisque chaque pas
augmente `g` d'exactement ce qu'il diminue `h`.

Dijkstra, sur le même exemple, aurait exploré (1,0), (1,1), (2,0)... toutes
les cellules à distance croissante, y compris celles qui s'éloignent de
l'objectif.

---

## 9. Le lissage du chemin

### 9.1 Le problème

A\* produit un chemin **cellule par cellule**, avec des changements de
direction fréquents.

```
        Chemin brut d'A*

        ●─┐
          └─┐
            └─┐
              └───●

        Chaque coin = un arrêt, une rotation, un redémarrage
```

Pour un robot, chaque changement de direction coûte du temps — arrêt,
rotation mesurée au gyroscope, redémarrage — et introduit une erreur de
positionnement.

### 9.2 Le lissage par ligne de vue

L'idée : si deux points du chemin sont **visibles l'un de l'autre**, on
peut aller directement de l'un à l'autre.

```
        Avant lissage                 Après lissage

        ●─┐                           ●
          └─┐                          ╲
            └─┐                         ╲
              └───●                      ╲───●

        7 segments                    2 segments
```

L'algorithme parcourt le chemin et supprime les points intermédiaires
tant que la vue directe reste dégagée.

```python
def lisser_chemin(grille, chemin):
    """
    Supprime les points intermédiaires quand la ligne
    directe entre deux points reste navigable.
    """
    if len(chemin) <= 2:
        return chemin

    lisse = [chemin[0]]
    courant = 0

    while courant < len(chemin) - 1:
        # Chercher le point le plus loin visible depuis courant
        suivant = courant + 1
        for candidat in range(len(chemin) - 1, courant, -1):
            if _ligne_de_vue(grille, chemin[courant], chemin[candidat]):
                suivant = candidat
                break

        lisse.append(chemin[suivant])
        courant = suivant

    return lisse
```

### 9.3 Le test de ligne de vue

C'est **Bresenham à nouveau** — mais utilisé pour vérifier au lieu de
marquer.

```python
def _ligne_de_vue(grille, depart, arrivee):
    """
    Vérifie que toutes les cellules entre deux points
    sont navigables, en traçant la droite qui les relie.
    """
    i0, j0 = depart
    i1, j1 = arrivee

    di = abs(i1 - i0)
    dj = abs(j1 - j0)
    pas_i = 1 if i0 < i1 else -1
    pas_j = 1 if j0 < j1 else -1
    erreur = dj - di
    i, j = i0, j0

    while True:
        if not grille.est_navigable(i, j):
            return False
        if i == i1 and j == j1:
            return True

        erreur2 = 2 * erreur
        if erreur2 > -di:
            erreur -= di
            j += pas_j
        if erreur2 < dj:
            erreur += dj
            i += pas_i
```

C'est exactement la même mécanique que `_tracer_rayon()` du cours 04, avec
une action différente à chaque cellule. Un même algorithme, deux usages —
c'est un bon exemple de la valeur d'une brique bien comprise.

### 9.4 Le gain concret

Sur un trajet typique dans notre arène :

```
Chemin brut A*      : 25 cellules, 12 changements de direction
Chemin lissé        : 4 points,     3 changements de direction

Temps estimé :
    Brut  : 12 rotations × 3 s + déplacements ≈ 50 s
    Lissé :  3 rotations × 3 s + déplacements ≈ 20 s
```

Le lissage réduit aussi l'**accumulation d'erreur** : chaque rotation
introduit une imprécision, donc moins de rotations signifie une meilleure
position finale.

---

## 10. Le problème de la tournée

### 10.1 Un problème d'une autre nature

A\* résout : « aller de A à B ». Notre mission demande : « passer par tous
les objets ».

Ce n'est **pas** le même problème. C'est le **problème du voyageur de
commerce** — *Travelling Salesman Problem*, TSP — l'un des problèmes
classiques de l'algorithmique, et l'un des plus difficiles.

### 10.2 Pourquoi c'est difficile

Le nombre d'ordres possibles pour visiter `n` objets est factoriel.

```
        n objets → n! ordres possibles

        n = 5  →        120
        n = 8  →     40 320
        n = 10 →  3 628 800
        n = 15 → 1 307 674 368 000
        n = 20 → 2,4 × 10¹⁸
```

Le TSP appartient à la classe des problèmes **NP-difficiles** : aucun
algorithme connu ne le résout en temps raisonnable pour un grand `n`, et
il est fortement conjecturé qu'il n'en existe pas.

### 10.3 Mais notre cas est petit

C'est la bonne nouvelle. Avec cinq à huit objets dans l'arène,
l'énumération exhaustive est **parfaitement praticable**.

```
        Départ fixé, donc (n−1)! ordres à tester

        n = 5 objets →  4! =    24 ordres
        n = 6 objets →  5! =   120
        n = 8 objets →  7! = 5 040
        n = 10 objets → 9! = 362 880   ← encore faisable, ~2 s
```

Le point clé est de **précalculer les distances** une fois, puis
d'énumérer sur la matrice — jamais de relancer A\* pendant l'énumération.

### 10.4 La matrice des distances

```python
def matrice_distances(grille, positions):
    """
    Calcule la distance A* entre chaque paire de positions.

    Pour n positions, il y a n(n−1)/2 paires distinctes.
    Le graphe étant symétrique, une seule exécution d'A*
    suffit par paire.
    """
    n = len(positions)
    matrice = [[0.0] * n for _ in range(n)]

    for a in range(n):
        for b in range(a + 1, n):
            chemin = calculer_chemin(grille, positions[a], positions[b])
            if chemin is None:
                distance = float('inf')        # inaccessible
            else:
                distance = _longueur(chemin)

            matrice[a][b] = distance
            matrice[b][a] = distance           # symétrie

    return matrice
```

Pour huit objets plus le départ, soit neuf positions :

```
        Paires distinctes = 9 × 8 / 2 = 36 exécutions d'A*
        Chaque exécution ≈ 5 ms
        Total ≈ 180 ms
```

Deux dixièmes de seconde pour toute la matrice. Ensuite, l'énumération de
5040 ordres sur la matrice prend quelques millisecondes, puisqu'il ne
s'agit que d'additions.

### 10.5 L'énumération exacte

```python
from itertools import permutations

def tournee_exacte(matrice, depart_index=0):
    """
    Trouve l'ordre optimal par énumération exhaustive.
    Praticable jusqu'à environ 10 objets.

    Retourne (meilleur_ordre, longueur_totale).
    """
    n = len(matrice)
    autres = [k for k in range(n) if k != depart_index]

    meilleur_ordre = None
    meilleure_longueur = float('inf')

    for ordre in permutations(autres):
        longueur = 0.0
        precedent = depart_index

        for suivant in ordre:
            longueur += matrice[precedent][suivant]
            precedent = suivant

        if longueur < meilleure_longueur:
            meilleure_longueur = longueur
            meilleur_ordre = ordre

    return list(meilleur_ordre), meilleure_longueur
```

Note : on ne revient **pas** au point de départ. Le TSP classique demande
un circuit fermé ; nous voulons seulement un parcours ouvert, puisque le
robot n'a aucune raison de rentrer chez lui.

### 10.6 L'heuristique du plus proche voisin

Pour le cas où le nombre d'objets deviendrait grand, une solution
approchée simple.

```python
def tournee_plus_proche_voisin(matrice, depart_index=0):
    """
    Heuristique gloutonne : toujours aller au plus proche
    objet non encore visité.

    Complexité O(n²). Donne typiquement un résultat
    de 15 à 25 % plus long que l'optimal.
    """
    n = len(matrice)
    non_visites = set(range(n)) - {depart_index}
    ordre = []
    courant = depart_index
    longueur = 0.0

    while non_visites:
        plus_proche = min(non_visites, key=lambda k: matrice[courant][k])
        longueur += matrice[courant][plus_proche]
        ordre.append(plus_proche)
        non_visites.remove(plus_proche)
        courant = plus_proche

    return ordre, longueur
```

Cette heuristique est **gloutonne** : elle fait le meilleur choix
immédiat sans anticiper. Elle peut donc se piéger — en ramassant les
objets proches d'abord, elle laisse parfois un objet isolé très loin,
imposant un long trajet final.

### 10.7 Le choix automatique

```python
SEUIL_ENUMERATION = 9

def planifier_tournee(grille, depart, objets):
    positions = [depart] + list(objets)
    matrice = matrice_distances(grille, positions)

    if len(positions) <= SEUIL_ENUMERATION:
        ordre, longueur = tournee_exacte(matrice, 0)
    else:
        ordre, longueur = tournee_plus_proche_voisin(matrice, 0)

    # Retraduire les index en positions
    return [positions[k] for k in ordre], longueur
```

Le seuil de 9 correspond à 8! = 40 320 permutations, soit environ une
demi-seconde. Au-delà, on bascule sur l'heuristique.

### 10.8 La complication du dépôt

Notre problème est en réalité plus riche que le TSP classique. Après avoir
saisi un objet, le robot doit aller à **sa poubelle** avant l'objet
suivant.

```
        départ → objet1 → poubelle(type1) → objet2 → poubelle(type2) → ...
```

Le coût d'un ordre devient donc :

```
        coût = d(départ, objet₁)
             + d(objet₁, poubelle₁) + d(poubelle₁, objet₂)
             + d(objet₂, poubelle₂) + d(poubelle₂, objet₃)
             + ...
```

Et un problème de fond : **le type de l'objet n'est connu qu'à courte
distance**, une fois la caméra utilisée. On ne peut donc pas calculer ce
coût à l'avance.

### 10.9 La conséquence pratique

L'optimisation globale est impossible avec l'information disponible au
moment de la planification. La stratégie retenue est donc plus modeste et
plus réaliste :

```
1. Planifier l'ordre de visite des objets par TSP sur les
   distances objet-à-objet, sans tenir compte des dépôts

2. Pour chaque objet, dans cet ordre :
     a. naviguer vers l'objet
     b. identifier par caméra
     c. si ce n'est pas un objet à trier → passer au suivant
     d. sinon : saisir, naviguer vers la poubelle, déposer
     e. replanifier le trajet vers l'objet suivant depuis
        la position actuelle — devant la poubelle
```

Le résultat n'est pas optimal, mais il est **réalisable**, et l'écart avec
l'optimum théorique reste modeste sur une arène de deux mètres.

C'est un exemple utile pour les participants : en robotique, l'optimum
mathématique est souvent inaccessible parce que l'information manque au
moment de décider. On cherche alors une solution bonne et robuste plutôt
que parfaite et fragile.

---

## 11. La replanification dynamique

### 11.1 Pourquoi replanifier

La carte change en cours de mission. Chaque objet collecté **libère** les
cellules qu'il occupait, et surtout les cellules dilatées autour de lui.

```
Avant collecte                  Après collecte

▒▒▒▒▒▒▒                         ·······
▒▒▓▓▓▒▒                         ·······        Un passage s'ouvre
▒▒▓■▓▒▒          →              ·······
▒▒▓▓▓▒▒                         ·······
▒▒▒▒▒▒▒                         ·······
```

Un chemin qui n'existait pas peut devenir possible.

### 11.2 La mise à jour de la grille

```python
def liberer_objet(grille, position_cellule, rayon_cm):
    """
    Retire un objet collecté de la grille et recalcule
    la dilatation dans son voisinage.
    """
    i, j = position_cellule

    # L'objet lui-même redevient libre
    grille.grille[i][j] = LIBRE

    # La dilatation autour doit être recalculée : certaines
    # cellules dilatées l'étaient à cause de cet objet, d'autres
    # à cause d'un obstacle voisin encore présent
    grille.redilater_zone(i, j, rayon_cm)
```

La subtilité est qu'on **ne peut pas simplement effacer** les cellules
dilatées autour de l'objet. Certaines le sont aussi à cause d'un autre
obstacle proche. Il faut recalculer localement.

Une méthode `redilater_zone()` devra être ajoutée à `occupancy_grid.py` :
effacer les `DILATE` dans un rayon, puis re-dilater tous les `OBSTACLE`
présents dans ce rayon élargi.

### 11.3 Quand replanifier

Trois moments.

**Après chaque collecte** — la carte a changé, et la position du robot a
changé aussi.

**Si un objet s'avère non pertinent** — la caméra a identifié une forme
inconnue, l'objet reste sur place et le robot passe au suivant depuis sa
position actuelle.

**Si un chemin échoue** — le robot n'a pas pu suivre le trajet prévu, par
exemple à cause d'un obstacle non détecté au scan. Il faut alors
rescanner localement puis replanifier.

### 11.4 Le coût de la replanification

```
        Une exécution d'A* sur 40 × 40 ≈ 5 ms
```

C'est négligeable face aux dizaines de secondes d'un déplacement réel. On
peut donc replanifier généreusement, sans souci de performance.

C'est une propriété agréable de notre échelle : sur une arène de deux
mètres, le calcul n'est jamais le facteur limitant. Le temps est consommé
par la physique — les moteurs, le servo, les mesures.

---

## Récapitulatif des formules

| Objet | Formule |
|---|---|
| Fonction d'évaluation | `f(n) = g(n) + h(n)` |
| Coût orthogonal | `1` |
| Coût diagonal | `√2 ≈ 1,414` |
| Heuristique octile | `h = max(dx,dy) + (√2−1)·min(dx,dy)` |
| Heuristique euclidienne | `h = √(dx² + dy²)` |
| Heuristique de Chebyshev | `h = max(dx,dy)` |
| Heuristique de Manhattan | `h = dx + dy` — **inadmissible** avec diagonales |
| Admissibilité | `h(n) ≤ coût réel de n au but` |
| Ordres de tournée | `(n−1)!` pour un départ fixé |
| Paires de la matrice | `n(n−1)/2` |
| Complexité d'A\* | `O(E log V)` avec un tas binaire |
| Complexité du plus proche voisin | `O(n²)` |

---

## Ce qu'il faut retenir

**Une grille est un graphe.** Ce changement de point de vue donne accès à
des algorithmes éprouvés.

**A\* est Dijkstra plus une direction.** L'heuristique guide l'exploration
vers l'objectif, sans sacrifier l'optimalité — à condition de ne jamais
surestimer.

**Manhattan est inadmissible avec des diagonales.** Erreur classique.
L'octile est la bonne heuristique pour notre modèle de déplacement.

**Le lissage réutilise Bresenham.** Même algorithme que le tracé de rayon,
avec une action différente à chaque cellule.

**A\* et le TSP sont deux problèmes distincts.** Le premier est facile, le
second est NP-difficile. Notre salut vient du petit nombre d'objets, qui
rend l'énumération exhaustive praticable.

**L'optimum global est inaccessible.** Le type d'un objet n'est connu
qu'à courte distance, donc on ne peut pas planifier les dépôts à
l'avance. On replanifie au fur et à mesure.

**Le calcul n'est jamais le goulot d'étranglement.** Cinq millisecondes
par A\* contre trente secondes par déplacement. On peut replanifier
généreusement.

Le fichier suivant, `cours_07_navigation.md`, traite de la conversion d'un
chemin en commandes moteur, et du problème de la dérive de position —
avec sa solution par recalage sur le mur des poubelles.
