# Cours 07 — Navigation et localisation

## Du chemin calculé au robot qui bouge vraiment

A\* produit une liste de cellules. Le robot comprend `FORWARD:30` et
`ROTATE_RIGHT:90`. Ce document traite de la traduction entre les deux, et
du problème qui la rend difficile : **le robot ne sait pas exactement où
il est**.

C'est le point faible connu du système, et celui qui demande le plus de
soin.

---

## Table des matières

1. [Le problème de la traduction](#1-le-problème-de-la-traduction)
2. [Le suivi de l'orientation](#2-le-suivi-de-lorientation)
3. [La conversion en commandes](#3-la-conversion-en-commandes)
4. [L'odométrie et sa dérive](#4-lodométrie-et-sa-dérive)
5. [Les sources d'erreur](#5-les-sources-derreur)
6. [Le principe du recalage](#6-le-principe-du-recalage)
7. [Le recalage sur le mur des poubelles](#7-le-recalage-sur-le-mur-des-poubelles)
8. [L'approche finale d'un objet](#8-lapproche-finale-dun-objet)
9. [L'évitement d'obstacle imprévu](#9-lévitement-dobstacle-imprévu)
10. [La stratégie complète](#10-la-stratégie-complète)

---

## 1. Le problème de la traduction

### 1.1 Ce que fournit A\*

```python
chemin = [(10, 10), (11, 11), (12, 12), (13, 13), (13, 14), (13, 15)]
```

Une suite de cellules adjacentes. Après lissage :

```python
chemin = [(10, 10), (13, 13), (13, 15)]
```

Trois points : le départ, un coude, l'arrivée.

### 1.2 Ce que comprend le robot

```
FORWARD:30
ROTATE_RIGHT:90
```

Une distance à parcourir, un angle à tourner. Rien de plus.

### 1.3 La traduction

Pour chaque segment du chemin, il faut calculer **de combien tourner** et
**de combien avancer**.

```
        Position actuelle  : (10, 10), cap 0°
        Point suivant      : (13, 13)

        → tourner de X degrés
        → avancer de Y centimètres
```

Ce sont deux calculs de géométrie élémentaire, mais qui demandent de
suivre rigoureusement le cap du robot.

---

## 2. Le suivi de l'orientation

### 2.1 La convention

Le cap du robot est l'angle entre son axe avant et l'axe x de l'arène,
compté positivement dans le sens antihoraire.

```
                 90°
                  │
                  │
        180° ─────●───── 0°
                  │
                  │
                 270°
```

Cette convention doit être **identique** à celle du scan et de la
conversion polaire, sinon tout est décalé. C'est le genre de cohérence
qu'il faut fixer une fois et documenter.

### 2.2 Le cap vers un point

Pour aller de la cellule `(i₁, j₁)` à la cellule `(i₂, j₂)`, le cap requis
est :

```
        Δx = (j₂ − j₁) × résolution
        Δy = (i₂ − i₁) × résolution

        cap = atan2(Δy , Δx)
```

### 2.3 Pourquoi atan2 et non atan

`atan(Δy / Δx)` a deux défauts fatals.

Il **divise par zéro** quand Δx = 0, c'est-à-dire pour un déplacement
vertical.

Il ne distingue pas les **quadrants**. `atan(1/1)` et `atan(-1/-1)` valent
tous deux 45°, alors que les directions sont opposées.

`atan2(Δy, Δx)` prend les deux arguments séparément et retourne l'angle
correct sur toute la plage de −180° à +180°.

```
        atan2( 1,  1) =   45°       nord-est
        atan2( 1, -1) =  135°       nord-ouest
        atan2(-1, -1) = −135°       sud-ouest
        atan2(-1,  1) =  −45°       sud-est
        atan2( 1,  0) =   90°       nord — pas de division par zéro
```

```python
import math

def cap_vers(depart, arrivee, resolution_cm):
    """Retourne le cap en degrés pour aller de depart à arrivee."""
    di = arrivee[0] - depart[0]
    dj = arrivee[1] - depart[1]

    dy = di * resolution_cm
    dx = dj * resolution_cm

    return math.degrees(math.atan2(dy, dx))
```

### 2.4 La rotation à effectuer

```
        rotation = cap_cible − cap_actuel
```

Mais cette différence brute peut sortir de la plage utile.

```
        cap_actuel = 170°
        cap_cible  = −170°
        rotation brute = −340°
```

Tourner de 340° dans un sens équivaut à tourner de 20° dans l'autre. Il
faut **normaliser**.

### 2.5 La normalisation d'un angle

```python
def normaliser_angle(angle_deg):
    """
    Ramène un angle dans l'intervalle ]−180°, +180°].

    Garantit qu'on tourne toujours du plus petit côté.
    """
    while angle_deg > 180:
        angle_deg -= 360
    while angle_deg <= -180:
        angle_deg += 360
    return angle_deg
```

Vérification :

```
        −340° → −340 + 360 =  20°     ✓  tourner de 20° à gauche
         350° →  350 − 360 = −10°     ✓  tourner de 10° à droite
         180° →  180                  ✓  cas limite conservé
```

Une écriture plus compacte utilise le modulo :

```python
def normaliser_angle(angle_deg):
    angle_deg = (angle_deg + 180) % 360 - 180
    return angle_deg
```

La version avec boucles est plus lisible pour des débutants ; la version
modulo est plus élégante. Les deux donnent le même résultat.

### 2.6 Le sens de rotation

```python
rotation = normaliser_angle(cap_cible - cap_actuel)

if rotation > 0:
    esp32_link.tourner_gauche(abs(rotation))     # sens antihoraire
else:
    esp32_link.tourner_droite(abs(rotation))     # sens horaire
```

Avec notre convention — angles positifs dans le sens antihoraire — une
rotation positive correspond à un virage à gauche.

**C'est un point à vérifier expérimentalement.** Si le robot tourne dans
le mauvais sens, il suffit d'inverser ces deux lignes. Le noter dans le
code évite de chercher longtemps.

---

## 3. La conversion en commandes

### 3.1 La distance entre deux cellules

```
        distance = √( (Δj × r)² + (Δi × r)² )
                 = r × √( Δj² + Δi² )
```

```python
def distance_entre(depart, arrivee, resolution_cm):
    di = arrivee[0] - depart[0]
    dj = arrivee[1] - depart[1]
    return resolution_cm * math.hypot(di, dj)
```

`math.hypot(a, b)` calcule √(a² + b²). Elle est préférable à l'écriture
explicite car elle évite les débordements sur de grandes valeurs — sans
importance ici, mais c'est une bonne habitude.

### 3.2 La fonction de traduction

```python
def chemin_vers_commandes(chemin, cap_initial, resolution_cm):
    """
    Traduit un chemin de cellules en liste de commandes.

    Retourne une liste de tuples :
        ('ROTATE', angle_signe)  angle > 0 → gauche
        ('FORWARD', distance_cm)

    Le cap est suivi tout au long pour que chaque rotation
    soit relative à l'orientation courante.
    """
    commandes = []
    cap = cap_initial

    for k in range(len(chemin) - 1):
        depart  = chemin[k]
        arrivee = chemin[k + 1]

        cap_cible = cap_vers(depart, arrivee, resolution_cm)
        rotation  = normaliser_angle(cap_cible - cap)

        # Ne pas émettre de rotation négligeable
        if abs(rotation) > SEUIL_ROTATION_DEG:
            commandes.append(('ROTATE', rotation))
            cap = cap_cible

        distance = distance_entre(depart, arrivee, resolution_cm)
        if distance > SEUIL_DISTANCE_CM:
            commandes.append(('FORWARD', distance))

    return commandes
```

### 3.3 Les deux seuils

```python
SEUIL_ROTATION_DEG = 3      # ne pas tourner pour moins de 3°
SEUIL_DISTANCE_CM  = 3      # ne pas avancer pour moins de 3 cm
```

Ces seuils évitent des commandes inutiles. Une rotation de 1° coûte le
même temps d'arrêt et de redémarrage qu'une rotation de 45°, pour un gain
nul — et la marge d'inertie de 3° la rend de toute façon impossible à
exécuter avec précision.

Le principe : **ne pas demander au robot une précision qu'il ne peut pas
fournir**.

### 3.4 Exemple complet

```
Chemin lissé : [(10,10), (13,13), (13,15)]
Cap initial  : 0°
Résolution   : 5 cm

Segment 1 : (10,10) → (13,13)
    Δi = 3, Δj = 3
    dy = 15 cm, dx = 15 cm
    cap_cible = atan2(15, 15) = 45°
    rotation  = 45 − 0 = 45°           → ('ROTATE', 45)
    distance  = 5 × √(9+9) = 21,2 cm   → ('FORWARD', 21.2)
    cap devient 45°

Segment 2 : (13,13) → (13,15)
    Δi = 0, Δj = 2
    dy = 0, dx = 10 cm
    cap_cible = atan2(0, 10) = 0°
    rotation  = 0 − 45 = −45°          → ('ROTATE', -45)
    distance  = 5 × 2 = 10 cm          → ('FORWARD', 10)
    cap devient 0°

Commandes finales :
    ('ROTATE',   45)
    ('FORWARD', 21.2)
    ('ROTATE',  -45)
    ('FORWARD', 10)
```

### 3.5 L'exécution

```python
def executer_commandes(commandes):
    """
    Envoie les commandes à l'ESP32 une par une.
    Chaque commande est attendue avant la suivante.
    """
    for type_cmd, valeur in commandes:
        if etat.arret_demande():
            esp32_link.stop()
            return False

        if type_cmd == 'ROTATE':
            if valeur > 0:
                ok = esp32_link.tourner_gauche(abs(valeur))
            else:
                ok = esp32_link.tourner_droite(abs(valeur))
        else:
            ok = esp32_link.avancer(valeur)

        if not ok:
            etat.journaliser("Commande échouée : {} {}".format(
                type_cmd, valeur))
            return False

    return True
```

Le point important est l'**attente séquentielle**. `esp32_link.avancer()`
ne retourne qu'après réception du `OK`, donc après la fin du déplacement
physique. Aucune commande ne peut se chevaucher.

---

## 4. L'odométrie et sa dérive

### 4.1 Ce qu'est l'odométrie

Le robot suit sa position en **cumulant ses déplacements**.

```
        position = position_initiale + somme de tous les mouvements
```

```python
def mettre_a_jour_position(x, y, cap, type_cmd, valeur):
    """
    Met à jour la position estimée après une commande.
    """
    if type_cmd == 'ROTATE':
        cap = normaliser_angle(cap + valeur)
    else:
        rad = math.radians(cap)
        x += valeur * math.cos(rad)
        y += valeur * math.sin(rad)

    return x, y, cap
```

C'est le même principe que l'intégration du gyroscope, appliqué à la
position au lieu de l'angle.

### 4.2 Le problème

Cette méthode **dérive**. Chaque mouvement introduit une petite erreur, et
rien ne vient jamais la corriger.

```
        Mouvement  1  → erreur ±1 cm      → écart négligeable
        Mouvement  5  → erreur ±5 cm      → écart visible
        Mouvement 15  → erreur ±15 cm     → trois cellules de grille
```

Les erreurs s'**additionnent** sans se compenser, parce qu'elles n'ont
aucune raison d'être de signes opposés. C'est ce qu'on appelle une
**marche aléatoire** dont l'écart-type croît avec la racine du nombre de
pas — dans le meilleur des cas, et linéairement s'il y a un biais
systématique.

### 4.3 Pourquoi c'est grave ici

L'arène fait 200 cm. Les cellules font 5 cm. Une dérive de 15 cm
représente trois cellules.

Concrètement :

```
Le robot croit être devant l'objet
    → il est en réalité 15 cm à côté
    → le bras se referme sur le vide

Le robot croit être devant la poubelle organique
    → il est devant la poubelle plastique
    → l'objet est déposé au mauvais endroit
```

Les deux échecs sont visibles en démonstration.

---

## 5. Les sources d'erreur

Comprendre d'où vient la dérive permet de savoir laquelle attaquer en
premier.

### 5.1 Le glissement de roue

L'encodeur compte les tours de roue. Si la roue patine, elle tourne sans
que le robot avance.

```
        Encodeur : 60 impulsions → 30,6 cm annoncés
        Réalité  : la roue a patiné → 28 cm parcourus
        Erreur   : 2,6 cm par déplacement
```

**Aucun capteur du robot ne peut détecter cela.** C'est la limite
fondamentale de l'odométrie par encodeurs.

### 5.2 L'imprécision des rotations

Le gyroscope est bon, mais la marge d'inertie de 3° et le dépassement réel
laissent une erreur de un à trois degrés par rotation.

Une erreur d'angle a un effet qui **croît avec la distance parcourue
ensuite** :

```
        Erreur de cap de 2°
        Après 50 cm de trajet :
            écart latéral = 50 × sin(2°) = 1,7 cm
        Après 150 cm :
            écart latéral = 150 × sin(2°) = 5,2 cm
```

C'est la source d'erreur la plus insidieuse : elle se manifeste **plus
tard**, loin du geste qui l'a causée.

### 5.3 La discrétisation de la grille

Une cellule fait 5 cm. Une position exprimée en cellules est donc connue à
±2,5 cm au mieux.

```python
i, j = grille.cm_vers_cellule(x_cm, y_cm)    # perte d'information
x_cm, y_cm = grille.cellule_vers_cm(i, j)    # x_cm a changé
```

Cette erreur ne s'accumule pas — elle est bornée — mais elle s'ajoute aux
autres.

### 5.4 Le centre de rotation

Le robot est supposé pivoter autour de son centre géométrique. En réalité,
selon l'adhérence des quatre roues, le centre de rotation effectif se
déplace de quelques centimètres.

Une rotation n'est donc pas une rotation pure : elle comporte une petite
translation parasite, non modélisée.

### 5.5 Le bilan

| Source | Ordre de grandeur | Cumulative ? |
|---|---|---|
| Glissement de roue | 1–3 cm par déplacement | oui |
| Erreur de rotation | 1–3° par rotation | oui, avec effet différé |
| Discrétisation | ±2,5 cm | non, bornée |
| Centre de rotation | 1–2 cm par rotation | oui |

Les trois sources cumulatives justifient un mécanisme de correction.

---

## 6. Le principe du recalage

### 6.1 L'idée

Puisque la dérive est inévitable, il faut la **remettre à zéro
périodiquement** en observant un élément fixe et reconnaissable de
l'environnement.

En robotique, un tel élément s'appelle un **amer** — le terme vient de la
navigation maritime, où un amer est un point de repère côtier servant à
faire le point.

```
        Position estimée par odométrie   : (80, 60)
        │
        ├─► observer un amer
        ├─► en déduire la position réelle : (92, 58)
        │
        └─► remplacer l'estimation par la mesure
            → la dérive accumulée disparaît
```

### 6.2 Ce qui fait un bon amer

Il doit être **fixe** — un objet à collecter ne convient pas, puisqu'il
disparaîtra.

Il doit être **reconnaissable sans ambiguïté** — sinon on risque de se
recaler sur le mauvais élément, ce qui est pire que de ne pas se recaler.

Il doit être **visible depuis une grande partie de l'arène** — un amer
qu'on ne voit que d'un seul endroit ne sert presque jamais.

### 6.3 L'amer de notre arène

Le **mur des poubelles** réunit les trois conditions.

Il est fixe. Il est reconnaissable — c'est le seul mur portant quatre
saillies régulières. Et il occupe 90 % d'un mur de deux mètres, donc il est
visible depuis presque partout.

C'est un heureux hasard de la conception de l'arène : l'élément qui définit
la mission fournit aussi le repère qui permet de l'accomplir.

---

## 7. Le recalage sur le mur des poubelles

> **Mise à jour architecture.** La procédure ci-dessous détecte le mur
> par un scan TF-Luna, devenu impraticable au-delà de ~24 cm avec le
> montage actuel (cours 01, section 1.9). Le principe du recalage sur un
> amer fixe (section 6) reste valide, mais l'amer sera détecté par
> **caméra + marqueurs ArUco** plutôt que par régression sur un nuage de
> points TF-Luna — un marqueur ArUco donne directement une pose (position
> + orientation) relative, ce qui simplifie d'ailleurs le calcul par
> rapport à la régression de droite décrite ici. Le code de cette section
> est à réécrire ; le reste du document (odométrie, dérive, approche
> finale) reste applicable tel quel.

### 7.1 Le principe géométrique

Une fois la droite du mur détectée, deux informations en découlent.

**La distance au mur** donne une coordonnée : la position du robot le long
de la normale au mur.

**La position le long du mur** donne l'autre coordonnée, obtenue en
identifiant quelle poubelle est devant le robot et à quelle distance
latérale.

```
        ──[P1]──[P2]──[P3]──[P4]──────  mur
                  │
                  │ h = 118 cm     ← distance mesurée au mur
                  │
             ●────┘
              s = +12 cm            ← décalage latéral par rapport à P2
```

Deux coordonnées mesurées, donc une position complète.

### 7.2 La procédure

```python
def recaler_position(grille, poubelles_connues):
    """
    Relance un scan court, détecte le mur des poubelles,
    et en déduit la position réelle du robot.

    Retourne (x_cm, y_cm, cap_deg) ou None si le mur
    n'a pas été identifié de façon fiable.
    """
    # 1. Scan court — 180° suffit si le mur est devant
    points = esp32_link.scanner()
    if not points:
        return None

    # 2. Détecter la droite du mur
    obstacles = [polaire_vers_cartesien(a, d) for a, d in points]
    centre, u = direction_principale(obstacles)

    if ecart_rms(obstacles, centre, u) > TOLERANCE_ALIGNEMENT_CM:
        return None          # ce n'est pas un mur net

    # 3. Détecter les renflements et vérifier l'espacement
    poubelles_vues = detecter_renflements(obstacles, centre, u)
    if len(poubelles_vues) < 2:
        return None          # pas assez pour se repérer

    # 4. En déduire la position du robot dans le repère du mur
    #    Le robot est à l'origine du scan, donc sa distance au mur
    #    est l'opposé de la coordonnée h du centre du mur
    n_vec = (-u[1], u[0])
    h_robot = -(centre[0] * n_vec[0] + centre[1] * n_vec[1])
    s_robot = -(centre[0] * u[0]     + centre[1] * u[1])

    # 5. Convertir dans le repère de l'arène
    x_cm, y_cm = repere_mur_vers_arene(s_robot, h_robot, poubelles_connues)

    # 6. Le cap se déduit de l'orientation mesurée du mur
    cap = deduire_cap(u, poubelles_connues)

    return x_cm, y_cm, cap
```

### 7.3 Le point subtil — l'origine du scan

Un scan est exprimé dans le repère du **robot**, qui est donc à l'origine.
La détection du mur donne son centre de gravité **relativement au robot**.

Pour obtenir la position du robot par rapport au mur, il faut donc
**inverser le signe** — d'où les deux moins dans le calcul de `h_robot` et
`s_robot`.

C'est exactement le genre d'inversion qui produit des bugs si on ne prend
pas le temps de nommer les repères. La règle : toujours écrire dans le
commentaire quel repère porte quelle grandeur.

### 7.4 Quand recaler

Trois moments s'imposent naturellement.

**Après la cartographie initiale.** C'est là que la position de départ est
établie. Sans recalage, on ne connaîtrait la position du robot que par
supposition.

**Avant chaque saisie d'objet.** C'est le moment où la précision compte le
plus : le bras a une tolérance de quelques centimètres. Se recaler juste
avant limite l'erreur au strict minimum.

**Après chaque dépôt.** Le robot est alors juste devant le mur des
poubelles, à courte distance — les conditions de mesure sont
excellentes, et le recalage est presque gratuit puisqu'on est déjà bien
placé.

### 7.5 Le coût

Un recalage complet demande un scan, soit environ 50 secondes. C'est
beaucoup pour être fait à chaque objet.

Deux optimisations possibles.

**Le scan partiel.** Si on sait approximativement où est le mur, on ne
scanne que le secteur angulaire concerné — par exemple 60° au lieu de
180°, soit trois fois moins de temps.

**Le recalage à une seule dimension.** Souvent, seule la distance au mur
est nécessaire, et une unique mesure du TF-Luna pointé vers le mur
suffit — moins d'une seconde.

```python
def recaler_distance_mur(angle_vers_mur):
    """
    Recalage rapide : une seule mesure vers le mur.
    Corrige la coordonnée perpendiculaire au mur,
    pas la coordonnée latérale.
    """
    servo.aller_a(angle_vers_mur)
    sleep_ms(400)
    distance = tf_luna.lire_distance_stable()
    servo.aller_a(90)
    return distance
```

Ce recalage partiel ne corrige qu'une coordonnée sur deux, mais il coûte
mille fois moins cher. Une stratégie raisonnable est de faire un recalage
complet toutes les trois ou quatre collectes, et un recalage partiel entre
chacune.

---

## 8. L'approche finale d'un objet

### 8.1 Pourquoi l'odométrie ne suffit pas

Le bras a une tolérance de quelques centimètres. La dérive peut atteindre
15 cm. L'approche finale ne peut donc pas reposer sur l'odométrie seule.

### 8.2 L'asservissement sur le TF-Luna

La solution est de **mesurer** la distance à l'objet plutôt que de la
calculer.

```python
DISTANCE_SAISIE_CM = 15
TOLERANCE_CM       = 2

def approche_finale():
    """
    Termine l'approche en s'asservissant sur la mesure
    du TF-Luna plutôt que sur l'odométrie.
    """
    for tentative in range(10):
        distance = mesurer_distance_frontale()

        if distance == -1:
            etat.journaliser("Objet non détecté à l'approche finale")
            return False

        ecart = distance - DISTANCE_SAISIE_CM

        if abs(ecart) <= TOLERANCE_CM:
            return True                    # bien placé

        if ecart > 0:
            esp32_link.avancer(min(ecart, 10))       # trop loin
        else:
            esp32_link.reculer(min(-ecart, 10))      # trop près

    return False        # n'a pas convergé
```

C'est une **boucle de rétroaction** : mesurer, comparer, corriger,
recommencer. Le même principe que le correcteur proportionnel de
`deplacement.py`, appliqué à la position au lieu du cap.

### 8.3 Le plafonnement des corrections

```python
esp32_link.avancer(min(ecart, 10))
```

Le `min(ecart, 10)` limite chaque correction à 10 cm. Si la mesure est
aberrante — un parasite donnant 200 cm — le robot ne partira pas
brutalement en avant.

C'est une protection contre une mesure fausse, pas contre un cas normal :
en régime nominal, l'écart est de quelques centimètres.

### 8.4 La convergence

Dix tentatives suffisent largement. En pratique, deux ou trois corrections
amènent dans la tolérance.

Si la boucle n'a pas convergé après dix essais, quelque chose ne va pas —
objet déplacé, mesure instable, obstacle intermédiaire. Mieux vaut
abandonner cet objet et passer au suivant que de s'acharner.

### 8.5 Le centrage latéral

Le TF-Luna donne la distance frontale, pas le décalage latéral. Pour
centrer l'objet devant la pince, deux options.

**Balayer avec le servo** et retenir l'angle où la distance est minimale —
c'est la direction de l'objet.

```python
def trouver_direction_objet():
    """
    Balaye un secteur devant le robot et retourne l'angle
    où l'objet est le plus proche.
    """
    meilleur_angle = 90
    meilleure_distance = 999

    for angle in range(60, 121, 3):
        servo.aller_a(angle)
        sleep_ms(200)
        d = tf_luna.lire_distance_stable()
        if d != -1 and d < meilleure_distance:
            meilleure_distance = d
            meilleur_angle = angle

    servo.aller_a(90)
    return meilleur_angle, meilleure_distance
```

Si l'angle trouvé n'est pas 90°, le robot doit pivoter de la différence.

**Utiliser la caméra**, qui donne la position horizontale de l'objet dans
l'image. C'est plus précis mais demande une calibration de la caméra —
sujet du cours suivant.

---

## 9. L'évitement d'obstacle imprévu

### 9.1 Le cas

Le chemin a été calculé sur la carte. Mais un objet a pu être manqué au
scan — dans l'ombre d'un autre, ou trop petit pour être détecté.

Le robot va alors droit dessus.

### 9.2 La détection en cours de route

Le TF-Luna pointé vers l'avant peut servir de détecteur d'obstacle pendant
les déplacements.

```python
DISTANCE_ALERTE_CM = 25

def avancer_avec_surveillance(distance_cm):
    """
    Avance par tranches, en vérifiant l'avant entre chaque.
    Retourne False si un obstacle imprévu bloque le passage.
    """
    restant = distance_cm
    TRANCHE = 10

    while restant > 0:
        d = tf_luna.lire_distance()          # lecture rapide

        if d != -1 and d < DISTANCE_ALERTE_CM:
            esp32_link.stop()
            etat.journaliser("Obstacle imprévu à {} cm".format(d))
            return False

        pas = min(TRANCHE, restant)
        if not esp32_link.avancer(pas):
            return False
        restant -= pas

    return True
```

### 9.3 Le compromis

Découper un déplacement en tranches de 10 cm coûte du temps : chaque
tranche implique un arrêt, un `OK`, un redémarrage.

```
        Déplacement de 100 cm :
            en une fois     → 1 arrêt,  ~6 s
            en 10 tranches  → 10 arrêts, ~15 s
```

Deux fois et demie plus lent. Le choix dépend de la confiance dans la
carte.

Une stratégie raisonnable : tranches longues — 30 cm — en début de trajet,
là où la carte est fiable, et tranches courtes — 10 cm — à l'approche de
la cible.

### 9.4 La réaction

Si un obstacle imprévu est détecté, trois réponses possibles.

**Ajouter l'obstacle à la carte et replanifier.** C'est la réponse la plus
propre : on marque la cellule, on redilate, on relance A\*.

```python
grille.ajouter_obstacle_ponctuel(position_estimee_obstacle)
grille.dilater()
nouveau_chemin = calculer_chemin(grille, position_actuelle, objectif)
```

**Rescanner localement**, puis replanifier. Plus coûteux mais plus fiable —
on découvre peut-être plusieurs obstacles à la fois.

**Abandonner cet objet** et passer au suivant. Le plus simple, et parfois
le plus sage si le temps est compté.

---

## 10. La stratégie complète

### 10.1 L'enchaînement

```
CARTOGRAPHIE
    manœuvre initiale
    double scan
    construction de la grille
    détection du mur et des poubelles
    RECALAGE COMPLET → position de départ établie
    identification des objets candidats
    planification de la tournée (TSP)

POUR CHAQUE OBJET DE LA TOURNÉE
    │
    ├── calcul du chemin (A*)
    ├── lissage du chemin
    ├── conversion en commandes
    ├── exécution avec surveillance
    │
    ├── RECALAGE PARTIEL → distance au mur corrigée
    │
    ├── approche finale asservie au TF-Luna
    ├── centrage latéral
    │
    ├── identification par caméra
    │     forme inconnue → objet suivant
    │
    ├── saisie : ARM_DOWN, GRAB, ARM_UP
    │
    ├── calcul du chemin vers la poubelle
    ├── exécution
    ├── dépôt : BASE, RELEASE, BASE_CENTER
    │
    ├── RECALAGE COMPLET (on est devant le mur, c'est gratuit)
    │
    └── mise à jour de la grille : objet retiré, dilatation locale
```

### 10.2 Le budget temps

Estimation pour un objet, sur notre arène :

| Étape | Durée |
|---|---|
| Calcul A\* + lissage + TSP | négligeable |
| Trajet vers l'objet | 10–20 s |
| Recalage partiel | 1 s |
| Approche finale | 5–10 s |
| Identification caméra | 1–2 s |
| Saisie | 5 s |
| Trajet vers la poubelle | 10–20 s |
| Dépôt | 5 s |
| Recalage complet | 50 s, ou 5 s en partiel |
| **Total par objet** | **50–110 s** |

Pour cinq objets, plus les 100 secondes de cartographie initiale : entre
cinq et dix minutes.

Le recalage complet représente une part importante du budget. C'est
l'argument principal en faveur du scan partiel — 60° au lieu de 180°.

### 10.3 Les modes de défaillance

Il vaut mieux les anticiper que les découvrir en démonstration.

| Défaillance | Symptôme | Réponse |
|---|---|---|
| A\* ne trouve pas de chemin | mission bloquée | rescanner, ou abandonner l'objet |
| Approche finale ne converge pas | dix tentatives échouées | abandonner l'objet |
| Objet non identifié par la caméra | forme inconnue | ignorer, objet suivant |
| Recalage impossible | mur non détecté | continuer en odométrie, avertir |
| Obstacle imprévu | TF-Luna alerte | ajouter à la carte, replanifier |
| Pince vide après saisie | non détectable | le robot dépose du vide |

Le dernier cas est le seul sans réponse : rien ne permet de vérifier que
la pince a effectivement saisi quelque chose. Un capteur de force ou un
contact dans la pince le permettrait — c'est une amélioration possible.

### 10.4 Ce qui reste à décider

Trois questions restent ouvertes, et il faudra les trancher sur le terrain
plutôt qu'en théorie.

**La fréquence des recalages.** Complet à chaque objet est trop lent,
jamais est trop imprécis. La bonne cadence dépend de la dérive réelle
mesurée, qui n'est pas encore connue.

**La taille des tranches de surveillance.** Elle dépend de la confiance
dans la carte, qui dépend de la qualité du scan dans l'arène réelle.

**La stratégie de centrage latéral.** Balayage au TF-Luna ou centrage
caméra — le second est plus précis mais demande une calibration.

Ces trois paramètres iront dans `config.py`, ajustables depuis
l'interface web. C'est exactement le type de réglage qu'on ne peut pas
fixer avant les essais.

---

## Récapitulatif des formules

| Objet | Formule |
|---|---|
| Cap vers un point | `atan2(Δy, Δx)` |
| Distance entre cellules | `r × √(Δi² + Δj²)` |
| Rotation à effectuer | `normaliser(cap_cible − cap_actuel)` |
| Normalisation d'angle | `(angle + 180) mod 360 − 180` |
| Odométrie, translation | `x += d·cos(cap)` , `y += d·sin(cap)` |
| Odométrie, rotation | `cap = normaliser(cap + Δ)` |
| Effet d'une erreur de cap | `écart_latéral = distance × sin(erreur)` |
| Écart d'approche | `ecart = distance_mesurée − distance_cible` |

---

## Ce qu'il faut retenir

**atan2 et non atan.** Deux arguments séparés, pas de division par zéro,
et les quatre quadrants correctement distingués.

**Tout angle doit être normalisé.** Sinon le robot fait un tour complet
là où vingt degrés suffisaient.

**L'odométrie dérive, c'est inévitable.** Le glissement de roue n'est
détectable par aucun capteur du robot.

**Une erreur de cap se paie plus tard.** Deux degrés d'écart deviennent
cinq centimètres après un mètre cinquante. C'est la source d'erreur la
plus insidieuse.

**Le recalage sur un amer remet la dérive à zéro.** Le mur des poubelles
est un amer idéal — fixe, reconnaissable, visible de partout.

**L'approche finale doit être mesurée, pas calculée.** Le bras a une
tolérance de quelques centimètres ; l'odométrie n'y suffit pas.

**Anticiper les modes de défaillance.** Chaque étape peut échouer, et
chaque échec doit avoir une réponse prévue — même si cette réponse est
« abandonner cet objet ».

Le fichier suivant, `cours_08_vision.md`, traite de l'identification des
formes : constitution du jeu de données, entraînement, et inférence sur le
Raspberry Pi.
