# Cours 01 — Les capteurs

## Physique, formules, avantages et limites

Ce document traite chaque capteur de la même façon : ce qu'il mesure
physiquement, comment le signal est converti en nombre, quelles formules
s'appliquent, et où sont ses limites. C'est la partie la plus importante
du cours : un capteur mal compris produit des données fausses que le
logiciel ne peut pas rattraper.

---

## Table des matières

1. [TF-Luna — LIDAR à temps de vol](#1-tf-luna--lidar-à-temps-de-vol)
2. [MPU6050 — Centrale inertielle MEMS](#2-mpu6050--centrale-inertielle-mems)
3. [Encodeurs optiques MH Sensor](#3-encodeurs-optiques-mh-sensor)
4. [Servomoteurs SG90](#4-servomoteurs-sg90)
5. [Moteurs à courant continu et L293D](#5-moteurs-à-courant-continu-et-l293d)
6. [Tableau comparatif](#6-tableau-comparatif)

---

## 1. TF-Luna — LIDAR à temps de vol

### 1.1 Le principe physique

Le TF-Luna appartient à la famille des capteurs **ToF**, pour *Time of
Flight* — temps de vol. Le principe tient en une phrase : on émet de la
lumière, elle rebondit sur un objet, on mesure combien de temps elle a
mis pour revenir.

```
        émetteur ────────────────────►  objet
                                          │
        récepteur ◄───────────────────────┘

        Δt = temps aller-retour
```

La lumière voyageant à vitesse connue, la distance s'en déduit :

```
        d = c × Δt / 2

où :  c  = 3 × 10⁸ m/s   (vitesse de la lumière)
      Δt = temps aller-retour mesuré
      / 2 car la lumière fait l'aller ET le retour
```

### 1.2 Pourquoi c'est techniquement difficile

Faisons le calcul pour un objet à 1 mètre :

```
        Δt = 2 × 1 m / (3 × 10⁸ m/s)
           = 6,67 × 10⁻⁹ s
           = 6,67 nanosecondes
```

Six nanosecondes. Pour situer, un processeur à 1 GHz exécute une
instruction par nanoseconde — il aurait le temps de faire six opérations
pendant le trajet complet de la lumière.

Mesurer directement un tel intervalle demanderait une électronique à
plusieurs gigahertz, coûteuse et énergivore. Les capteurs bon marché
utilisent donc une astuce : au lieu d'envoyer une impulsion et de
chronométrer, ils émettent une lumière **modulée en continu** et mesurent
le **déphasage** entre le signal émis et le signal reçu.

```
Signal émis   :  ╱╲╱╲╱╲╱╲╱╲
Signal reçu   :     ╱╲╱╲╱╲╱╲╱╲     ← décalé
                 ├──┤
                 déphasage φ
```

Le déphasage est proportionnel au temps de vol, donc à la distance :

```
        d = (φ / 2π) × (c / 2f)

où f est la fréquence de modulation
```

L'avantage est qu'un déphasage se mesure avec de l'électronique lente et
bon marché. C'est ce qui rend un capteur ToF possible à 20 €.

Le TF-Luna utilise une **diode infrarouge à 850 nm** — invisible à l'œil
nu, ce qui explique qu'on ne voit rien quand il fonctionne.

### 1.3 Le protocole de communication

Le capteur transmet en continu, sans qu'on ait à demander, des trames de
**9 octets** à 115200 bauds :

```
Octet   Contenu               Rôle
─────   ───────────────       ────────────────────────────────
  0     0x59                  en-tête, valeur fixe
  1     0x59                  en-tête, valeur fixe
  2     Dist_L                distance, octet de poids faible
  3     Dist_H                distance, octet de poids fort
  4     Amp_L                 amplitude, octet de poids faible
  5     Amp_H                 amplitude, octet de poids fort
  6     Temp_L                température, octet faible
  7     Temp_H                température, octet fort
  8     Checksum              somme de contrôle
```

### 1.4 Reconstruction des valeurs sur 16 bits

Un octet code 256 valeurs — de 0 à 255. Insuffisant pour une distance
qui va jusqu'à 800 cm. Le capteur utilise donc deux octets, soit
**16 bits**, ce qui donne 65 536 valeurs possibles.

La reconstruction se fait ainsi :

```
        valeur = octet_faible + octet_fort × 256
```

Pourquoi 256 ? Parce que l'octet fort représente les bits de poids 8 à
15. Le multiplier par 256 revient à le décaler de 8 positions binaires :

```
octet_fort  = 0000 0001                  (valeur 1)
× 256       = 0000 0001 0000 0000        (valeur 256)
octet_faible=           0010 1100        (valeur 44)
─────────────────────────────────────
total       = 0000 0001 0010 1100        (valeur 300)
```

Le TF-Luna envoie l'octet faible **en premier**. Cette convention
s'appelle *little-endian* — littéralement « petit bout d'abord ». Tous
les capteurs ne font pas ce choix ; le MPU6050, on le verra, fait
l'inverse. C'est une source d'erreur classique quand on écrit un driver.

Dans notre code :

```python
distance  = trame[2] + trame[3] * 256      # en centimètres
amplitude = trame[4] + trame[5] * 256
```

### 1.5 La somme de contrôle

La transmission série peut corrompre un octet — parasite électrique,
mauvais contact. Le neuvième octet permet de le détecter :

```
        checksum = (somme des octets 0 à 7) modulo 256
```

En Python, le modulo 256 s'écrit avec un ET binaire, plus rapide :

```python
def _verifier_checksum(trame):
    total = sum(trame[:8]) & 0xFF     # & 0xFF ≡ modulo 256
    return total == trame[8]
```

Le `& 0xFF` conserve uniquement les 8 bits de poids faible, ce qui est
exactement le reste de la division par 256.

Une trame dont le checksum ne correspond pas est **jetée**. On préfère
perdre une mesure que d'intégrer une distance fausse dans la carte.

### 1.6 L'amplitude — l'indicateur de fiabilité

C'est la donnée la plus sous-estimée du capteur. L'amplitude mesure la
**quantité de lumière revenue**.

```
Amplitude élevée  → beaucoup de lumière revenue → mesure fiable
Amplitude faible  → peu de lumière revenue      → mesure douteuse
```

Le datasheet est explicite : la distance est **non fiable** si
l'amplitude est inférieure à 100, ou égale à 65535 — cette dernière
valeur signalant une saturation du récepteur.

Ce qui fait varier l'amplitude :

| Situation | Amplitude | Raison |
|---|---|---|
| Surface blanche, plane, proche | élevée | réflexion maximale |
| Surface noire | faible | absorbe l'infrarouge |
| Surface courbe (sphère) | faible | disperse le faisceau |
| Objet transparent | très faible | la lumière traverse |
| Objet très proche, réfléchissant | 65535 | saturation |
| Objet lointain | faible | la lumière se disperse en 1/d² |

D'où le filtre dans notre driver :

```python
AMPLITUDE_MIN    = 100
AMPLITUDE_SUREXP = 65535

def _amplitude_valide(amplitude):
    if amplitude < AMPLITUDE_MIN:
        return False          # signal trop faible
    if amplitude == AMPLITUDE_SUREXP:
        return False          # saturation
    return True
```

Conséquence pratique : le nombre de points d'un scan est **variable**. Un
scan dans une arène claire renvoie presque 181 points ; le même scan face
à des objets sombres en renvoie beaucoup moins. Ce n'est pas un bug.

### 1.7 La précision et pourquoi on prend la médiane

Le datasheet donne un écart-type qui dépend de l'amplitude :

```
Amplitude 100    → écart-type ±3 cm
Amplitude 2000   → écart-type ±0,5 cm
```

En pratique, sur nos essais, deux lectures consécutives sur un objet
immobile diffèrent de 1 cm environ. Pour stabiliser, on prend cinq
mesures et on garde la **médiane** — la valeur centrale après tri.

```
Cinq mesures  : 120, 118, 121, 119, 120
Triées        : 118, 119, 120, 120, 121
Médiane       : 120  (indice 2, l'élément central)
```

Pourquoi la médiane et non la moyenne ? Parce qu'une valeur aberrante ne
la déplace pas.

```
Mesures        : 120, 118, 200, 119, 120     ← 200 est un parasite
Moyenne        : 135,4                        ← faussée de 15 cm
Médiane        : 120                          ← inchangée
```

Le code correspondant :

```python
def lire_distance_stable():
    mesures = []
    for _ in range(NB_MESURES):          # NB_MESURES = 5
        d = lire_distance()
        if d != -1:
            mesures.append(d)
    if not mesures:
        return -1
    mesures.sort()
    return mesures[len(mesures) // 2]    # élément central
```

Le coût est la latence : cinq mesures à 100 Hz font 50 ms. C'est pourquoi
le driver expose **deux fonctions** — `lire_distance()` rapide pour la
détection d'obstacle pendant la navigation, `lire_distance_stable()`
précise pour la cartographie.

### 1.8 Le mode de communication et la broche 5

Le TF-Luna sait parler deux langages : UART et I2C. C'est la broche 5 qui
choisit, et le datasheet est contre-intuitif :

```
Broche 5 reliée à GND    → mode I2C
Broche 5 reliée à 3,3 V  → mode UART
```

Un câblage inversé donne un capteur parfaitement alimenté qui ne répond
jamais. Nous utilisons l'UART, donc **broche 5 sur 3,3 V**.

### 1.9 Avantages et limites

**Ce que le TF-Luna fait bien.** Il est précis — de l'ordre du
centimètre. Il est rapide, jusqu'à 250 Hz. Il fonctionne dans le noir
complet, puisqu'il fournit sa propre lumière. Il est peu sensible à la
couleur de l'objet, contrairement à un capteur infrarouge de proximité.
Et il coûte vingt fois moins qu'un LIDAR 2D.

**Ses limites.** Il ne mesure qu'**une seule direction** — d'où le servo.
Sa portée minimale de 20 cm crée une zone morte : c'est ce qui explique
les valeurs de 9 à 14 cm observées dans nos premiers essais, qui ne
voulaient rien dire. Les surfaces courbes, sombres ou transparentes le
mettent en difficulté. Le soleil direct, riche en infrarouge, peut
saturer le récepteur. Et il donne une distance sans aucune information
sur la **nature** de l'objet — d'où la nécessité de la caméra.

**Mise à jour — la limite qui a le plus compté sur le terrain.** Le
TF-Luna est monté **proche du sol**. Or son faisceau a une certaine
divergence, et à cette hauteur, **au-delà d'environ 24 cm il n'intercepte
plus que le sol** au lieu de porter sur les murs et obstacles de l'arène
(2 m de côté). Ce n'est pas un défaut du capteur : c'est une conséquence
géométrique de sa hauteur de montage par rapport à sa portée minimale de
20 cm — la fenêtre utile est trop étroite pour un scan de cartographie.

Conséquence pour le projet : le scan polaire 0°-180° décrit au cours 04
pour construire la carte de l'arène **n'est plus praticable avec ce
capteur dans ce montage**. Le projet s'oriente vers une **navigation à la
caméra avec des marqueurs ArUco**, qui reprend le rôle de « scan » et de
localisation. Le TF-Luna garde un usage à courte portée : détection
d'obstacle immédiat, approche finale devant un objet — les deux cas où
24 cm de portée utile suffisent largement.

---

## 2. MPU6050 — Centrale inertielle MEMS

### 2.1 Ce que veut dire MEMS

**MEMS** signifie *Micro Electro-Mechanical System*. Ce sont de
véritables pièces mécaniques — masses, ressorts, poutres — gravées dans
le silicium à l'échelle du micromètre. Le MPU6050 contient donc des
mécanismes mobiles microscopiques.

### 2.2 L'accéléromètre — masse sur ressorts

Le principe est celui d'une masse suspendue par des ressorts entre deux
plaques conductrices.

```
        plaque fixe
        ═══════════
             │  ← distance d1
        ┌────┴────┐
   ~~~~─┤  masse  ├─~~~~     ressorts
        └────┬────┘
             │  ← distance d2
        ═══════════
        plaque fixe
```

Quand le capteur accélère vers le haut, l'inertie retient la masse, qui
se rapproche de la plaque du bas. La **capacité électrique** entre la
masse et chaque plaque dépend de la distance :

```
        C = ε × A / d

où  ε = permittivité du milieu
    A = surface des plaques
    d = distance
```

Mesurer la différence de capacité entre les deux côtés donne le
déplacement, donc l'accélération. Trois de ces structures, orientées
perpendiculairement, donnent les trois axes.

**Un point crucial** : un accéléromètre mesure l'accélération *propre*,
qui **inclut la gravité**. Posé à plat et immobile, il indique 9,81 m/s²
sur l'axe vertical — et non zéro. C'est ce que nous avons observé lors
des tests, avec un axe Z autour de 12 m/s² (un peu plus que 9,81 à cause
d'une légère inclinaison du châssis et des vibrations).

### 2.3 Le gyroscope — l'effet Coriolis

Un gyroscope MEMS ne tourne pas. Il exploite un phénomène plus subtil :
la **force de Coriolis**.

L'expérience de pensée classique : sur un manège en rotation, marchez en
ligne droite du centre vers le bord. Vous serez déporté sur le côté, sans
qu'aucune force ne vous pousse — c'est le référentiel qui tourne sous
vos pieds.

```
        F = -2m (ω × v)

où  m = masse
    ω = vitesse angulaire du référentiel
    v = vitesse de la masse dans le référentiel
```

Dans le capteur, une masse est mise en **vibration permanente** dans une
direction. Si le capteur tourne, la force de Coriolis dévie cette
vibration perpendiculairement. L'amplitude de la déviation est
proportionnelle à ω, la vitesse de rotation.

```
        vibration imposée
             ↕
        ┌─────────┐
        │  masse  │  ── déviation Coriolis ──►
        └─────────┘
             ↕
        rotation du capteur → déviation mesurable
```

**Point essentiel** : le gyroscope mesure une **vitesse** de rotation en
degrés par seconde, pas un angle. Pour obtenir un angle, il faut
intégrer.

### 2.4 Conversion des données brutes

Le MPU6050 transmet des entiers signés sur 16 bits, en **big-endian** —
octet de poids fort d'abord. C'est l'inverse du TF-Luna.

Un entier signé sur 16 bits couvre la plage −32768 à +32767. Les valeurs
négatives sont codées en **complément à deux** : si la valeur brute
dépasse 32768, elle représente en réalité un nombre négatif.

```python
def _entier_signe(octets):
    valeur = int.from_bytes(octets, 'big')
    if valeur >= 0x8000:                      # 0x8000 = 32768
        return -((65535 - valeur) + 1)
    return valeur
```

Vérifions sur un exemple :

```
Octets reçus  : [0xFF, 0x38]
Valeur brute  : 0xFF38 = 65336
65336 ≥ 32768 → nombre négatif
Valeur signée : -((65535 - 65336) + 1) = -(199 + 1) = -200
```

### 2.5 Les facteurs d'échelle

La valeur brute doit être divisée par un facteur qui dépend de la
**plage de mesure** configurée. Ce facteur correspond au nombre de pas
par unité physique.

Pour l'accéléromètre :

| Plage | Registre | Diviseur | Raisonnement |
|---|---|---|---|
| ±2 g | 0x00 | 16384 | 32768 pas / 2 g |
| ±4 g | 0x08 | 8192 | 32768 / 4 |
| ±8 g | 0x10 | 4096 | 32768 / 8 |
| ±16 g | 0x18 | 2048 | 32768 / 16 |

```
        accélération_en_g = valeur_brute / diviseur
        accélération_SI   = accélération_en_g × 9,80665
```

Pour le gyroscope :

| Plage | Registre | Diviseur |
|---|---|---|
| ±250 °/s | 0x00 | 131,0 |
| ±500 °/s | 0x08 | 65,5 |
| ±1000 °/s | 0x10 | 32,8 |
| ±2000 °/s | 0x18 | 16,4 |

```
        vitesse_angulaire = valeur_brute / diviseur
```

Le diviseur 131 se retrouve ainsi : 32768 pas divisés par 250 °/s donnent
131,07 pas par degré par seconde.

**Le compromis à comprendre** : une plage large permet de mesurer des
rotations violentes, mais chaque pas représente un angle plus grand — la
résolution baisse. Nous utilisons ±250 °/s, la plage la plus fine, car le
robot ne tourne jamais vite.

### 2.6 La calibration du biais

Un gyroscope au repos devrait lire exactement 0 °/s. En pratique il lit
une petite valeur constante, appelée **biais** ou *offset* — due aux
imperfections de fabrication.

Sur nos mesures, ce biais valait environ −0,2 °/s. Cela paraît
négligeable, mais l'intégration le transforme en dérive :

```
        biais = 0,2 °/s
        après 10 s → erreur de 2°
        après 60 s → erreur de 12°
```

La calibration consiste à mesurer ce biais au repos, puis à le soustraire
de chaque lecture :

```python
def calibrer(self):
    somme_z = 0.0
    for _ in range(100):
        donnees = self._lire_registres(_REG_GYRO_XOUT0)
        somme_z += donnees['z'] / diviseur
        sleep_ms(10)
    self._offset_gyr_z = somme_z / 100
```

Cent échantillons sur une seconde. **Le robot doit être parfaitement
immobile** pendant cette étape — sinon on calibre le mouvement lui-même
comme si c'était un défaut du capteur, et toutes les rotations suivantes
seront faussées.

### 2.7 L'intégration — de la vitesse à l'angle

Le gyroscope donne ω en °/s. Pour connaître l'angle parcouru, on somme
les petits déplacements angulaires :

```
        angle = ∫ ω dt        (formulation continue)

        angle += ω × Δt       (approximation discrète)
```

Concrètement :

```python
def mettre_a_jour_angle_z(self):
    maintenant = ticks_ms()
    dt = ticks_diff(maintenant, self._dernier_ticks) / 1000.0   # ms → s
    self._dernier_ticks = maintenant

    gyro = self.lire_gyroscope()
    self._angle_z += gyro['z'] * dt
    return self._angle_z
```

Exemple numérique :

```
ω  = 90 °/s          (rotation à 90 degrés par seconde)
Δt = 0,01 s          (appel toutes les 10 ms)
angle += 90 × 0,01 = 0,9° par appel

Après 1 seconde, soit 100 appels → 90° ✓
```

**Pourquoi la fréquence d'appel compte.** L'intégration suppose que ω est
constant pendant Δt. Plus Δt est petit, plus l'approximation est bonne.
D'où le `sleep_ms(10)` dans nos boucles de rotation : appeler toutes les
10 ms donne une erreur bien plus faible qu'appeler toutes les 100 ms.

### 2.8 Pourquoi la double intégration échoue

Le chef de projet avait proposé de mesurer la **distance** par double
intégration de l'accéléromètre :

```
        accélération → intégration → vitesse
        vitesse      → intégration → position
```

C'est mathématiquement correct et pédagogiquement séduisant. Nous
l'avons testé, et cela ne fonctionne pas. Voici pourquoi.

Une erreur constante ε sur l'accélération se propage ainsi :

```
        erreur sur vitesse  = ε × t          (croît linéairement)
        erreur sur position = ε × t² / 2     (croît en carré)
```

Avec le bruit mesuré sur notre MPU6050, environ ±0,5 m/s² :

```
        après 1 s → erreur position = 0,5 × 1²/2 = 0,25 m = 25 cm
```

Vingt-cinq centimètres d'erreur pour un déplacement censé faire 30 cm.
Inutilisable.

À cela s'ajoutent deux problèmes. Les **vibrations des moteurs** sont
lues comme des accélérations réelles, et sont bien plus fortes que
l'accélération du déplacement. Et le MPU6050 est un capteur d'entrée de
gamme, conçu pour l'orientation, pas pour l'odométrie de précision.

Nos mesures l'ont montré nettement : en poussant le robot vers l'avant,
aucun axe ne se distinguait clairement du bruit.

**La leçon** : la double intégration est un excellent exercice de
cinématique, mais un mauvais choix d'ingénierie avec ce capteur. C'est
pourquoi nous sommes passés aux encodeurs.

### 2.9 Avantages et limites

**Ce que le MPU6050 fait bien.** Il excelle pour les **rotations** : le
gyroscope est précis à court terme, ce qui suffit pour tourner de 90°
puisque l'opération ne dure que quelques secondes. Il ne nécessite aucune
référence externe, ni piste ni balise. Il est très bon marché et rapide,
jusqu'à 1 kHz.

**Ses limites.** La **dérive** est inévitable : l'intégration accumule
les erreurs sans jamais les corriger. Il n'a aucune notion de position
absolue — il ne sait dire que « j'ai tourné de tant depuis la
réinitialisation ». Il est sensible aux vibrations. Et il est inutilisable
pour mesurer une distance.

---

## 3. Encodeurs optiques MH Sensor

### 3.1 Le principe

Un disque percé de trous, fixé sur l'axe de la roue, passe entre une
diode infrarouge et un phototransistor.

```
        LED IR                  Phototransistor
          │                            │
          ▼      ┌───┐   ┌───┐         │
        ──────►  │   │   │   │  ──────►│
                 └───┘   └───┘
                 disque à trous

        Trou devant le capteur  → lumière passe   → signal bas
        Matière devant          → lumière bloquée → signal haut
```

Chaque passage de trou produit une transition du signal. Compter les
transitions revient à compter les fractions de tour.

### 3.2 La formule fondamentale

```
        Circonférence = π × diamètre
                      = π × 65 mm
                      = 204,2 mm

        Impulsions par tour = nombre de trous × transitions par trou
                            = 20 × 2
                            = 40

        Distance par impulsion = 204,2 / 40
                               = 5,105 mm
                               = 0,5105 cm
```

Le facteur 2 est le point qui nous a coûté un débogage. Nous avions
d'abord compté 20 impulsions par tour, ce qui donnait 1,021 cm par
impulsion — et le robot parcourait systématiquement **la moitié** de la
distance demandée.

L'explication est que chaque trou produit **deux** transitions du signal :
une quand il arrive devant le capteur, une quand il repart.

```
Signal :  ──┐   ┌───┐   ┌───┐   ┌──
            └───┘   └───┘   └───┘
            ↑   ↑   ↑   ↑   ↑   ↑
            2 transitions par trou
```

Le symptôme était parfaitement diagnostique : un facteur exactement 2
sur la distance indique presque toujours une erreur de comptage de
fronts.

### 3.3 Les interruptions matérielles

Une lecture par boucle serait insuffisante :

```python
# Approche naïve — perd des impulsions
while True:
    if pin.value() == 1:
        compteur += 1
```

À vitesse maximale, une impulsion peut durer 5 ms. Si la boucle est
occupée ailleurs pendant ce temps, l'impulsion est perdue — et la
distance mesurée devient fausse.

Les **interruptions** résolvent cela. Le matériel surveille la broche en
permanence et appelle une fonction dès qu'une transition se produit,
quoi que le programme soit en train de faire :

```python
def _callback_arriere(pin):
    global _compteur_arriere
    _compteur_arriere += 1

_pin_arriere.irq(trigger=Pin.IRQ_RISING, handler=_callback_arriere)
```

La fonction appelée doit être **la plus courte possible**. Pendant son
exécution, le reste du programme est suspendu. Une seule
incrémentation — c'est tout ce qu'on y fait.

### 3.4 Le filtrage des rebonds

Un capteur optique ne commute pas proprement. À la transition, le signal
oscille brièvement :

```
Signal idéal :  ────┐        ┌────
                    └────────┘

Signal réel  :  ────┐ ┌┐ ┌┐  ┌────
                    └─┘└─┘└──┘
                    ↑
                    rebonds → sur-comptage
```

Le remède est un délai minimal entre deux impulsions acceptées :

```python
DEBOUNCE_MS = 2

def _callback_arriere(pin):
    global _compteur_arriere, _dernier_ticks_arriere
    maintenant = ticks_ms()
    if ticks_diff(maintenant, _dernier_ticks_arriere) > DEBOUNCE_MS:
        _compteur_arriere += 1
        _dernier_ticks_arriere = maintenant
```

Le choix de 2 ms résulte d'un calcul. À vitesse maximale, la roue tourne
à environ 2,5 tours par seconde, soit 100 impulsions par seconde, donc
10 ms entre deux impulsions légitimes. Un seuil de 2 ms filtre les
rebonds — qui durent moins d'une milliseconde — sans jamais rejeter une
vraie impulsion.

**Trop court**, les rebonds passent et la distance est surestimée.
**Trop long**, de vraies impulsions sont perdues et la distance est
sous-estimée.

### 3.5 Un ou deux capteurs

Le montage prévoit deux encodeurs en diagonale — un avant, un arrière.
En théorie, la moyenne des deux donne la distance et leur différence
révèle la dérive.

En pratique, nos mesures ont montré des écarts importants entre les deux
capteurs, jusqu'à 44 impulsions sur un trajet de 30 cm. Comme le robot
ne déviait pas visiblement, l'explication la plus probable est un
problème de comptage sur l'un des deux, ou une perte d'interruptions
quand les deux se déclenchent simultanément.

Le driver expose donc **deux modes** :

```python
MODE_CAPTEURS = 1    # capteur arrière seul (défaut, plus stable)
MODE_CAPTEURS = 2    # moyenne des deux
```

Nous utilisons le mode 1. La correction de trajectoire est assurée par le
gyroscope, qui fait ce travail mieux que la comparaison de deux
encodeurs.

### 3.6 Avantages et limites

**Ce que les encodeurs font bien.** Ils mesurent la rotation réelle des
roues, donc sont **indépendants de la tension des piles, de l'adhérence
du sol et du poids** transporté. C'est ce qui a réglé notre problème de
distance imprécise. Ils sont peu coûteux et simples.

**Leurs limites.** Ils ne détectent pas le **glissement** : si une roue
patine sur place, l'encodeur compte des tours alors que le robot n'avance
pas. La résolution est limitée par le nombre de trous — 0,51 cm ici. Ils
exigent un alignement mécanique correct, comme notre débogage l'a
montré. Et ils ne donnent aucune information sur la direction.

---

## 4. Servomoteurs SG90

### 4.1 Ce qu'il y a dans le boîtier

Un servomoteur n'est pas un simple moteur. Il contient quatre éléments :

```
        ┌──────────────────────────────────┐
        │  moteur DC                       │
        │       ↓                          │
        │  réducteur à engrenages          │
        │       ↓                          │
        │  potentiomètre  ← mesure l'angle │
        │       ↓                          │
        │  circuit de commande             │
        │       ↑                          │
        │  signal PWM entrant              │
        └──────────────────────────────────┘
```

Le circuit compare en permanence l'angle demandé, encodé dans le signal
PWM, à l'angle réel mesuré par le potentiomètre. Il actionne le moteur
jusqu'à ce que les deux coïncident.

C'est un **asservissement en boucle fermée**, mais entièrement interne :
le microcontrôleur ne peut pas lire la position réelle. Il ne fait
qu'ordonner.

### 4.2 Le codage de l'angle par largeur d'impulsion

Le signal attendu est un PWM à 50 Hz, soit une période de 20 ms. C'est la
**largeur de l'impulsion** dans cette période qui code l'angle.

```
        Période = 1/50 = 20 ms

        ┌──┐                    ┌──┐
        │  │                    │  │        0,5 ms → 0°
        ┘  └────────────────────┘  └───

        ┌─────┐                 ┌─────┐
        │     │                 │     │     1,5 ms → 90°
        ┘     └─────────────────┘     └──

        ┌────────┐              ┌────────┐
        │        │              │        │  2,5 ms → 180°
        ┘        └──────────────┘        └─
```

En MicroPython, on ne règle pas directement la largeur mais le **rapport
cyclique** — `duty` — sur une échelle de 0 à 1023 :

```
        duty = (largeur_impulsion / période) × 1023

        0°   → (0,5 / 20) × 1023 = 25,6  ≈ 25
        90°  → (1,5 / 20) × 1023 = 76,7  ≈ 77
        180° → (2,5 / 20) × 1023 = 127,9 ≈ 128
```

### 4.3 Pourquoi calibrer chaque servo

Les valeurs théoriques 25 et 128 ne fonctionnent pas telles quelles.
Chaque servo diffère par ses tolérances de fabrication. Nos mesures :

| Servo | Duty min | Duty max |
|---|---|---|
| Scan | 25 | 130 |
| Base du bras | 35 | 135 |
| Bras | 30 | 115 |
| Pince | 90 (ouverte) | 114 (fermée) |

La pince est un cas particulier : sa plage utile est étroite car ses
mâchoires se bloquent mécaniquement au-delà. Dépasser 114 forcerait le
servo contre une butée, ce qui le fait chauffer et l'endommage à terme.

D'où la calibration systématique, et les **garde-fous** dans le code :

```python
def _mouvement_progressif(pwm, duty_depart, duty_cible,
                           duty_min, duty_max, nom):
    if duty_cible < duty_min:
        print("[ARM] duty {} sous le min ({}) — min appliqué"
              .format(duty_cible, duty_min))
        duty_cible = duty_min
    elif duty_cible > duty_max:
        print("[ARM] duty {} au-dessus du max ({}) — max appliqué"
              .format(duty_cible, duty_max))
        duty_cible = duty_max
```

Le choix de **ramener la valeur aux bornes** plutôt que de refuser la
commande est délibéré : le modèle par renforcement peut proposer
n'importe quelle valeur, et il ne doit jamais pouvoir casser le matériel.

### 4.4 La conversion angle vers duty

```
        duty = (angle / 180) × (duty_max − duty_min) + duty_min
```

C'est une interpolation linéaire. Vérification avec les valeurs du servo
de scan :

```
0°   → (0/180)   × (130−25) + 25 = 25
90°  → (90/180)  × 105 + 25 = 77,5 → 77
180° → (180/180) × 105 + 25 = 130
```

### 4.5 La résolution réelle

Un point important pour comprendre les données de scan :

```
        Niveaux de duty disponibles = 130 − 25 = 105
        Amplitude angulaire         = 180°
        Résolution                  = 180 / 105 = 1,71° par niveau
```

Le servo ne peut donc pas distinguer 1° de 2°. Quand on demande
181 positions espacées de 1°, deux positions consécutives donnent parfois
le même duty, et le servo ne bouge pas.

C'est exactement ce qu'on observe dans les données de scan :

```
angle 0 → 28 cm
angle 1 → 28 cm      ← même duty, servo immobile
angle 2 → 28 cm      ← même duty
angle 3 → 28 cm
```

Ce n'est pas un bug. Pour les poubelles, qui occupent 13° chacune, c'est
sans conséquence. Pour un petit objet de 4 cm à un mètre — 2,3° — cela
peut le faire manquer.

### 4.6 Le mouvement progressif

Un servo qui reçoit brutalement une nouvelle consigne se déplace à sa
vitesse maximale, ce qui secoue le bras et peut faire tomber l'objet
saisi. Le driver du bras déplace donc le duty **pas à pas** :

```python
DELAI_PAS_MS = 10

if duty_depart < duty_cible:
    for duty in range(duty_depart, duty_cible + 1):
        pwm.duty(duty)
        sleep_ms(DELAI_PAS_MS)
```

Un parcours de 100 niveaux prend ainsi une seconde, avec un mouvement
fluide.

Cette approche impose de **connaître la position de départ**, d'où la
persistance des positions dans `arm_etats.json`. Sans ce fichier, après
un redémarrage, le driver croirait le bras à 0° alors qu'il est à 180°,
et le mouvement serait inversé ou inexistant.

### 4.7 Avantages et limites

**Ce que le servo fait bien.** Il se positionne tout seul grâce à son
asservissement interne. Il ne demande qu'un fil de signal. Il est très
bon marché et suffisamment précis pour l'usage.

**Ses limites.** Son amplitude est limitée à 180°, ce qui nous a imposé
le double scan avec rotation du robot. La position réelle est
**illisible** depuis le microcontrôleur — on ordonne sans vérifier. Le
couple est faible, quelques kg·cm. La résolution effective est de 1,71°.
Et un servo bloqué contre une butée consomme fortement et chauffe.

---

## 5. Moteurs à courant continu et L293D

### 5.1 Le pont en H

Un moteur DC tourne dans un sens ou dans l'autre selon la polarité
appliquée. Pour inverser cette polarité sans inverser les fils, on
utilise un **pont en H** — quatre interrupteurs disposés en H autour du
moteur.

```
        +V                    +V
         │                     │
        ┌┴┐                   ┌┴┐
        │A│                   │B│
        └┬┘                   └┬┘
         │      ┌───────┐      │
         ├──────┤ MOTEUR├──────┤
         │      └───────┘      │
        ┌┴┐                   ┌┴┐
        │C│                   │D│
        └┬┘                   └┬┘
         │                     │
        GND                   GND

        A et D fermés → courant de gauche à droite → sens 1
        B et C fermés → courant de droite à gauche → sens 2
        A et C fermés → COURT-CIRCUIT — à éviter absolument
```

Le L293D intègre deux ponts en H, donc pilote deux moteurs. La carte
d'extension en contient deux, pour nos quatre moteurs.

### 5.2 Le contrôle de vitesse par PWM

On ne fait pas varier la tension. On l'applique par impulsions, en
faisant varier la **proportion de temps** où elle est présente :

```
duty = 100 %   ████████████████████   pleine vitesse
duty = 50 %    ████    ████    ████   demi-vitesse
duty = 25 %    ██      ██      ██     vitesse réduite
duty = 0 %                            arrêt
```

L'inertie mécanique du moteur lisse ces impulsions : il tourne à une
vitesse moyenne proportionnelle au rapport cyclique.

Cette méthode est bien plus efficace qu'une résistance variable, qui
dissiperait l'énergie excédentaire en chaleur. Ici, l'interrupteur est
soit fermé — pas de chute de tension — soit ouvert — pas de courant.
Dans les deux cas, très peu de pertes.

Notre code applique le duty sur la broche du sens voulu, et zéro sur
l'autre :

```python
def avancer(vitesse=VITESSE_NORMAL):
    _moteur_droit(vitesse, VITESSE_ARRET)      # FWD = vitesse, BWD = 0
    _moteur_gauche(vitesse, VITESSE_ARRET)
```

### 5.3 La rotation sur place

Faire tourner les côtés en sens opposés fait pivoter le robot **autour de
son centre**, sans se déplacer :

```python
def tourner_droite(vitesse=VITESSE_NORMAL):
    _moteur_droit(VITESSE_ARRET, vitesse)      # côté droit en arrière
    _moteur_gauche(vitesse, VITESSE_ARRET)     # côté gauche en avant
```

C'est ce qu'on appelle une **rotation différentielle**, et c'est le mode
le plus précis pour travailler avec le gyroscope : le centre du robot ne
bouge pas, donc l'angle mesuré correspond exactement à la rotation
effectuée.

### 5.4 L'appel de courant et le brownout

C'est le problème matériel qui nous a coûté le plus de temps.

Au démarrage, un moteur DC à l'arrêt présente une résistance très faible
et appelle un courant plusieurs fois supérieur à son courant nominal.
Quatre moteurs démarrant ensemble provoquent une chute de tension sur
l'alimentation.

Si cette chute descend sous le seuil de fonctionnement de l'ESP32, son
détecteur de sous-tension — *brownout detector* — le fait redémarrer.

Le symptôme observé était déroutant :

```
Test 1 — STATUS         → OK
Test 2 — FORWARD 20cm   → OK
Test 3 — BACKWARD 20cm  → SerialException: [Errno 5] Input/output error
```

L'ESP32 avait redémarré, son port USB s'était ré-énuméré, et le
descripteur de fichier détenu par le Pi était devenu invalide.

Les remèdes, par ordre d'efficacité : alimenter l'ESP32 **par la batterie
du robot** et non par le port USB du Pi, séparer les alimentations
logique et puissance en reliant les masses, et ajouter un condensateur de
découplage de 470 à 1000 µF aux bornes de l'alimentation moteurs, qui
absorbe le pic de courant.

### 5.5 Avantages et limites

**Ce que les moteurs DC font bien.** Ils sont simples, bon marché,
fournissent un couple correct, et se contrôlent en vitesse par PWM avec
une électronique minimale.

**Leurs limites.** Aucun retour de position — d'où les encodeurs. Un
comportement **non linéaire à bas duty** : en dessous d'environ 30 %, le
couple ne suffit plus à vaincre les frottements et le moteur ne démarre
pas. Une réponse asymétrique entre les côtés, deux moteurs identiques ne
tournant jamais exactement à la même vitesse — d'où la correction de
trajectoire. Et ces appels de courant qui perturbent l'alimentation.

---

## 6. Tableau comparatif

| Capteur | Mesure | Précision | Fréquence | Limite principale |
|---|---|---|---|---|
| TF-Luna | distance 1D | ±1 cm | 100 Hz | une seule direction, min 20 cm |
| MPU6050 gyro | vitesse angulaire | ±0,2 °/s de biais | 1 kHz | dérive par intégration |
| MPU6050 accél. | accélération | ±0,5 m/s² de bruit | 1 kHz | inutilisable en distance |
| Encodeur | rotation de roue | 0,51 cm | par impulsion | ne voit pas le glissement |
| Servo | position angulaire | 1,71° | 50 Hz | position non relisible |
| Moteur DC | — | — | — | aucun retour |

### La complémentarité

Aucun capteur ne suffit seul. C'est leur combinaison qui donne un système
utilisable :

```
Distance parcourue  →  encodeur          (le gyroscope en est incapable)
Angle de rotation   →  gyroscope         (l'encodeur en est incapable)
Position d'obstacle →  TF-Luna           (aucun autre ne le fait)
Nature de l'objet   →  caméra            (aucun capteur de distance ne le fait)
Cap pendant trajet  →  gyroscope         (corrige la dérive latérale)
```

C'est le principe de la **fusion de capteurs** : chacun compense la
faiblesse des autres.

---

## Ce qu'il faut retenir

**Chaque capteur mesure une grandeur physique précise**, et rien
d'autre. Un gyroscope ne mesure pas un angle mais une vitesse de
rotation. Un encodeur ne mesure pas une distance mais des tours de roue.
Confondre les deux mène à des erreurs de conception.

**Toute conversion repose sur une formule qu'il faut comprendre.** Le
facteur 256 du little-endian, le diviseur 131 du gyroscope, le facteur 2
des fronts d'encodeur — chacun a une raison, et chacun a causé un bug
quand il a été mal appliqué.

**Chaque capteur a un domaine de validité.** Hors de ce domaine, il ne
renvoie pas une erreur : il renvoie une valeur fausse. D'où les filtres
sur l'amplitude, la portée minimale, le débounce.

Le fichier suivant, `cours_02_drivers_esp32.md`, reprend le code de
chaque driver et l'explique ligne par ligne.
