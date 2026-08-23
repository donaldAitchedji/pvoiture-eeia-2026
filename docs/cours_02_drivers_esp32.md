# Cours 02 — Les drivers ESP32

## Le code expliqué, module par module

Le fichier précédent traitait de la physique des capteurs. Celui-ci
traite du **code** qui les pilote : comment il est organisé, quelles
conventions il suit, et pourquoi chaque décision a été prise.

Sept modules, dans l'ordre où ils se sont construits.

---

## Table des matières

1. [Conventions communes](#1-conventions-communes)
2. [motors.py — les quatre moteurs](#2-motorspy--les-quatre-moteurs)
3. [tf_luna.py — le LIDAR](#3-tf_lunapy--le-lidar)
4. [mpu6050.py — la centrale inertielle](#4-mpu6050py--la-centrale-inertielle)
5. [encodeur.py — les compteurs de roue](#5-encodeurpy--les-compteurs-de-roue)
6. [servo.py — le servo de scan](#6-servopy--le-servo-de-scan)
7. [arm.py — le bras robotique](#7-armpy--le-bras-robotique)
8. [deplacement.py — la couche haute](#8-deplacementpy--la-couche-haute)
9. [La hiérarchie des dépendances](#9-la-hiérarchie-des-dépendances)

---

## 1. Conventions communes

Avant d'entrer dans les modules, cinq conventions qui s'appliquent
partout. Les reconnaître permet de lire n'importe quel driver sans
hésiter.

### 1.1 Le préfixe underscore

```python
def _verifier_checksum(trame):     # interne au module
def lire_distance():               # destinée à l'extérieur
```

En Python, un nom commençant par `_` signale : « ceci est un détail
d'implémentation, ne l'appelez pas depuis l'extérieur ». Ce n'est pas
imposé par le langage — techniquement rien n'empêche d'appeler
`_verifier_checksum()` depuis un autre fichier — mais c'est une
convention respectée par tous les développeurs Python.

L'intérêt pratique est de pouvoir modifier librement les fonctions
internes sans casser le code qui utilise le module. Seules les fonctions
publiques constituent un engagement.

### 1.2 Les constantes en majuscules

```python
BAUDRATE      = 115200
AMPLITUDE_MIN = 100
DEBOUNCE_MS   = 2
```

Toute valeur numérique qui a un sens est nommée et placée en tête de
fichier. Le principe est simple : **aucun nombre magique dans le corps du
code**.

Comparez ces deux versions :

```python
if amplitude < 100:              # 100, pourquoi ?
if amplitude < AMPLITUDE_MIN:    # clair, et modifiable en un endroit
```

Le second permet de changer le seuil sans chercher dans tout le fichier,
et documente l'intention.

### 1.3 Le choix entre module et classe

Deux styles cohabitent dans le projet, et ce n'est pas une incohérence.

```python
# motors.py, tf_luna.py, servo.py, encodeur.py, arm.py
# → fonctions au niveau du module

from drivers.motors import avancer
avancer()
```

```python
# mpu6050.py
# → une classe

from drivers.mpu6050 import MPU6050
mpu = MPU6050()
mpu.calibrer()
```

La règle appliquée : **une classe quand il pourrait y avoir plusieurs
instances, des fonctions de module quand le matériel est unique**.

Il n'y a qu'un seul ensemble de moteurs, un seul TF-Luna, un seul servo
de scan. Créer une classe pour eux ajouterait une cérémonie inutile —
il faudrait instancier, passer l'objet partout.

Le MPU6050 est en classe parce qu'un robot pourrait en porter deux, et
parce qu'il maintient un état interne riche : l'angle intégré, le biais
de calibration, le dernier horodatage. Une classe encapsule cela
proprement.

### 1.4 Le mot-clé global

```python
_compteur_arriere = 0

def _callback_arriere(pin):
    global _compteur_arriere
    _compteur_arriere += 1
```

En Python, assigner une variable dans une fonction en crée une **locale**
par défaut. Sans `global`, la ligne `_compteur_arriere += 1` échouerait
avec `UnboundLocalError` : Python considérerait qu'il s'agit d'une
nouvelle variable locale, et tenterait de lire sa valeur avant de
l'affecter.

Le mot-clé `global` indique explicitement qu'on veut modifier la variable
du module.

Note : la **lecture** seule ne nécessite pas `global`.

```python
def lire_impulsions():
    return {'arriere': _compteur_arriere}    # lecture, pas de global
```

### 1.5 ticks_ms et ticks_diff

```python
from time import ticks_ms, ticks_diff

debut = ticks_ms()
# ...
ecoule = ticks_diff(ticks_ms(), debut)
```

Pourquoi ne pas simplement soustraire ? Parce que `ticks_ms()` en
MicroPython **repasse à zéro** périodiquement — le compteur est sur un
nombre limité de bits.

```
        ticks_ms croît : ... 1073741822, 1073741823, 0, 1, 2 ...
                                                    ↑ débordement

        debut  = 1073741820
        fin    = 5
        fin - debut = -1073741815     ← résultat absurde
        ticks_diff(fin, debut) = 185  ← correct
```

`ticks_diff()` gère ce débordement. C'est une fonction dont on n'a besoin
qu'une fois toutes les quelques semaines de fonctionnement continu, mais
qui évite un bug impossible à reproduire quand il survient.

---

## 2. motors.py — les quatre moteurs

Le driver le plus simple, et celui qui pose la convention pour tous les
autres.

### 2.1 L'initialisation

```python
from machine import Pin, PWM

avantDroitAVD = PWM(Pin(27), freq=1000)
avantDroitARR = PWM(Pin(23), freq=1000)
# ... six autres
```

Chaque broche est immédiatement configurée en PWM à 1000 Hz. Ce choix de
fréquence mérite une explication.

```
Fréquence trop basse (< 100 Hz)   → le moteur vibre de façon audible
Fréquence trop haute (> 20 kHz)   → pertes de commutation dans le L293D
1000 Hz                            → compromis silencieux et efficace
```

Ce n'est pas la même fréquence que les servos, qui exigent 50 Hz par
spécification. Une confusion entre les deux produit un servo qui tremble
ou refuse de bouger.

### 2.2 Les deux fonctions internes

```python
def _moteur_droit(vitesse_avd, vitesse_arr):
    avantDroitAVD.duty(vitesse_avd)
    avantDroitARR.duty(vitesse_arr)
    arriereDroitAVD.duty(vitesse_avd)
    arriereDroitARR.duty(vitesse_arr)
```

Ces fonctions regroupent les deux moteurs d'un côté. Elles évitent de
répéter quatre appels `duty()` dans chaque fonction publique, et elles
garantissent que les deux moteurs d'un côté reçoivent **toujours** la
même consigne.

Chacune prend **deux arguments** : la vitesse en marche avant et la
vitesse en marche arrière. C'est ce qui permet à une seule fonction de
gérer les deux sens.

```python
_moteur_droit(700, 0)      # avance à 700
_moteur_droit(0, 700)      # recule à 700
_moteur_droit(0, 0)        # arrêt
```

Cette signature à deux arguments a causé une erreur pendant le
développement : `deplacement.py` appelait `_moteur_droit(vitesse)` avec
un seul argument, d'où le `TypeError: function takes 2 positional
arguments but 1 were given`.

### 2.3 Les fonctions publiques

```python
def avancer(vitesse=VITESSE_NORMAL):
    _moteur_droit(vitesse, VITESSE_ARRET)
    _moteur_gauche(vitesse, VITESSE_ARRET)

def tourner_droite(vitesse=VITESSE_NORMAL):
    _moteur_droit(VITESSE_ARRET, vitesse)     # droite en arrière
    _moteur_gauche(vitesse, VITESSE_ARRET)    # gauche en avant
```

L'argument par défaut `vitesse=VITESSE_NORMAL` permet d'écrire
`avancer()` sans paramètre dans le cas courant, tout en gardant la
possibilité d'imposer une vitesse.

Pour les rotations, la vitesse par défaut est volontairement basse dans
`deplacement.py` :

```python
_tourner_droite_moteurs(vitesse=VITESSE_LENTE)     # 300 au lieu de 700
```

Plus lent signifie moins d'inertie, donc un arrêt plus proche de l'angle
visé.

### 2.4 Les deux fonctions ajoutées ensuite

```python
def vitesse_droite(avd, arr):
    _moteur_droit(avd, arr)

def vitesse_gauche(avd, arr):
    _moteur_gauche(avd, arr)
```

Ces deux fonctions ont été ajoutées quand `deplacement.py` a eu besoin de
piloter les côtés séparément pour la correction de trajectoire. Elles ne
font qu'appeler les fonctions internes.

Pourquoi ne pas importer directement `_moteur_droit` ? Parce qu'importer
une fonction préfixée d'un underscore depuis un autre module contredit la
convention. Ces deux fonctions publiques rendent l'intention explicite :
« oui, cet accès bas niveau est prévu ».

---

## 3. tf_luna.py — le LIDAR

### 3.1 La synchronisation sur l'en-tête

C'est le point délicat du module. Le capteur émet en continu, donc quand
on commence à lire, on tombe **au milieu** d'une trame.

```
Flux réel     : ...59 59 2C 01 D0 07 A0 09 5B 59 59 2D 01...
On commence ici :            ↑
                     milieu d'une trame — les octets ne veulent rien dire
```

La solution est de chercher le double `0x59` qui marque le début :

```python
def _lire_trame():
    debut = ticks_ms()
    while ticks_diff(ticks_ms(), debut) < TIMEOUT_MS:
        octet = _uart.read(1)
        if octet and octet[0] == HEADER:
            octet2 = _uart.read(1)
            if octet2 and octet2[0] == HEADER:
                reste = _uart.read(7)
                if reste and len(reste) == 7:
                    trame = bytes([HEADER, HEADER]) + reste
                    if _verifier_checksum(trame):
                        return trame
    return None
```

La logique se lit ainsi : lire un octet, s'il vaut `0x59` lire le
suivant, s'il vaut aussi `0x59` alors on est synchronisé et on lit les
sept octets restants.

**Pourquoi deux octets d'en-tête et non un seul ?** Parce que `0x59` peut
apparaître par hasard dans les données. La probabilité que deux `0x59`
consécutifs apparaissent par hasard est bien plus faible. Et le checksum
apporte une troisième vérification.

### 3.2 Le timeout

```python
TIMEOUT_MS = 100

debut = ticks_ms()
while ticks_diff(ticks_ms(), debut) < TIMEOUT_MS:
    ...
return None
```

La première version utilisait `while True:`. Si le capteur était
débranché ou muet, la fonction bouclait indéfiniment et **tout le robot
se figeait** — plus de réponse aux commandes du Pi, plus rien.

Le timeout garantit qu'on rend le contrôle au bout de 100 ms, avec un
`None` qui signale l'échec. L'appelant décide alors quoi faire.

C'est une règle générale en embarqué : **toute attente doit avoir une
issue**. Une boucle qui peut ne jamais se terminer est un bug en
puissance.

### 3.3 La chaîne de validation

Une mesure traverse trois filtres avant d'être acceptée :

```
1. Synchronisation sur 0x59 0x59        → la trame est bien alignée
2. Vérification du checksum             → aucun octet corrompu
3. Contrôle de l'amplitude              → le signal est fiable
```

Le troisième est appliqué dans les fonctions publiques :

```python
def lire_distance():
    trame = _lire_trame()
    if trame:
        amplitude = trame[4] + trame[5] * 256
        if not _amplitude_valide(amplitude):
            return -1
        return trame[2] + trame[3] * 256
    return -1
```

### 3.4 Le choix de −1 comme valeur d'échec

```python
return -1        # échec
return 120       # succès, 120 cm
```

Pourquoi pas `None` ? Parce que `-1` reste un nombre. Une distance ne
peut jamais être négative, donc `-1` est sans ambiguïté, et l'appelant
peut écrire un test simple sans risquer une erreur de type :

```python
d = lire_distance()
if d != -1:
    traiter(d)
```

Avec `None`, un oubli de test produirait un `TypeError` au moment du
calcul. Avec `-1`, l'erreur serait silencieuse mais le code plus
tolérant. C'est un compromis assumé, et la convention est appliquée
uniformément dans le module.

`lire_mesure_complete()` retourne en revanche `None`, car elle renvoie un
dictionnaire et non un nombre.

### 3.5 Les trois fonctions publiques

```python
lire_distance()          # 1 mesure,  ~10 ms  → navigation temps réel
lire_distance_stable()   # 5 mesures, ~50 ms  → cartographie
lire_mesure_complete()   # 1 mesure + amplitude + température → diagnostic
```

Cette séparation est délibérée. Elle laisse l'appelant choisir son
compromis entre vitesse et précision, au lieu de lui imposer un
comportement unique.

---

## 4. mpu6050.py — la centrale inertielle

### 4.1 Pourquoi ce driver a été réécrit

Un driver existant était disponible. Nous l'avons lu, puis écarté, pour
quatre raisons précises.

Ses broches I2C étaient **codées en dur** sur GPIO 21 et 22, or les
nôtres sont sur 14 et 17.

Il n'intégrait **pas** le gyroscope en angle. Sa méthode `read_angle()`
utilisait l'accéléromètre pour donner l'inclinaison — le tangage et le
roulis — alors que nous avons besoin du **lacet**, la rotation
horizontale, que seul le gyroscope peut fournir.

Il ne proposait aucune **calibration** du biais.

Et il contenait un `sleep_ms(10)` dans sa boucle de lecture, ce qui
aurait ralenti nos boucles de contrôle moteur.

Nous en avons conservé la partie solide — adresses de registres, facteurs
d'échelle, conversion en entier signé — et ajouté ce qui manquait. C'est
une démarche saine : lire l'existant, en garder ce qui est bon, écrire ce
qui manque.

### 4.2 La vérification au démarrage

```python
appareils = self._i2c.scan()
if ADRESSE_MPU6050 not in appareils:
    raise Exception(
        "MPU6050 non détecté sur le bus I2C (adresse 0x{:02X}). "
        "Vérifier le câblage SDA=GPIO{}, SCL=GPIO{}."
        .format(ADRESSE_MPU6050, PIN_SDA, PIN_SCL)
    )
```

`i2c.scan()` interroge toutes les adresses du bus et retourne celles qui
répondent. Si `0x68` n'y figure pas, le capteur est absent ou mal câblé.

Lever une exception **immédiatement**, avec un message qui rappelle les
broches attendues, est bien plus utile que de laisser le programme
continuer et produire des lectures à zéro. C'est une application du
principe « échouer bruyamment ».

### 4.3 Le réveil du capteur

```python
self._i2c.writeto_mem(ADRESSE_MPU6050, _REG_PWR_MGMT_1, bytes([0x00]))
sleep_ms(50)
```

Le MPU6050 démarre en **mode veille** pour économiser l'énergie. Écrire
`0x00` dans le registre `PWR_MGMT_1` l'active. Le `sleep_ms(50)` laisse
au capteur le temps de stabiliser ses oscillateurs internes ; lire
immédiatement donnerait des valeurs erratiques.

### 4.4 La lecture avec réessais

```python
def _lire_registres(self, registre):
    for essai in range(_NB_ESSAIS_MAX):
        try:
            donnees = self._i2c.readfrom_mem(ADRESSE_MPU6050, registre, 6)
            return {
                'x': _entier_signe(donnees[0:2]),
                'y': _entier_signe(donnees[2:4]),
                'z': _entier_signe(donnees[4:6]),
            }
        except Exception:
            if essai == _NB_ESSAIS_MAX - 1:
                return {'x': 0, 'y': 0, 'z': 0}
    return {'x': 0, 'y': 0, 'z': 0}
```

Deux points ici.

**Six octets d'un coup.** Les trois axes occupent des registres
consécutifs. Une seule lecture de six octets est bien plus rapide que
trois lectures de deux octets, et surtout elle garantit que les trois
valeurs proviennent du **même instant** — sinon le robot pourrait bouger
entre la lecture de X et celle de Z.

**Trois tentatives.** Le bus I2C est sensible aux parasites,
particulièrement à côté de moteurs. Un échec isolé est fréquent ;
réessayer résout la plupart des cas. Après trois échecs, on retourne des
zéros plutôt que de lever une exception — dans une boucle de contrôle
moteur, un zéro passager est moins grave qu'un arrêt brutal.

### 4.5 Les dictionnaires de diviseurs

```python
_GYR_DIVISEURS = {
    _GYR_RNG_250DEG  : 131.0,
    _GYR_RNG_500DEG  : 65.5,
    _GYR_RNG_1000DEG : 32.8,
    _GYR_RNG_2000DEG : 16.4,
}

diviseur = _GYR_DIVISEURS.get(self._plage_gyr, 131.0)
```

Un dictionnaire remplace une cascade de `if / elif`. C'est plus court,
plus lisible, et le `.get()` avec valeur par défaut évite un plantage si
le registre contient une valeur inattendue.

### 4.6 L'intégration et son horodatage

```python
def mettre_a_jour_angle_z(self):
    maintenant = ticks_ms()
    dt = ticks_diff(maintenant, self._dernier_ticks) / 1000.0
    self._dernier_ticks = maintenant

    gyro = self.lire_gyroscope()
    self._angle_z += gyro['z'] * dt
    return self._angle_z
```

Le point subtil est que `dt` est **mesuré**, pas supposé. On pourrait
écrire `dt = 0.01` en admettant que la fonction est appelée toutes les
10 ms — mais si une itération prend 15 ms parce que le bus I2C a réessayé,
l'angle serait sous-estimé de 50 %.

En mesurant l'intervalle réel, l'intégration reste correcte même quand la
boucle ralentit.

### 4.7 Réinitialiser avant chaque rotation

```python
def reinitialiser_angle_z(self):
    self._angle_z = 0.0
    self._dernier_ticks = ticks_ms()
```

Cette fonction remet **deux** choses à zéro : l'angle cumulé, et
l'horodatage de référence.

Oublier le second créerait un bug vicieux. Si la dernière mise à jour
datait de dix secondes, le premier `dt` calculé après réinitialisation
vaudrait 10 secondes, et l'angle sauterait d'un coup de plusieurs
centaines de degrés.

Son usage est systématique :

```python
mpu.reinitialiser_angle_z()          # obligatoire
tourner_droite(vitesse=300)
while abs(mpu.mettre_a_jour_angle_z()) < 90:
    sleep_ms(10)
arreter()
```

---

## 5. encodeur.py — les compteurs de roue

### 5.1 Le calcul automatique de la constante

```python
DIAMETRE_ROUE_MM = 65
NB_TROUS_DISQUE  = 20

CIRCONFERENCE_MM          = math.pi * DIAMETRE_ROUE_MM
IMPULSIONS_PAR_TOUR       = NB_TROUS_DISQUE * 2
DISTANCE_PAR_IMPULSION_CM = (CIRCONFERENCE_MM / IMPULSIONS_PAR_TOUR) / 10
```

La constante finale n'est pas écrite en dur mais **calculée** à partir de
grandeurs physiques mesurables. Changer de roues ou de disque ne demande
qu'une modification, et le reste suit.

C'est aussi une forme de documentation : la formule montre d'où vient le
0,5105 cm.

### 5.2 Les broches en entrée seule

```python
PIN_ENCODEUR_AVANT   = 34
PIN_ENCODEUR_ARRIERE = 35

_pin_avant = Pin(PIN_ENCODEUR_AVANT, Pin.IN)
```

GPIO 34 et 35 sont **input only** sur l'ESP32 — physiquement incapables
de produire une sortie. C'est habituellement une contrainte, ici c'est un
avantage : ces broches sont inutilisables pour un moteur ou un servo,
mais parfaites pour un capteur qu'on ne fait que lire.

Cela libère les broches bidirectionnelles pour les usages qui en ont
besoin.

### 5.3 L'enregistrement de l'interruption

```python
_pin_arriere.irq(
    trigger = Pin.IRQ_RISING,
    handler = _callback_arriere
)
```

`irq` signifie *interrupt request*. On dit au matériel : « surveille cette
broche, et appelle `_callback_arriere` dès qu'elle passe de 0 à 1 ».

`IRQ_RISING` déclenche sur front montant seulement. On peut combiner avec
`IRQ_FALLING` par un OU binaire :

```python
trigger = Pin.IRQ_RISING | Pin.IRQ_FALLING
```

C'est ce que nous avons essayé pendant le débogage. La conclusion a été
que le capteur MH Sensor **produit déjà deux transitions par trou**, d'où
le facteur 2 dans `IMPULSIONS_PAR_TOUR`, et qu'ajouter `IRQ_FALLING`
doublait encore le comptage.

### 5.4 Ce qu'une interruption doit contenir

```python
def _callback_arriere(pin):
    global _compteur_arriere, _dernier_ticks_arriere
    maintenant = ticks_ms()
    if ticks_diff(maintenant, _dernier_ticks_arriere) > DEBOUNCE_MS:
        _compteur_arriere += 1
        _dernier_ticks_arriere = maintenant
```

Quatre lignes. C'est délibéré.

Pendant l'exécution d'une interruption, **le programme principal est
suspendu**. Une interruption longue retarderait tout le reste, et une
seconde interruption survenant pendant la première serait perdue.

Ce qu'il ne faut jamais faire dans une interruption : un `print()`, une
allocation mémoire, une communication I2C ou UART, un `sleep()`. Toutes
ces opérations sont trop lentes ou peuvent échouer.

La règle : **compter, horodater, sortir**. Tout le calcul se fait
ailleurs.

### 5.5 Le mode configurable

```python
MODE_CAPTEURS = 1

def lire_distance_moyenne():
    if MODE_CAPTEURS == 1:
        return _compteur_arriere * DISTANCE_PAR_IMPULSION_CM
    else:
        return (_compteur_avant + _compteur_arriere) / 2 \
               * DISTANCE_PAR_IMPULSION_CM
```

Le mode 1 n'utilise que le capteur arrière. Le mode 2 fait la moyenne.

Ce paramètre existe parce que nos mesures ont révélé une incohérence
entre les deux capteurs — jusqu'à 44 impulsions d'écart sur 30 cm, alors
que le robot ne déviait pas visiblement. Plutôt que de forcer un choix,
le driver permet de basculer selon ce qui fonctionne.

Le nom de la fonction, `lire_distance_moyenne`, est devenu un peu
trompeur en mode 1 puisqu'aucune moyenne n'est faite. Nous l'avons
conservé pour ne pas casser le code appelant — un compromis courant
quand une interface est déjà utilisée ailleurs.

### 5.6 Le diagnostic de panne

```python
def capteurs_ok():
    avant_ok   = _compteur_avant   > 0
    arriere_ok = _compteur_arriere > 0

    if MODE_CAPTEURS == 1:
        ok = arriere_ok
    else:
        ok = avant_ok and arriere_ok

    return {'avant': avant_ok, 'arriere': arriere_ok, 'ok': ok}
```

Cette fonction sert à détecter un capteur débranché. Elle est appelée
depuis `deplacement.py` après 300 ms de mouvement :

```python
_avancer_moteurs()
sleep_ms(DELAI_VERIF_CAPTEURS_MS)
etat = capteurs_ok()
if not etat['ok']:
    _arreter_moteurs()
    print("[DEPLACEMENT] Erreur capteur(s)")
    return
```

Sans cette vérification, un capteur en panne produirait une boucle
infinie : la distance mesurée resterait à zéro, la condition
`< distance_cm` serait toujours vraie, et le robot avancerait jusqu'au
mur.

Le délai de 300 ms correspond à environ six impulsions à vitesse
normale — assez pour être sûr, assez court pour limiter le trajet en
aveugle.

---

## 6. servo.py — le servo de scan

### 6.1 La conversion angle vers duty

```python
def _angle_vers_duty(angle):
    angle = max(ANGLE_MIN, min(ANGLE_MAX, angle))
    return int((angle / ANGLE_MAX) * (DUTY_MAX - DUTY_MIN) + DUTY_MIN)
```

La première ligne est un **clamp** — elle contraint la valeur dans un
intervalle. L'idiome `max(min_, min(max_, valeur))` mérite d'être connu :

```python
max(0, min(180, 200))    # min(180, 200)=180, puis max(0, 180)=180
max(0, min(180, -30))    # min(180, -30)=-30, puis max(0, -30)=0
max(0, min(180, 90))     # inchangé → 90
```

Deux appels imbriqués remplacent un `if / elif / else`.

### 6.2 L'état mémorisé

```python
_angle_actuel = 0

def aller_a(angle):
    global _angle_actuel
    angle = max(ANGLE_MIN, min(ANGLE_MAX, angle))
    _pwm.duty(_angle_vers_duty(angle))
    _angle_actuel = angle
```

Le driver mémorise la position, parce que **le servo ne peut pas être
interrogé**. Son potentiomètre interne est invisible du
microcontrôleur — on ordonne sans jamais pouvoir vérifier.

Cette variable est donc la seule source d'information sur la position, et
elle repose sur une hypothèse : le servo a bien exécuté l'ordre. Si un
obstacle l'a bloqué, le driver l'ignore.

### 6.3 Le motif du callback

C'est la décision de conception la plus intéressante du module.

```python
def scanner(callback, pas=1):
    reinitialiser()
    while _angle_actuel < ANGLE_MAX:
        callback(_angle_actuel)
        sleep_ms(DELAI_PAS_MS)
        pas_suivant(pas)
    callback(_angle_actuel)
    aller_a(90)
    sleep_ms(300)
```

`scanner()` reçoit une **fonction** en argument, et l'appelle à chaque
pas. Elle ne sait absolument pas ce que cette fonction fait.

Côté appelant :

```python
def _callback_scan(angle):
    distance = lire_distance_stable()
    if distance != -1:
        _envoyer("SCAN:{},{}".format(angle, distance))

scanner(_callback_scan)
```

L'intérêt est le **découplage**. `servo.py` ne mentionne ni le TF-Luna,
ni le protocole de communication. On pourrait changer de capteur, écrire
dans un fichier au lieu d'envoyer au Pi, ou simplement afficher les
valeurs — sans modifier une ligne du driver servo.

C'est un motif courant en programmation, parfois appelé *inversion de
contrôle* : au lieu que le module appelle ce dont il a besoin, il reçoit
ce qu'il doit appeler.

### 6.4 Le retour au centre

```python
    callback(_angle_actuel)      # dernier point à 180°
    aller_a(90)                  # retour au centre
    sleep_ms(300)
```

Ces deux lignes ont été ajoutées après coup. Un servo laissé à 180° après
un scan pointe le TF-Luna sur le côté, ce qui gêne la détection
d'obstacle frontal pendant les déplacements. Le ramener au centre le
laisse dans une position neutre et utile.

### 6.5 Le délai entre pas

```python
DELAI_PAS_MS = 150
```

La première valeur était 20 ms. Le servo ne suivait pas : il faisait deux
mouvements puis s'arrêtait, car la consigne changeait avant qu'il n'ait
atteint la position précédente.

Le SG90 met environ 100 à 150 ms pour un petit déplacement sous charge.
La valeur de 150 ms est empirique — trouvée par essais successifs, pas
calculée.

C'est un point à retenir : **certaines constantes ne se déduisent pas,
elles se mesurent**. Le datasheet donne une vitesse à vide, mais le
TF-Luna monté dessus ajoute de la masse et de l'inertie.

---

## 7. arm.py — le bras robotique

Le driver le plus riche, car il gère trois servos, un état persistant, et
deux publics différents.

### 7.1 Deux niveaux d'interface

```python
# Niveau bas — pour le modèle par renforcement
bouger_base(angle)
bouger_bras(angle)
bouger_pince(angle)

# Niveau métier — pour le déroulement de la mission
position_repos()
position_saisie()
fermer_pince()
deposer()
```

Cette double interface répond à un besoin réel du projet. Le collègue qui
développe le modèle par renforcement a besoin d'envoyer des **angles
arbitraires** — c'est le modèle qui décide. Le déroulement de la mission,
lui, a besoin de séquences nommées et fiables.

Les fonctions métier sont construites sur les fonctions de bas niveau :

```python
def position_repos():
    bouger_pince(180)      # fermer d'abord — sécurité
    sleep_ms(300)
    bouger_bras(0)         # puis coucher
    sleep_ms(300)
    bouger_base(90)        # puis centrer
    sleep_ms(300)
```

**L'ordre compte.** Fermer la pince avant de bouger le bras évite de
lâcher un objet. Coucher le bras avant de tourner la base évite de heurter
quelque chose avec le bras déployé.

### 7.2 Le clamp plutôt que le refus

```python
if duty_cible < duty_min:
    print("[ARM] Avertissement servo {} : duty {} inférieur au min ({})"
          " — min appliqué".format(nom, duty_cible, duty_min))
    duty_cible = duty_min
```

Le comportement a changé pendant le développement. La première version
**refusait** la commande hors bornes. La version actuelle applique la
borne et avertit.

La raison est le modèle par renforcement. Pendant son apprentissage, il
explore et propose des valeurs aberrantes. S'il reçoit un refus, il ne
reçoit aucun retour — comme si l'action n'avait pas eu lieu. En appliquant
la borne, il obtient un état résultant qu'il peut apprendre.

Le compromis est que l'appelant n'est pas informé programmatiquement que
sa valeur a été corrigée : seul un message s'affiche.

### 7.3 Le mouvement progressif

```python
if duty_depart < duty_cible:
    for duty in range(duty_depart, duty_cible + 1):
        pwm.duty(duty)
        sleep_ms(DELAI_PAS_MS)
elif duty_depart > duty_cible:
    for duty in range(duty_depart, duty_cible - 1, -1):
        pwm.duty(duty)
        sleep_ms(DELAI_PAS_MS)
```

Deux boucles selon le sens. Le `range` décroissant utilise un pas de −1 et
une borne décalée de −1, car `range` exclut toujours sa borne
supérieure :

```python
range(10, 5, -1)    # → 10, 9, 8, 7, 6      (5 exclu)
range(10, 4, -1)    # → 10, 9, 8, 7, 6, 5   (correct pour atteindre 5)
```

Si les deux valeurs sont égales, aucune boucle ne s'exécute — pas de
mouvement, ce qui est le comportement voulu.

### 7.4 Un effet de bord du mouvement progressif

Cette boucle a provoqué un problème inattendu : pendant son exécution,
l'ESP32 ne répondait plus, et Thonny perdait la connexion.

```
Un parcours de 100 niveaux × 10 ms = 1 seconde de boucle bloquante
→ l'ESP32 ne répond pas aux sollicitations de Thonny
→ Thonny conclut à une déconnexion
```

Le contournement pendant le développement a été de placer les tests dans
`main.py` et de laisser l'ESP32 tourner seul, sans Thonny connecté. En
usage normal, avec le Pi comme interlocuteur, ce n'est pas un problème :
le Pi attend patiemment le `OK`.

### 7.5 La persistance des états

C'est la partie la plus subtile du module, et elle répond à un bug réel.

```
Le bras est physiquement à 180°
On redémarre l'ESP32
Le driver initialise etat_bras['actuel'] = 0
On demande bouger_bras(0)
→ duty_depart == duty_cible → aucun mouvement
→ le bras reste à 180°, le driver croit qu'il est à 0°
```

Toute la suite est faussée. La solution est de sauvegarder la position
dans un fichier JSON après chaque mouvement, et de la relire au
démarrage.

```python
def _sauvegarder_etats():
    donnees = {
        'base'  : etat_base['actuel'],
        'bras'  : etat_bras['actuel'],
        'pince' : etat_pince['actuel'],
    }
    with open(FICHIER_ETATS, 'w') as f:
        json.dump(donnees, f)
```

Au chargement :

```python
def _charger_etats():
    try:
        with open(FICHIER_ETATS, 'r') as f:
            donnees = json.load(f)
        etat_base['precedent'] = donnees['base']
        etat_base['actuel']    = donnees['base']
        # ... idem bras et pince
    except:
        print("[ARM] Fichier états absent — recalibration en cours...")
        _recalibrer()
```

Le `except` large est volontaire ici : fichier absent, fichier corrompu,
clé manquante — dans tous les cas la réponse est la même, recalibrer.

### 7.6 La recalibration

```python
def _recalibrer():
    # Fermer la pince — parcours complet, position finale certaine
    for duty in range(DUTY_MIN_PINCE, DUTY_MAX_PINCE + 1):
        _pwm_pince.duty(duty)
        sleep_ms(DELAI_PAS_MS)
    # ... idem bras et base
```

L'astuce est de parcourir **toute la plage** jusqu'à la butée. Peu
importe la position de départ inconnue : à la fin du parcours, le servo
est nécessairement à la borne. On connaît donc sa position avec
certitude, et on peut initialiser l'état.

L'ordre suit la même logique de sécurité que `position_repos()` : pince
fermée d'abord, puis bras couché, puis base centrée.

### 7.7 Les dictionnaires d'état exposés

```python
etat_base = {
    'precedent' : ANGLE_DEPART_BASE,
    'actuel'    : ANGLE_DEPART_BASE,
    'cible'     : ANGLE_DEPART_BASE,
}
```

Ces trois dictionnaires sont **publics** — sans underscore — parce que le
modèle par renforcement en a besoin :

```python
from drivers.arm import etat_bras

print(etat_bras['actuel'])       # où suis-je ?
print(etat_bras['precedent'])    # d'où viens-je ?
print(etat_bras['cible'])        # où vais-je ?
```

Un agent par renforcement a besoin d'observer l'état pour choisir son
action. Exposer ces dictionnaires évite de multiplier les fonctions
d'accès.

Les valeurs sont en **degrés** et non en duty, sur demande explicite —
c'est plus lisible pour le développeur du modèle, qui n'a pas à connaître
les particularités de calibration.

---

## 8. deplacement.py — la couche haute

Ce module ne pilote aucun matériel directement. Il **combine** trois
drivers pour offrir des fonctions utiles.

```
deplacement.py
    ├── motors.py    → fait tourner les roues
    ├── encodeur.py  → mesure la distance parcourue
    └── mpu6050.py   → mesure le cap et les rotations
```

### 8.1 Les imports renommés

```python
from drivers.motors import (
    avancer        as _avancer_moteurs,
    reculer        as _reculer_moteurs,
    tourner_droite as _tourner_droite_moteurs,
    ...
)
```

Le renommage résout un conflit de noms. `deplacement.py` définit sa
propre fonction `avancer(distance_cm)`, différente de
`motors.avancer(vitesse)`.

Sans le renommage, la seconde définition écraserait la première et le
comportement serait imprévisible. Le suffixe `_moteurs` et le préfixe `_`
signalent clairement qu'il s'agit de la version bas niveau.

### 8.2 La séquence d'un déplacement

```python
def avancer(distance_cm):
    print("[DEPLACEMENT] Avancer {}cm".format(distance_cm))

    _reinit_encodeur()                    # 1. remettre les compteurs à zéro
    _mpu.reinitialiser_angle_z()          # 2. fixer le cap de référence

    _avancer_moteurs()                    # 3. démarrer

    sleep_ms(DELAI_VERIF_CAPTEURS_MS)     # 4. attendre 300 ms
    etat = capteurs_ok()                  # 5. vérifier les encodeurs
    if not etat['ok']:
        _arreter_moteurs()
        return

    while lire_distance_moyenne() < distance_cm:   # 6. boucler
        _appliquer_correction(sens=1)
        sleep_ms(10)

    _arreter_moteurs()                    # 7. arrêter — hors de la boucle
```

L'ordre est important et chaque étape a une raison.

La **réinitialisation de l'angle** fixe le cap actuel comme référence
zéro. La correction visera à maintenir cet angle, quel qu'il soit — on
n'a pas besoin de connaître l'orientation absolue du robot.

Le **démarrage avant la boucle** corrige un bug de la première version,
où `_avancer_moteurs()` était appelé **dans** la boucle. Les moteurs
étaient alors relancés à chaque itération, y compris après l'expiration
de la condition, et le robot avançait indéfiniment.

L'**arrêt hors de la boucle** garantit qu'il a lieu exactement une fois,
quelle que soit la façon dont la boucle se termine.

### 8.3 Le correcteur proportionnel

```python
Kp = 5
SEUIL_CORRECTION = 1

def _appliquer_correction(sens):
    deviation = _mpu.mettre_a_jour_angle_z()

    if abs(deviation) > SEUIL_CORRECTION:
        correction = int(deviation * Kp)
        correction = max(-200, min(200, correction))

        v_droite = max(0, min(1023, VITESSE_NORMAL - correction))
        v_gauche = max(0, min(1023, VITESSE_NORMAL + correction))

        if sens == 1:
            _vitesse_droite(v_droite, 0)
            _vitesse_gauche(v_gauche, 0)
        else:
            _vitesse_droite(0, v_droite)
            _vitesse_gauche(0, v_gauche)
    else:
        if sens == 1:
            _avancer_moteurs()
        else:
            _reculer_moteurs()
```

La formule est **correction = déviation × Kp**. C'est un correcteur
proportionnel, la forme la plus simple d'asservissement.

```
Déviation de 2°  → correction de 10 PWM   (ajustement léger)
Déviation de 10° → correction de 50 PWM   (ajustement franc)
```

La première version utilisait un gain **fixe** :

```python
if deviation > seuil:
    _moteur_droit(VITESSE - 100)      # toujours 100, quelle que soit
    _moteur_gauche(VITESSE + 100)     # l'ampleur de l'écart
```

Ce qui produisait des oscillations : la correction était trop forte pour
un petit écart, le robot sur-corrigeait, déviait de l'autre côté, et
ainsi de suite. Le correcteur proportionnel dose la réponse.

**Le réglage de Kp** suit une règle empirique :

```
Le robot dévie encore  → augmenter Kp  (essayer 8, puis 10)
Le robot oscille       → diminuer Kp   (essayer 3, puis 2)
```

**Le bornage à ±200** évite deux situations extrêmes. Une correction
supérieure à 700 mettrait un côté à zéro, et le robot pivoterait au lieu
d'avancer. Une correction qui pousserait la vitesse au-delà de 1023 serait
invalide.

**Le double bornage** — d'abord la correction, puis les vitesses
résultantes — est une ceinture et des bretelles. Le second suffirait
techniquement, mais expliciter l'intention à chaque étape rend le code
plus facile à modifier sans risque.

### 8.4 La marge d'inertie

```python
MARGE_INERTIE = 3

def tourner_droite(angle):
    _mpu.reinitialiser_angle_z()
    _tourner_droite_moteurs(vitesse=VITESSE_LENTE)

    while True:
        angle_actuel = _mpu.mettre_a_jour_angle_z()
        if abs(angle_actuel) >= angle - MARGE_INERTIE:
            _arreter_moteurs()
            break
        sleep_ms(10)
```

Couper le courant n'arrête pas instantanément un moteur : il continue sur
sa lancée. La marge de 3° compense ce dépassement.

La valeur dépend de la vitesse, du poids et du sol — c'est un paramètre à
ajuster par essais. La vitesse lente (`VITESSE_LENTE = 300`) réduit
l'inertie et donc la marge nécessaire.

Le `abs()` permet à la même condition de fonctionner dans les deux sens :
le gyroscope compte positivement dans un sens et négativement dans
l'autre.

### 8.5 Ce que ce module ne fait plus

La version antérieure contenait tout un système de calibration de
vitesse :

```python
MESURES_CALIBRATION = [5.42, 5.47, 5.70, 5.52, 5.56, 5.30, 5.72]
DISTANCE_CALIBRATION = 100

def _calculer_vitesse_conservative():
    temps_max = max(MESURES_CALIBRATION)
    return DISTANCE_CALIBRATION / temps_max
```

L'idée était de chronométrer un parcours de 100 cm, puis de calculer
`distance = vitesse × temps`. La « vitesse conservative » retenait le
temps le plus long — donc la vitesse la plus faible — pour dépasser
légèrement la cible plutôt que de s'arrêter avant.

Nos sept mesures donnaient de 17,5 à 18,9 cm/s, soit **7 % de
variation**, due aux piles, au sol et au poids.

Les encodeurs ont rendu tout cela inutile. Le code a été supprimé, ce qui
est aussi une décision de conception : **retirer ce qui ne sert plus** vaut
mieux que de le laisser au cas où. Un code mort trompe le lecteur suivant.

---

## 9. La hiérarchie des dépendances

```
                    pi_link.py
                        │
        ┌───────────────┼───────────────┐
        │               │               │
   deplacement.py    arm.py         servo.py
        │                               │
   ┌────┼────┐                     tf_luna.py
   │    │    │                    (via callback)
motors encodeur mpu6050
```

Trois règles se dégagent, et elles valent d'être retenues comme
principes généraux.

**Les flèches ne vont que vers le bas.** `motors.py` ne connaît pas
`deplacement.py`. Un driver de bas niveau ignore qui l'utilise.

**Pas de dépendance horizontale.** `motors.py` et `mpu6050.py` ne se
connaissent pas, bien qu'ils soient tous deux utilisés par
`deplacement.py`. C'est ce dernier qui les combine.

**Chaque niveau est testable seul.** On peut tester `motors.py` sans
encodeur, `mpu6050.py` sans moteurs, `deplacement.py` sans le Pi. C'est
ce qui a permis de valider chaque brique avant de les assembler — et
c'est ce qui a rendu le débogage possible.

Cette dernière propriété n'est pas un hasard : c'est le bénéfice direct
de la première règle. Un module qui ne dépend de rien au-dessus de lui
peut toujours être exercé isolément.

---

## Ce qu'il faut retenir

**Chaque driver ne connaît que son capteur.** La combinaison se fait à
l'étage supérieur. Cette discipline rend chaque brique remplaçable.

**Toute attente a une issue.** Timeout du TF-Luna, vérification des
encodeurs après 300 ms, marge d'inertie sur les rotations — aucune boucle
ne peut tourner indéfiniment.

**Les constantes sont nommées et justifiées.** Certaines se calculent —
la distance par impulsion. D'autres se mesurent — le délai du servo, la
marge d'inertie. Aucune n'est arbitraire.

**Le code retiré compte autant que le code écrit.** La calibration de
vitesse a été supprimée quand les encodeurs l'ont rendue inutile.

Le fichier suivant, `cours_03_communication.md`, traite du protocole entre
le Pi et l'ESP32, et des deux pièges qui nous ont coûté le plus de temps.
