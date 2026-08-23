# Documentation des drivers ESP32
## Projet Robot Voiture EEIA 2026

Ce document est la référence technique complète des drivers MicroPython
développés pour l'ESP32 du robot. Il couvre les principes de fonctionnement,
les formules utilisées, et l'utilisation de chaque fonction.

---

## Table des matières

1. [motors.py — Contrôle des moteurs DC](#1-motorspy)
2. [tf_luna.py — Capteur LIDAR TF-Luna](#2-tf_lunapy)
3. [mpu6050.py — Centrale inertielle MPU6050](#3-mpu6050py)
4. [servo.py — Servo de scan SG90](#4-servopy)
5. [arm.py — Bras robotique](#5-armpy)
6. [encodeur.py — Encodeurs de roues MH Sensor](#6-encodeurpy)
7. [deplacement.py — Fonctions de déplacement](#7-deplacementpy)

---

## 1. motors.py

### Rôle

Contrôle les 4 moteurs DC du robot via les drivers L293D intégrés
sur la carte d'extension. Chaque moteur est commandé par deux pins
GPIO en PWM — une pour le sens avant, une pour le sens arrière.

### Matériel

| Moteur | Pin FWD | Pin BWD |
|---|---|---|
| Avant droit | GPIO 27 | GPIO 23 |
| Arrière droit | GPIO 33 | GPIO 32 |
| Avant gauche | GPIO 18 | GPIO 19 |
| Arrière gauche | GPIO 26 | GPIO 25 |

### Principe du PWM moteur

Le L293D reçoit deux signaux logiques par moteur :

```
FWD=duty, BWD=0    → moteur tourne en avant
FWD=0,    BWD=duty → moteur tourne en arrière
FWD=0,    BWD=0    → moteur arrêté
```

La valeur `duty` (0 à 1023) détermine la vitesse :
```
duty = 0    → 0% de la tension → arrêt
duty = 512  → 50% de la tension → demi-vitesse
duty = 1023 → 100% de la tension → vitesse maximale
```

### Constantes

| Constante | Valeur | Description |
|---|---|---|
| `VITESSE_MAX` | 1023 | Vitesse maximale (100% PWM) |
| `VITESSE_NORMAL` | 700 | Vitesse normale de déplacement |
| `VITESSE_LENTE` | 300 | Vitesse réduite (approche précise) |
| `VITESSE_ARRET` | 0 | Arrêt moteur |

### Fonctions internes

#### `_moteur_droit(vitesse_avd, vitesse_arr)`
Commande simultanément les moteurs avant droit et arrière droit.
- `vitesse_avd` : duty appliqué aux pins FWD
- `vitesse_arr` : duty appliqué aux pins BWD

#### `_moteur_gauche(vitesse_avd, vitesse_arr)`
Commande simultanément les moteurs avant gauche et arrière gauche.

### Fonctions publiques

#### `avancer(vitesse=VITESSE_NORMAL)`
Fait avancer le robot en appliquant le duty sur toutes les pins FWD
et 0 sur toutes les pins BWD.

```python
avancer()           # vitesse normale
avancer(vitesse=300) # vitesse lente
```

#### `reculer(vitesse=VITESSE_NORMAL)`
Fait reculer le robot en appliquant le duty sur toutes les pins BWD
et 0 sur toutes les pins FWD.

```python
reculer()
reculer(vitesse=500)
```

#### `tourner_droite(vitesse=VITESSE_NORMAL)`
Rotation sur place vers la droite :
- Moteurs droits : sens arrière
- Moteurs gauches : sens avant

La rotation sur place (différentielle) est la plus précise pour
travailler avec le MPU6050.

```python
tourner_droite()
tourner_droite(vitesse=300)  # rotation lente et précise
```

#### `tourner_gauche(vitesse=VITESSE_NORMAL)`
Rotation sur place vers la gauche :
- Moteurs droits : sens avant
- Moteurs gauches : sens arrière

```python
tourner_gauche()
```

#### `arreter()`
Arrête tous les moteurs en mettant tous les duty à 0.

```python
arreter()
```

### Exemple d'utilisation

```python
from drivers.motors import avancer, tourner_droite, arreter
import time

avancer()                    # avancer à vitesse normale
time.sleep_ms(2000)          # pendant 2 secondes
tourner_droite(vitesse=300)  # tourner lentement
time.sleep_ms(500)
arreter()
```

---

## 2. tf_luna.py

### Rôle

Lecture du capteur LIDAR 1D TF-Luna via le bus UART1 de l'ESP32.
Le TF-Luna mesure la distance d'un objet par temps de vol (ToF) :
il émet une impulsion laser infrarouge et mesure le temps que met
le signal à revenir après réflexion.

### Matériel et connexion

| Pin TF-Luna | Fonction | Connexion ESP32 |
|---|---|---|
| Pin 1 | +5V | 5V |
| Pin 2 | RXD | GPIO 4 (TX ESP32) |
| Pin 3 | TXD | GPIO 16 (RX ESP32) |
| Pin 4 | GND | GND |
| Pin 5 | Config | 3.3V (active mode UART) |
| Pin 6 | Multiplexing | non connecté |

> **Important :** La pin 5 à 3.3V active le mode UART.
> La pin 5 à GND activerait le mode I2C.

### Protocole UART

**Paramètres :** 115200 bauds, 8N1

Le TF-Luna envoie en continu des trames de **9 octets** à 100Hz :

```
Octet 0 : 0x59        → header 1 (toujours fixe)
Octet 1 : 0x59        → header 2 (toujours fixe)
Octet 2 : Dist_L      → distance octet bas (poids faible)
Octet 3 : Dist_H      → distance octet haut (poids fort)
Octet 4 : Amp_L       → amplitude octet bas
Octet 5 : Amp_H       → amplitude octet haut
Octet 6 : Temp_L      → température octet bas
Octet 7 : Temp_H      → température octet haut
Octet 8 : Check_sum   → somme de contrôle
```

### Formules

#### Calcul de la distance (en cm)

```
distance = Dist_L + Dist_H × 256
```

Le TF-Luna utilise le format **little-endian** : l'octet de poids
faible arrive en premier. On reconstruit la valeur 16 bits en
multipliant l'octet haut par 256 (décalage de 8 bits).

Exemple :
```
Dist_L = 0x2C = 44
Dist_H = 0x01 = 1
distance = 44 + 1 × 256 = 300 cm
```

#### Calcul de l'amplitude

```
amplitude = Amp_L + Amp_H × 256
```

Même principe little-endian que la distance.

#### Calcul de la température (en °C)

```
temperature = (Temp_L + Temp_H × 256) / 100
```

#### Vérification du checksum

```
checksum = (somme des octets 0 à 7) & 0xFF
```

Si `checksum == octet 8` → trame valide.
Le `& 0xFF` garde uniquement les 8 bits de poids faible
(équivalent au modulo 256).

### Filtre d'amplitude

Selon le datasheet TF-Luna, une mesure est fiable uniquement si :
```
100 ≤ amplitude ≤ 65534
```

- `amplitude < 100` → signal trop faible (surface sombre, hors portée)
- `amplitude = 65535` → surexposition (surface trop réfléchissante ou trop proche)

Dans les deux cas, la mesure est rejetée et la fonction retourne `-1` ou `None`.

### Timeout

La boucle de lecture intègre un timeout de `TIMEOUT_MS = 100ms`.
Si aucune trame valide n'est reçue dans ce délai, la fonction
retourne `-1` ou `None` pour éviter un blocage infini.

### Constantes

| Constante | Valeur | Description |
|---|---|---|
| `BAUDRATE` | 115200 | Vitesse UART |
| `PIN_TX` | 4 | GPIO TX ESP32 → RX TF-Luna |
| `PIN_RX` | 16 | GPIO RX ESP32 ← TX TF-Luna |
| `HEADER` | 0x59 | Octet de début de trame |
| `TAILLE_TRAME` | 9 | Nombre d'octets par trame |
| `AMPLITUDE_MIN` | 100 | Amplitude minimale fiable |
| `AMPLITUDE_SUREXP` | 65535 | Valeur de surexposition |
| `TIMEOUT_MS` | 100 | Timeout lecture en ms |
| `NB_MESURES` | 5 | Nombre de mesures pour la médiane |

### Fonctions internes

#### `_verifier_checksum(trame)`
Vérifie l'intégrité de la trame reçue.
Retourne `True` si la trame est valide, `False` sinon.

#### `_lire_trame()`
Synchronise sur le double header `0x59 0x59`, lit les 7 octets
suivants, vérifie le checksum. Retourne la trame ou `None` si timeout.

#### `_amplitude_valide(amplitude)`
Vérifie que l'amplitude est dans la plage fiable [100, 65534].

### Fonctions publiques

#### `lire_distance()`
Lecture rapide — une seule mesure.
Retourne la distance en cm ou `-1` si mesure invalide.

```python
from drivers.tf_luna import lire_distance

distance = lire_distance()
if distance != -1:
    print(f"Distance : {distance} cm")
else:
    print("Mesure invalide")
```

**Usage recommandé :** navigation temps réel, détection d'obstacles.

#### `lire_distance_stable()`
Lecture stabilisée — médiane sur `NB_MESURES = 5` mesures.

**Principe de la médiane :**
```
5 mesures prises successivement → [120, 118, 121, 119, 120]
Triées                          → [118, 119, 120, 120, 121]
Médiane (indice central)        → 120
```

La médiane est plus robuste que la moyenne car une valeur aberrante
(ex: 200 cm dû à un bruit) n'influence pas le résultat final,
contrairement à une moyenne qui serait faussée.

Retourne la distance médiane en cm ou `-1` si pas assez de mesures valides.

**Latence :** 5 mesures × 10ms (100Hz) = ~50ms par appel.

```python
from drivers.tf_luna import lire_distance_stable

distance = lire_distance_stable()
if distance != -1:
    print(f"Distance stable : {distance} cm")
```

**Usage recommandé :** cartographie, mesures précises.

#### `lire_mesure_complete()`
Retourne un dictionnaire avec toutes les données de la trame.
Retourne `None` si mesure invalide.

```python
from drivers.tf_luna import lire_mesure_complete

mesure = lire_mesure_complete()
if mesure:
    print(f"Distance    : {mesure['distance']} cm")
    print(f"Amplitude   : {mesure['amplitude']}")
    print(f"Température : {mesure['temperature']} °C")
```

### Résumé des usages

| Fonction | Usage | Latence |
|---|---|---|
| `lire_distance()` | Navigation temps réel | ~10ms |
| `lire_distance_stable()` | Cartographie | ~50ms |
| `lire_mesure_complete()` | Debug, diagnostic | ~10ms |

---

## 3. mpu6050.py

### Rôle

Lecture de la centrale inertielle MPU6050 via I2C software.
Le MPU6050 contient un accéléromètre 3 axes et un gyroscope 3 axes.

Dans notre projet, on utilise principalement :
- Le **gyroscope axe Z** → mesure la vitesse de rotation → intégré en angle (yaw)
- L'**accéléromètre** → mesure les accélérations → utile pour détecter les dérapages

### Matériel et connexion

| Pin MPU6050 | Fonction | Connexion ESP32 |
|---|---|---|
| VIN / VCC | Alimentation | 3.3V |
| GND | Masse | GND |
| SDA | Données I2C | GPIO 14 |
| SCL | Horloge I2C | GPIO 17 |
| AD0 | Adresse I2C | GND → adresse 0x68 |
| XDA, XCL, INT | Auxiliaires | non connectés |

### Protocole I2C

Le MPU6050 communique en I2C à **400kHz** (mode Fast).
Son adresse est `0x68` quand AD0 est à GND, `0x69` quand AD0 est à 3.3V.

**Registres utilisés :**

| Registre | Adresse | Description |
|---|---|---|
| `PWR_MGMT_1` | 0x6B | Gestion alimentation (mode veille) |
| `ACCEL_CONFIG` | 0x1C | Configuration plage accéléromètre |
| `GYRO_CONFIG` | 0x1B | Configuration plage gyroscope |
| `ACCEL_XOUT0` | 0x3B | Premier registre données accéléromètre |
| `GYRO_XOUT0` | 0x43 | Premier registre données gyroscope |

### Formules

#### Réveil du capteur

Au démarrage, le MPU6050 est en **mode veille**. Pour l'activer,
on écrit `0x00` dans le registre `PWR_MGMT_1` :

```python
i2c.writeto_mem(0x68, 0x6B, bytes([0x00]))
```

#### Conversion des données brutes en entier signé

Le MPU6050 envoie ses données en **big-endian** sur 2 octets (16 bits).
La valeur peut être positive ou négative (entier signé).

```
Valeur brute 16 bits = (octet_haut << 8) | octet_bas
                     = octet_haut × 256 + octet_bas
```

Pour les valeurs négatives (complément à 2) :
```
Si valeur >= 0x8000 (32768) → valeur négative
valeur_signée = -((65535 - valeur_brute) + 1)
```

Exemple :
```
octets reçus : [0xFF, 0x38]
valeur brute : 0xFF38 = 65336
65336 >= 32768 → négatif
valeur signée : -((65535 - 65336) + 1) = -(199 + 1) = -200
```

#### Conversion accéléromètre (brut → m/s²)

Le diviseur dépend de la plage configurée :

| Plage | Registre | Diviseur |
|---|---|---|
| ±2g | 0x00 | 16384.0 |
| ±4g | 0x08 | 8192.0 |
| ±8g | 0x10 | 4096.0 |
| ±16g | 0x18 | 2048.0 |

```
acceleration_g   = valeur_brute / diviseur          (en g)
acceleration_ms2 = acceleration_g × 9.80665         (en m/s²)
```

La plage par défaut est ±2g (diviseur 16384).

#### Conversion gyroscope (brut → deg/s)

| Plage | Registre | Diviseur |
|---|---|---|
| ±250 deg/s | 0x00 | 131.0 |
| ±500 deg/s | 0x08 | 65.5 |
| ±1000 deg/s | 0x10 | 32.8 |
| ±2000 deg/s | 0x18 | 16.4 |

```
vitesse_angulaire = (valeur_brute / diviseur) - offset_calibration
```

La plage par défaut est ±250 deg/s (diviseur 131.0).

#### Intégration gyroscope Z → angle yaw (en degrés)

Le gyroscope mesure une **vitesse angulaire** (deg/s), pas un angle.
Pour obtenir l'angle cumulé, on intègre dans le temps :

```
angle_z += vitesse_z × dt
```

Où `dt` est le temps écoulé depuis le dernier appel en secondes.

```python
dt = ticks_diff(ticks_ms(), dernier_ticks) / 1000.0  # conversion ms → s
angle_z += gyro_z × dt
```

**Exemple :**
```
vitesse_z = 90 deg/s (rotation à 90°/s)
dt = 0.01 s (appel toutes les 10ms)
angle_z += 90 × 0.01 = 0.9°

Après 1 seconde (100 appels) → angle_z ≈ 90°
```

**Important :** Plus `mettre_a_jour_angle_z()` est appelée fréquemment,
plus l'intégration est précise. Un appel toutes les 10-20ms est idéal.

#### Calibration des offsets gyroscope

En théorie, le gyroscope doit lire 0 deg/s quand le robot est immobile.
En pratique, il y a un **biais constant** (drift) qu'il faut mesurer
et soustraire à chaque lecture.

```
offset_z = moyenne de N lectures du gyroscope Z à l'arrêt
         = somme(valeurs_z) / N
```

Puis à chaque lecture :
```
vitesse_z_corrigée = vitesse_z_brute - offset_z
```

Par défaut, `N = 100` échantillons sur ~1 seconde.

### Classe MPU6050

#### `__init__()`
Initialise le bus I2C, vérifie la présence du capteur,
réveille le MPU6050, stocke les plages de mesure.

Lance une exception si le capteur n'est pas détecté.

```python
from drivers.mpu6050 import MPU6050

mpu = MPU6050()  # initialisation automatique
```

#### `calibrer()`
Calcule l'offset du gyroscope Z sur `NB_ECHANTILLONS_CALIBRATION = 100`
mesures. Le robot doit être **immobile** pendant la calibration (~1 seconde).

```python
mpu.calibrer()  # toujours appeler avant utilisation
```

#### `lire_acceleration()`
Retourne les accélérations sur les 3 axes en m/s².

```python
acc = mpu.lire_acceleration()
print(acc['x'], acc['y'], acc['z'])
```

#### `lire_gyroscope()`
Retourne les vitesses angulaires sur les 3 axes en deg/s,
avec soustraction automatique de l'offset de calibration.

```python
gyro = mpu.lire_gyroscope()
print(f"Rotation Z : {gyro['z']} deg/s")
```

#### `mettre_a_jour_angle_z()`
Intègre la vitesse angulaire Z depuis le dernier appel.
**À appeler en boucle pendant tout déplacement.**
Retourne l'angle Z cumulé en degrés.

```python
while True:
    angle = mpu.mettre_a_jour_angle_z()
    if angle >= 90:
        arreter()
        break
```

#### `lire_angle_z()`
Retourne l'angle Z cumulé actuel sans le mettre à jour.
Utile pour lire la valeur sans influencer le calcul d'intégration.

```python
print(f"Angle actuel : {mpu.lire_angle_z()}°")
```

#### `reinitialiser_angle_z()`
Remet l'angle Z à 0 et réinitialise le timestamp.
**À appeler impérativement avant chaque rotation.**

```python
mpu.reinitialiser_angle_z()
tourner_droite()
while mpu.mettre_a_jour_angle_z() < 90:
    pass
arreter()
```

### Exemple complet — tourner à 90°

```python
from drivers.mpu6050 import MPU6050
from drivers.motors  import tourner_droite, tourner_gauche, arreter
import time

mpu = MPU6050()
mpu.calibrer()

# Tourner de 90° vers la droite
mpu.reinitialiser_angle_z()
tourner_droite(vitesse=300)

while True:
    angle = mpu.mettre_a_jour_angle_z()
    if abs(angle) >= 90:
        arreter()
        print(f"Rotation terminée : {angle:.1f}°")
        break
    time.sleep_ms(10)
```

---

## 4. servo.py

### Rôle

Contrôle du servo SG90 monté sur GPIO 13 pour faire tourner
le TF-Luna lors du scan de l'environnement (0° à 180°).

### Principe du PWM servo

Un servo SG90 se positionne en fonction de la **largeur d'impulsion**
d'un signal PWM à 50Hz (période de 20ms) :

```
Fréquence : 50Hz → période = 1/50 = 20ms

Largeur d'impulsion :
  0°   → 0.5ms → duty = 0.5/20 × 1023 = 25
  90°  → 1.5ms → duty = 1.5/20 × 1023 = 77
  180° → 2.5ms → duty = 2.5/20 × 1023 = 128
```

### Formule de conversion angle → duty

```
duty = (angle / 180) × (DUTY_MAX - DUTY_MIN) + DUTY_MIN
```

Avec `DUTY_MIN = 25` et `DUTY_MAX = 130` (valeurs calibrées) :

```
0°   → (0   / 180) × (130 - 25) + 25 = 25
90°  → (90  / 180) × (130 - 25) + 25 = 77.5 ≈ 77
180° → (180 / 180) × (130 - 25) + 25 = 130
```

> **Note :** Les valeurs DUTY_MIN=25 et DUTY_MAX=130 ont été
> déterminées par calibration sur le servo physique. Les valeurs
> théoriques (25 et 128) peuvent différer légèrement d'un servo à l'autre.

### Constantes

| Constante | Valeur | Description |
|---|---|---|
| `PIN_SERVO_SCAN` | 13 | GPIO du servo de scan |
| `FREQUENCE_PWM` | 50 | Fréquence PWM en Hz |
| `DUTY_MIN` | 25 | Duty à 0° (calibré) |
| `DUTY_MAX` | 130 | Duty à 180° (calibré) |
| `ANGLE_MIN` | 0 | Angle minimum en degrés |
| `ANGLE_MAX` | 180 | Angle maximum en degrés |
| `DELAI_PAS_MS` | 150 | Délai entre chaque pas en ms |

### Fonctions publiques

#### `aller_a(angle)`
Déplace le servo directement à l'angle donné.
L'angle est contraint entre 0° et 180° (clamp automatique).

```python
from drivers.servo import aller_a

aller_a(0)    # position de départ
aller_a(90)   # position centrale
aller_a(180)  # position finale
```

#### `pas_suivant(pas=1)`
Avance le servo d'un pas vers 180°.
Retourne l'angle actuel après le pas.

```python
from drivers.servo import pas_suivant

angle = pas_suivant()     # avance de 1°
angle = pas_suivant(pas=5) # avance de 5°
```

#### `pas_precedent(pas=1)`
Recule le servo d'un pas vers 0°.
Retourne l'angle actuel après le pas.

#### `reinitialiser()`
Remet le servo à 0° et attend 300ms pour qu'il atteigne la position.
**À appeler avant chaque scan.**

```python
from drivers.servo import reinitialiser

reinitialiser()  # retour à 0° avant le scan
```

#### `lire_angle()`
Retourne l'angle actuel du servo en degrés (valeur interne, pas lue physiquement).

```python
from drivers.servo import lire_angle

print(f"Position actuelle : {lire_angle()}°")
```

#### `scanner(callback, pas=1)`
Effectue un scan complet de 0° à 180° pas à pas.
À chaque pas, appelle `callback(angle)`.

Le callback reçoit l'angle courant et peut déclencher
la lecture du TF-Luna ou tout autre traitement.

```python
from drivers.servo   import scanner
from drivers.tf_luna import lire_distance_stable

points_scan = []

def mesurer(angle):
    distance = lire_distance_stable()
    if distance != -1:
        points_scan.append((angle, distance))
        print(f"{angle}° → {distance} cm")

scanner(mesurer)
print(f"Scan terminé : {len(points_scan)} points collectés")
```

> **Note sur le découplage :** La fonction `scanner()` ne connaît
> pas le TF-Luna — elle appelle juste une fonction externe à chaque
> pas. Ce design permet de changer le capteur ou le traitement
> sans modifier le driver servo.

### Résolution angulaire réelle

La résolution duty du servo est limitée par le nombre de niveaux
disponibles entre DUTY_MIN et DUTY_MAX :

```
niveaux = DUTY_MAX - DUTY_MIN = 130 - 25 = 105
résolution = 180° / 105 = 1.71° par niveau de duty
```

Un pas de 1° est envoyé au servo, mais mécaniquement certains
degrés consécutifs peuvent donner le même duty (arrondi).
La résolution effective est donc ~1.71°.

---

## 5. arm.py

### Rôle

Contrôle des 3 servos du bras robotique avec :
- Mouvement progressif (pas à pas) pour des mouvements fluides
- Garde-fous (clamping) sur les limites physiques
- États accessibles depuis l'extérieur pour le modèle RL
- Persistance des positions dans un fichier JSON

### Matériel et connexion

| Servo | Pin ESP32 | Rôle |
|---|---|---|
| Base | GPIO 2 | Rotation horizontale (gauche/droite) |
| Bras | GPIO 21 | Rotation verticale (bas/haut) |
| Pince | GPIO 22 | Ouverture/fermeture |

### Limites physiques (calibrées)

| Servo | DUTY_MIN | DUTY_MAX | Position MIN | Position MAX |
|---|---|---|---|---|
| Base | 35 | 135 | Gauche (0°) | Droite (180°) |
| Bras | 30 | 115 | Couché (0°) | Avant/sol (180°) |
| Pince | 90 | 114 | Ouverte (0°) | Fermée (180°) |

> Ces valeurs ont été déterminées par calibration physique.
> Ne pas les dépasser sous peine d'endommager les servos.

### Formules

#### Conversion angle → duty

Même formule que pour servo.py, avec les limites propres à chaque servo :

```
duty = (angle / 180) × (duty_max - duty_min) + duty_min
```

L'angle est d'abord contraint entre 0° et 180° :
```
angle = max(0, min(180, angle))
```

#### Conversion duty → angle

Formule inverse, utilisée pour mettre à jour les états en degrés :

```
angle = (duty - duty_min) / (duty_max - duty_min) × 180
```

#### Mouvement progressif

Au lieu d'aller directement à la position cible (brusque),
on incrémente le duty un par un avec un délai entre chaque pas :

```
duty_actuel → duty_actuel+1 → duty_actuel+2 → ... → duty_cible
```

Avec `DELAI_PAS_MS = 10ms` entre chaque pas, un déplacement
de 100 niveaux de duty dure ~1 seconde.

**Sens du mouvement :**
```
Si duty_depart < duty_cible → range(duty_depart, duty_cible + 1)     (croissant)
Si duty_depart > duty_cible → range(duty_depart, duty_cible - 1, -1) (décroissant)
Si duty_depart == duty_cible → aucun mouvement
```

#### Clamping automatique

Si la valeur demandée dépasse les limites physiques :
```
Si duty_cible < duty_min → duty_cible = duty_min + avertissement
Si duty_cible > duty_max → duty_cible = duty_max + avertissement
```

### États des servos

Trois dictionnaires accessibles depuis l'extérieur du driver,
contenant les angles en degrés :

```python
etat_base = {
    'precedent' : 90,  # angle avant le dernier mouvement
    'actuel'    : 90,  # angle courant du servo
    'cible'     : 90,  # angle demandé
}

etat_bras = {
    'precedent' : 0,
    'actuel'    : 0,
    'cible'     : 0,
}

etat_pince = {
    'precedent' : 180,
    'actuel'    : 180,
    'cible'     : 180,
}
```

**Utilisation depuis l'extérieur (ex: modèle RL) :**

```python
from drivers.arm import etat_base, etat_bras, etat_pince

# Lire la position actuelle
print(f"Bras à {etat_bras['actuel']}°")

# Savoir d'où on vient
print(f"Base était à {etat_base['precedent']}°")

# Savoir où on va
print(f"Pince va vers {etat_pince['cible']}°")
```

### Persistance JSON

Au démarrage, le driver lit `arm_etats.json` pour retrouver
la dernière position connue des servos.

**Format du fichier :**
```json
{"base": 90, "bras": 0, "pince": 180}
```

Seule la valeur `actuel` est sauvegardée (qui devient `precedent`
au prochain démarrage). Les champs `cible` et `actuel` des
dictionnaires sont reconstruits au chargement.

**Séquence au démarrage :**
```
Import du driver
  → _charger_etats()
      → fichier présent  → charger les positions → états mis à jour
      → fichier absent   → _recalibrer()
                              → pince fermée (sécurité)
                              → bras couché
                              → base centrée
                              → créer arm_etats.json
```

**Après chaque mouvement :**
```
bouger_xxx(angle)
  → mouvement progressif
  → mise à jour etat_xxx
  → _sauvegarder_etats() → écriture dans arm_etats.json
```

### Positions de départ (après recalibration)

| Servo | Angle | Raison |
|---|---|---|
| Pince | 180° (fermée) | Sécurité — éviter de lâcher un objet |
| Bras | 0° (couché) | Éviter les collisions pendant le déplacement |
| Base | 90° (centre) | Position neutre |

### Fonctions de base (pour le modèle RL)

#### `bouger_base(angle)`
Oriente la base à l'angle donné (0° à 180°).

```python
from drivers.arm import bouger_base

bouger_base(0)    # gauche
bouger_base(90)   # centre
bouger_base(180)  # droite
bouger_base(250)  # → clamping → 180° appliqué avec avertissement
```

#### `bouger_bras(angle)`
Déplace le bras à l'angle donné (0° à 180°).

```python
from drivers.arm import bouger_bras

bouger_bras(0)    # couché (repos)
bouger_bras(30)   # vertical
bouger_bras(180)  # vers l'avant (saisie)
```

#### `bouger_pince(angle)`
Ouvre ou ferme la pince (0° à 180°).

```python
from drivers.arm import bouger_pince

bouger_pince(0)    # ouverte
bouger_pince(180)  # fermée
bouger_pince(90)   # mi-fermée
```

### Fonctions métier (positions prédéfinies)

#### `position_repos()`
Séquence : fermer pince → coucher bras → centrer base.
À appeler avant tout déplacement du robot.

#### `position_saisie()`
Séquence : ouvrir pince → dresser bras → avancer vers l'objet.

#### `ouvrir_pince()` / `fermer_pince()`
Ouvrir ou fermer complètement la pince.

#### `orienter_base_gauche()` / `orienter_base_droite()` / `orienter_base_centre()`
Orienter la base vers une poubelle ou recentrer.

#### `deposer()`
Séquence complète de dépôt :
lever bras → ouvrir pince → reculer bras → centrer base → position repos.

### Exemple complet — saisir et déposer

```python
from drivers.arm import (
    position_repos, position_saisie,
    fermer_pince, orienter_base_droite, deposer
)

# 1. S'assurer d'être en position repos
position_repos()

# 2. Se positionner pour saisir
position_saisie()

# 3. Fermer la pince sur l'objet
fermer_pince()

# 4. Orienter vers la poubelle droite
orienter_base_droite()

# 5. Déposer
deposer()
```

### Exemple pour le modèle RL

```python
from drivers.arm import bouger_base, bouger_bras, bouger_pince
from drivers.arm import etat_base, etat_bras, etat_pince

# Le modèle RL commande les angles directement
action_base  = 75   # angle calculé par le modèle
action_bras  = 120
action_pince = 90

bouger_base(action_base)
bouger_bras(action_bras)
bouger_pince(action_pince)

# Lire le nouvel état pour le prochain step RL
etat = {
    'base'  : etat_base['actuel'],
    'bras'  : etat_bras['actuel'],
    'pince' : etat_pince['actuel'],
}
print(etat)
```

---

## 6. encodeur.py

### Rôle

Lecture des encodeurs optiques MH Sensor Series montés en diagonale
sur les roues du robot. Chaque capteur compte les passages des 20 trous
du disque encodeur pour mesurer la distance parcourue.

### Matériel et connexion

| Pin MH Sensor | Fonction | Connexion ESP32 |
|---|---|---|
| VCC | Alimentation | 5V |
| GND | Masse | GND |
| DO | Signal numérique | GPIO 34 (avant) ou GPIO 35 (arrière) |
| AO | Signal analogique | non connecté |

### Modes de fonctionnement

```python
MODE_CAPTEURS = 1  # capteur arrière uniquement (défaut, plus stable)
MODE_CAPTEURS = 2  # moyenne des deux capteurs
```

### Formules

#### Distance par impulsion

```
Diamètre roue      = 65mm
Circonférence      = π × 65 = 204.2mm
Trous disque       = 20
Impulsions/tour    = 20 × 2 = 40 (fronts montants + descendants)
Distance/impulsion = 204.2 / 40 = 5.105mm = 0.5105cm
```

#### Distance parcourue

```
Mode 1 : distance = impulsions_arriere × 0.5105cm
Mode 2 : distance = (impulsions_avant + impulsions_arriere) / 2 × 0.5105cm
```

### Debouncing

Les capteurs IR peuvent générer des rebonds (bouncing) — oscillations
parasites du signal au moment de la transition. Un délai minimum
`DEBOUNCE_MS = 2ms` est appliqué entre deux impulsions consécutives :

```
Sans debouncing : signal réel ___|‾‾‾‾‾|___
                  signal capté ___|‾|_|‾|_|‾|__ ← rebonds → sur-comptage

Avec debouncing : toute impulsion arrivant moins de 2ms
                  après la précédente est ignorée
```

### Interruptions matérielles (IRQ)

Les interruptions sont utilisées au lieu d'une boucle de polling
pour ne manquer aucune impulsion même à grande vitesse :

```
Sans IRQ  → boucle de lecture → peut manquer des impulsions
Avec IRQ  → déclenchement automatique à chaque front → aucune perte
```

### Constantes

| Constante | Valeur | Description |
|---|---|---|
| `MODE_CAPTEURS` | 1 | Mode 1 capteur (arrière) ou 2 capteurs |
| `PIN_ENCODEUR_AVANT` | 34 | GPIO capteur avant |
| `PIN_ENCODEUR_ARRIERE` | 35 | GPIO capteur arrière |
| `DIAMETRE_ROUE_MM` | 65 | Diamètre des roues en mm |
| `NB_TROUS_DISQUE` | 20 | Nombre de trous sur le disque |
| `IMPULSIONS_PAR_TOUR` | 40 | NB_TROUS × 2 (deux fronts par trou) |
| `DISTANCE_PAR_IMPULSION_CM` | 0.5105 | Distance par impulsion en cm |
| `DEBOUNCE_MS` | 2 | Délai anti-rebond en ms |

### Fonctions publiques

#### `reinitialiser()`
Remet les deux compteurs à zéro et réinitialise les timestamps.
**À appeler avant chaque déplacement mesuré.**

```python
from drivers.encodeur import reinitialiser
reinitialiser()
```

#### `lire_impulsions()`
Retourne les compteurs bruts des deux capteurs.

```python
imp = lire_impulsions()
print(imp['avant'])    # impulsions capteur avant
print(imp['arriere'])  # impulsions capteur arrière
```

#### `lire_distance_moyenne()`
Retourne la distance parcourue en cm selon le mode choisi.
**C'est la fonction principale utilisée par deplacement.py.**

```python
distance = lire_distance_moyenne()
print(f"Distance : {distance:.2f} cm")
```

#### `lire_distances()`
Retourne les distances détaillées des deux capteurs.

```python
distances = lire_distances()
print(distances['avant'])    # distance roue avant
print(distances['arriere'])  # distance roue arrière
print(distances['utilisee']) # distance selon le mode
```

#### `lire_derive()`
Retourne la dérive en impulsions (avant - arrière).

```python
derive = lire_derive()
# derive > 0 → côté avant tourne plus
# derive < 0 → côté arrière tourne plus
# derive = 0 → trajectoire droite
```

#### `capteurs_ok()`
Vérifie que les capteurs requis fonctionnent.
À appeler après ~300ms de mouvement.

```python
from drivers.motors import avancer, arreter
from time import sleep_ms

reinitialiser()
avancer()
sleep_ms(300)
etat = capteurs_ok()
if not etat['ok']:
    arreter()
    print("Capteur défaillant !")
```

#### `afficher_etat()`
Affiche l'état complet pour le debug.

### Exemple d'utilisation

```python
from drivers.encodeur import reinitialiser, lire_distance_moyenne, capteurs_ok
from drivers.motors   import avancer, arreter
from time import sleep_ms

reinitialiser()
avancer()

# Vérification capteurs après 300ms
sleep_ms(300)
if not capteurs_ok()['ok']:
    arreter()
    print("Erreur capteur !")
else:
    # Avancer jusqu'à 30cm
    while lire_distance_moyenne() < 30:
        sleep_ms(5)
    arreter()
    print("30cm atteints !")
```

---

## 7. deplacement.py

### Rôle

Driver de haut niveau qui combine `motors.py`, `mpu6050.py` et
`encodeur.py` pour fournir des fonctions de déplacement précises :
avancer/reculer d'une distance en cm, tourner d'un angle en degrés.

### Architecture

```
deplacement.py
  ├── encodeur.py  → mesure distance (avancer/reculer)
  ├── mpu6050.py   → correction trajectoire + précision rotation
  └── motors.py    → commande physique des roues
```

### Correction de trajectoire — Correcteur Proportionnel (P)

Pendant les déplacements droits, le gyroscope Z surveille le cap.
Si le robot dévie, une correction proportionnelle est appliquée :

```
correction = deviation_degres × Kp

Si deviation > SEUIL_CORRECTION :
  → robot dévie à droite
  → v_droite = VITESSE_NORMAL - correction
  → v_gauche = VITESSE_NORMAL + correction

Si deviation < -SEUIL_CORRECTION :
  → robot dévie à gauche
  → v_droite = VITESSE_NORMAL + correction
  → v_gauche = VITESSE_NORMAL - correction
```

La correction est bornée à ±200 pour rester dans les limites PWM.

**Ajustement de Kp :**
```
Robot dévie encore  → augmenter Kp (ex: 8, 10)
Robot oscille       → diminuer Kp  (ex: 3, 2)
```

### Séquence de déplacement (avancer/reculer)

```
1. Réinitialiser encodeur + angle Z (cap de référence = 0)
2. Démarrer les moteurs
3. Attendre DELAI_VERIF_CAPTEURS_MS (300ms)
4. Vérifier capteurs → arrêt si KO
5. Boucle : corriger trajectoire jusqu'à distance atteinte
6. Arrêt immédiat garanti HORS de la boucle
```

### Marge d'inertie (rotations)

Après `arreter()`, les moteurs continuent sur leur lancée quelques
degrés. Pour compenser, on s'arrête `MARGE_INERTIE = 3°` avant
la cible :

```
Arrêter quand abs(angle_actuel) >= angle_cible - MARGE_INERTIE
```

### Constantes

| Constante | Valeur | Description |
|---|---|---|
| `Kp` | 5 | Gain proportionnel correction trajectoire |
| `SEUIL_CORRECTION` | 1 | Déviation min en degrés avant correction |
| `MARGE_INERTIE` | 3 | Degrés de marge avant cible rotation |
| `DELAI_VERIF_CAPTEURS_MS` | 300 | Délai vérification capteurs en ms |

### Fonctions publiques

#### `calibrer()`
Calibre le MPU6050. Robot immobile, ~1 seconde.
**À appeler obligatoirement au démarrage.**

```python
from drivers.deplacement import calibrer
calibrer()
```

#### `avancer(distance_cm)`
Fait avancer le robot de `distance_cm` centimètres.
Arrêt automatique si capteurs défaillants.

```python
avancer(30)   # avancer de 30cm
avancer(100)  # avancer de 1 mètre
```

#### `reculer(distance_cm)`
Fait reculer le robot de `distance_cm` centimètres.
Même principe que `avancer()`.

```python
reculer(20)  # reculer de 20cm
```

#### `tourner_droite(angle)` / `tourner_gauche(angle)`
Fait tourner le robot de `angle` degrés sur place.
Utilise le gyroscope Z pour s'arrêter précisément.

```python
tourner_droite(90)   # quart de tour à droite
tourner_gauche(180)  # demi-tour à gauche
```

#### `arreter()`
Arrête immédiatement tous les moteurs.

#### `lire_orientation()`
Retourne l'orientation cumulée depuis le dernier `reinitialiser_angle_z()`.

### Exemple d'utilisation complet

```python
from drivers.deplacement import (
    calibrer, avancer, reculer,
    tourner_droite, tourner_gauche, arreter
)
from time import sleep_ms

# Calibration au démarrage
calibrer()
sleep_ms(1000)

# Carré de 30cm
for _ in range(4):
    avancer(30)
    sleep_ms(500)
    tourner_droite(90)
    sleep_ms(500)
```

---

## Résumé des pins utilisées

| GPIO ESP32 | Driver | Rôle |
|---|---|---|
| GPIO 4 | tf_luna.py | TX UART1 → RX TF-Luna |
| GPIO 16 | tf_luna.py | RX UART1 ← TX TF-Luna |
| GPIO 13 | servo.py | PWM servo scan |
| GPIO 14 | mpu6050.py | SDA I2C soft |
| GPIO 17 | mpu6050.py | SCL I2C soft |
| GPIO 34 | encodeur.py | Encodeur avant (input only) |
| GPIO 35 | encodeur.py | Encodeur arrière (input only) |
| GPIO 27 | motors.py | Moteur avant droit FWD |
| GPIO 23 | motors.py | Moteur avant droit BWD |
| GPIO 33 | motors.py | Moteur arrière droit FWD |
| GPIO 32 | motors.py | Moteur arrière droit BWD |
| GPIO 18 | motors.py | Moteur avant gauche FWD |
| GPIO 19 | motors.py | Moteur avant gauche BWD |
| GPIO 26 | motors.py | Moteur arrière gauche FWD |
| GPIO 25 | motors.py | Moteur arrière gauche BWD |
| GPIO 2 | arm.py | PWM servo base |
| GPIO 21 | arm.py | PWM servo bras |
| GPIO 22 | arm.py | PWM servo pince |

---

*Documentation rédigée dans le cadre du projet Robot Voiture EEIA 2026*
