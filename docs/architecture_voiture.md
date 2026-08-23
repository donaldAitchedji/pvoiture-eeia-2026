# Architecture — Robot autonome de tri EEIA

---

## 1. Vue d'ensemble

Le système est divisé en deux couches distinctes.

**Couche haute (Raspberry Pi 5)** — le cerveau : vision, navigation, décisions.

**Couche basse (ESP32)** — les muscles : moteurs, servos, capteurs temps réel, IMU.

```
┌─────────────────────────────────────────────┐
│              RASPBERRY PI 5                  │
│  Navigation | Vision | Décisions | LEDs      │
└──────────────────┬──────────────────────────┘
                   │ USB (/dev/ttyUSB0)
                   │ communication + flashage via Thonny
┌──────────────────┴──────────────────────────┐
│                  ESP32                       │
│  Moteurs | Servos | TF-Luna | IMU            │
└─────────────────────────────────────────────┘
```

Il n'y a **pas d'interface web** : le Pi est piloté en **VNC/SSH** depuis un PC, les scripts sont lancés directement sur le Pi (voir section 6).

---

## 2. Navigation — redéfinition en cours

Le TF-Luna est monté proche du sol. Sur le terrain, on a constaté qu'**au-delà d'environ 24 cm, son faisceau n'intercepte plus que le sol** au lieu de porter sur les murs et obstacles de l'arène (2 m de côté). Il est donc inutilisable pour le scan de cartographie 0°-180° tel que conçu initialement dans ce document (voir l'ancienne section « scan et cartographie » ci-dessous, conservée à titre d'historique dans `docs/cours_04_cartographie.md`).

**Direction retenue :** remplacer ce scan par de la **navigation à la caméra avec des marqueurs ArUco** (`cv2.aruco`), qui servira à la fois à la localisation du robot et à la détection de l'environnement (murs, poubelles, objets), là où le scan TF-Luna servait auparavant. Le TF-Luna reste utile pour des mesures ponctuelles à courte portée : détection d'obstacle immédiat pendant un déplacement, approche finale devant un objet.

**Conséquence directe : A\* et la planification de chemin par grille d'occupation ne sont plus utilisés.** La nouvelle approche de navigation est en cours de conception. Les modules de l'ancienne architecture (`pi/carte/`, `pi/pilotage/`, `pi/mission/`, scan TF-Luna → grille d'occupation → A\*) ont été retirés du dépôt ; ils seront reconstruits autour de la navigation par ArUco.

Ce que ça change concrètement pour la suite de ce document : les sections 7 (workflow) et 8 (structure des dossiers) ci-dessous reflètent l'état **actuel** du dépôt, pas l'ancien pipeline TF-Luna/A\*/interface web décrit dans les versions précédentes de cette documentation.

---

## 3. Matériel complet

### Raspberry Pi 5
- Cerveau haut niveau
- Exécute Python 3
- Alimenté par powerbank 5V/3A
- Connecté à : ESP32 (USB /dev/ttyUSB0), caméra USB, LEDs d'état (GPIO)
- Développement : Thonny installé sur le bureau du Pi, accès à distance en VNC/SSH
- Flashage ESP32 et communication : même câble USB

### ESP32 DEVKIT V1 + carte d'extension
- Cerveau bas niveau
- Exécute MicroPython
- Connecté à : Pi (USB), TF-Luna (UART1 GPIO 4/16), Servo scan (PWM GPIO 13), MPU6050 (I2C GPIO 14/17), Moteurs (L293D), Servos bras (PWM), Encodeurs MH Sensor (GPIO 34/35)
- Pins strapping (GPIO 0, 12, 15) non utilisés pour éviter tout problème de boot

### Capteurs et actionneurs

| Composant | Rôle | Connecté à | Protocole |
|---|---|---|---|
| TF-Luna | Distance courte portée (< ~24 cm utile), obstacle/approche finale | ESP32 UART1 | UART |
| SG90 servo scan | Faire tourner le TF-Luna / orienter la caméra | ESP32 GPIO 13 | PWM |
| MPU6050 | Orientation + odométrie | ESP32 I2C | I2C soft |
| MH Sensor avant | Encodeur roue avant (distance) | ESP32 GPIO 34 | Digital |
| MH Sensor arrière | Encodeur roue arrière (distance) | ESP32 GPIO 35 | Digital |
| Caméra USB | Navigation (ArUco), identification des formes | Pi USB | USB |
| 4 moteurs DC | Déplacement | ESP32 via L293D | PWM |
| Servo pince | Saisir / relâcher | ESP32 GPIO 22 | PWM |
| Servo bras | Lever / abaisser | ESP32 GPIO 21 | PWM |
| Servo base | Orienter gauche / droite | ESP32 GPIO 2 | PWM |
| 4 LEDs d'état | Suivi visuel des opérations | Pi GPIO | Digital |

---

## 4. Affectation des pins ESP32

### Pins nouveaux composants

| Pin ESP32 | Composant | Protocole | Remarque |
|---|---|---|---|
| GPIO 4 | TF-Luna TX | UART1 | Bidirectionnel, pas strapping |
| GPIO 16 | TF-Luna RX | UART1 | Bidirectionnel, pas strapping |
| GPIO 13 | Servo scan SG90 | PWM | Bidirectionnel, pas strapping |
| GPIO 14 | MPU6050 SDA | I2C soft | Bidirectionnel, pas strapping |
| GPIO 17 | MPU6050 SCL | I2C soft | Bidirectionnel, pas strapping |

### Pins moteurs (existants, inchangés)

| Pin ESP32 | Composant |
|---|---|
| GPIO 27 | Moteur avant droit FWD |
| GPIO 23 | Moteur avant droit BWD |
| GPIO 33 | Moteur arrière droit FWD |
| GPIO 32 | Moteur arrière droit BWD |
| GPIO 18 | Moteur avant gauche FWD |
| GPIO 19 | Moteur avant gauche BWD |
| GPIO 26 | Moteur arrière gauche FWD |
| GPIO 25 | Moteur arrière gauche BWD |

### Pins servos bras (existants, inchangés)

| Pin ESP32 | Composant |
|---|---|
| GPIO 22 | Servo pince |
| GPIO 21 | Servo bras |
| GPIO 2 | Servo base |

### Pins encodeurs MH Sensor

| Pin ESP32 | Composant | Protocole | Remarque |
|---|---|---|---|
| GPIO 34 | MH Sensor avant (DO) | Digital input | Input only — parfait pour capteur |
| GPIO 35 | MH Sensor arrière (DO) | Digital input | Input only — parfait pour capteur |

### Pins non utilisés / réservés

| Pin ESP32 | Raison |
|---|---|
| GPIO 0 | Strapping pin — non utilisé |
| GPIO 12 | Strapping pin — non utilisé |
| GPIO 15 | Strapping pin — non utilisé |

### Récapitulatif UART ESP32

| Bus UART | Pin TX | Pin RX | Usage |
|---|---|---|---|
| UART0 | GPIO 1 | GPIO 3 | USB vers Pi (communication + flashage) |
| UART1 | GPIO 4 | GPIO 16 | TF-Luna |

---

## 5. Câblage complet de chaque module

### TF-Luna → ESP32

| Pin TF-Luna | Fonction | Connexion ESP32 | Couleur fil |
|---|---|---|---|
| Pin 1 | +5V | 5V | Rouge |
| Pin 2 | RXD | GPIO 4 (TX ESP32) | Bleu 1 |
| Pin 3 | TXD | GPIO 16 (RX ESP32) | Bleu 2 |
| Pin 4 | GND | GND | Noir |
| Pin 5 | Config | 3.3V (active mode UART) | Bleu 3 |
| Pin 6 | Multiplexing | non connecté | Bleu 4 |

> **Important :** Pin 5 à 3.3V = mode UART activé. Pin 5 à GND = mode I2C.

### MPU6050 → ESP32

| Pin MPU6050 | Fonction | Connexion ESP32 |
|---|---|---|
| VIN / VCC | Alimentation | 3.3V ESP32 |
| GND | Masse | GND ESP32 |
| SDA | Données I2C | GPIO 14 |
| SCL | Horloge I2C | GPIO 17 |
| XDA | Données auxiliaires | non connecté |
| XCL | Horloge auxiliaire | non connecté |
| AD0 | Adresse I2C | GND (adresse 0x68) |
| INT | Interruption | non connecté |

### Servo scan SG90 → ESP32

| Pin SG90 | Fonction | Connexion ESP32 | Couleur fil |
|---|---|---|---|
| Signal | PWM | GPIO 13 | Orange/Jaune |
| VCC | Alimentation | 5V | Rouge |
| GND | Masse | GND | Marron/Noir |

### Encodeurs MH Sensor → ESP32

Montage en diagonale : capteur avant d'un côté, capteur arrière de l'autre.
Le disque encodeur (20 trous) est monté sur l'axe de chaque roue concernée.

| Pin MH Sensor | Fonction | Connexion ESP32 |
|---|---|---|
| VCC | Alimentation | 5V |
| GND | Masse | GND |
| DO | Signal numérique | GPIO 34 (avant) ou GPIO 35 (arrière) |
| AO | Signal analogique | non connecté |

> **Calcul distance par impulsion :**
> Diamètre roue = 65mm → Circonférence = π × 65 = 204.2mm
> Disque 20 trous, 2 transitions par trou → 40 impulsions/tour → distance/impulsion = 204.2 / 40 = **5,105mm = 0,5105cm**

### Communication Pi ↔ ESP32

Connexion via **câble USB** — même câble utilisé pour flasher depuis Thonny.

| Pi 5 | ESP32 | Protocole |
|---|---|---|
| Port USB | Port USB natif | Série /dev/ttyUSB0 |

### LEDs d'état → Pi 5

| LED | Couleur | GPIO Pi | Pin physique | Résistance |
|---|---|---|---|---|
| LED 1 | Bleue | GPIO 17 | Pin 11 | 330Ω |
| LED 2 | Jaune | GPIO 27 | Pin 13 | 330Ω |
| LED 3 | Verte | GPIO 23 | Pin 16 | 330Ω |
| LED 4 | Rouge | GPIO 24 | Pin 18 | 330Ω |

> **Câblage LED :** GPIO Pi → résistance 330Ω → anode LED (+) → cathode LED (−) → GND
> Pilotées via `lgpio` (compatible Pi 5 ; `RPi.GPIO` ne l'est pas).

### Caméra USB → Pi 5

Branchement direct sur un port USB du Pi 5. Détectée automatiquement sous `/dev/video0`.

---

## 6. Accès et contrôle — VNC

Il n'y a pas d'interface web ni de serveur Flask dans ce projet. Le Pi est piloté directement :

- **VNC** pour un accès bureau complet (utile pour Thonny, l'édition de fichiers, la visualisation d'images de la caméra).
- **SSH** pour lancer des scripts en ligne de commande.

```bash
# Exemple : lancer un test de scan depuis un terminal SSH/VNC sur le Pi
cd ~/voiture
python3 -m tests.pi.test_scan
```

Le Pi doit être joignable sur le réseau pour la connexion (WiFi local, ou point d'accès autonome selon la configuration retenue sur le terrain).

---

## 7. LEDs d'état sur le Pi

Quatre LEDs connectées aux GPIO du Pi, couvrant les phases du système.

| LED | Couleur | GPIO Pi | Signification |
|---|---|---|---|
| LED 1 | Bleue | GPIO 17 | Système prêt / communication ESP32 établie |
| LED 2 | Jaune | GPIO 27 | Scan / traitement en cours |
| LED 3 | Verte | GPIO 23 | Navigation / déplacement en cours |
| LED 4 | Rouge | GPIO 24 | Erreur / arrêt d'urgence |

### Comportements des LEDs

```
DÉMARRAGE
  LED 1 clignote lent       →  tentative connexion ESP32
  LED 1 fixe                →  connexion établie, système prêt

PHASE SCAN / NAVIGATION (caméra + ArUco)
  LED 2 clignotement        →  détection en cours
  LED 3 clignote            →  robot en déplacement
  LED 3 fixe                →  robot arrivé à destination

ERREUR
  LED 4 clignote rapidement →  erreur communication
  LED 4 fixe                →  arrêt d'urgence
  Toutes clignotent         →  erreur critique
```

---

## 8. Communication Pi ↔ ESP32

**Support physique :** câble USB — Pi `/dev/ttyUSB0` ↔ ESP32 port USB natif

**Protocole :** texte simple, messages terminés par `\n`

**Développement :** Thonny sur le Pi (en direct ou via VNC), même câble USB pour flasher et communiquer

### Règles du protocole

- Chaque message est terminé par `\n`
- L'ESP32 envoie `OK\n` **après** exécution complète de la commande
- Si l'ESP32 est occupé, il répond `BUSY\n` — le Pi attend et réessaie
- `STOP\n` est toujours prioritaire — arrêt immédiat quelle que soit l'action en cours

### Messages Pi → ESP32

| Message | Description |
|---|---|
| `SCAN\n` | Lancer le scan TF-Luna 0° à 180° → retour au centre (90°) après |
| `DISTANCE\n` / `DISTANCE:angle\n` | Mesure ponctuelle du TF-Luna |
| `SERVO:angle\n` | Oriente le servo (caméra/TF-Luna), ne revient pas au centre |
| `FORWARD:30\n` | Avancer 30 cm |
| `BACKWARD:20\n` | Reculer 20 cm |
| `ROTATE_RIGHT:90\n` | Tourner à droite de 90° |
| `ROTATE_LEFT:90\n` | Tourner à gauche de 90° |
| `GRAB\n` | Fermer la pince (position max) |
| `RELEASE\n` | Ouvrir la pince (position min) |
| `ARM_UP\n` | Lever le bras (position prédéfinie) |
| `ARM_DOWN\n` | Abaisser le bras (position prédéfinie) |
| `ARM:120,90\n` | Commande RL — angle bras + angle pince |
| `BASE_LEFT\n` | Orienter base à gauche |
| `BASE_RIGHT\n` | Orienter base à droite |
| `BASE_CENTER\n` | Recentrer la base |
| `STOP\n` | Arrêt immédiat — prioritaire sur toute commande |
| `STATUS\n` | Demander l'état du système |

### Messages ESP32 → Pi

| Message | Description |
|---|---|
| `READY\n` | ESP32 prêt au démarrage |
| `SCAN:angle,distance\n` | Un point de scan TF-Luna (envoyé à chaque pas servo) |
| `SCAN_DONE\n` | Scan 180° terminé, servo revenu au centre |
| `DISTANCE:valeur\n` | Réponse à une mesure ponctuelle |
| `OK\n` | Commande exécutée avec succès |
| `BUSY\n` | ESP32 occupé — commande rejetée, Pi doit réessayer |
| `ORIENTATION:87.5\n` | Cap actuel en degrés |
| `ERROR:message\n` | Erreur lors de l'exécution |

Détails, pièges matériels (UART0 réservé au REPL côté ESP32, DTR/RTS côté Pi) et exemples : `docs/cours_03_communication.md`, `esp32/communication/README_pi_link.md`, `pi/communication/README_esp32_link.md`.

---

## 9. Structure des dossiers du projet

```
~/voiture/
├── docs/                            documentation technique et pédagogique
│
├── pi/                              tout le code Raspberry Pi (Python 3)
│   ├── __init__.py
│   ├── config.py                    constantes globales
│   │
│   ├── communication/
│   │   └── esp32_link.py            lecture/écriture USB série (/dev/ttyUSB0) + LEDs
│   │
│   ├── navigation/
│   │   ├── _geometrie.py            conversions de repères, régression, vecteurs
│   │   └── _odometrie.py            suivi de position et de cap
│   │
│   ├── vision/
│   │   ├── camera.py                capture caméra USB (OpenCV)
│   │   ├── capture.py
│   │   └── yolo_detector.py         inférence identification de forme (à écrire)
│   │
│   ├── bras/                        contrôle du bras (en reconstruction)
│   │
│   ├── atelier/                     modules à écrire par les participants
│   │
│   ├── mission/                     orchestration de la mission (en reconstruction)
│   │
│   └── leds/
│       └── status_leds.py           gestion LEDs GPIO (lgpio, 4 LEDs d'état)
│
├── esp32/                           tout le code ESP32 (MicroPython)
│   ├── main.py                      point d'entrée ESP32
│   ├── config.py
│   │
│   ├── drivers/
│   │   ├── tf_luna.py               lecture TF-Luna via UART1 (GPIO 4/16)
│   │   ├── servo.py                 contrôle servo scan PWM (GPIO 13)
│   │   ├── motors.py                contrôle moteurs DC via L293D (PWM)
│   │   ├── mpu6050.py               lecture IMU via I2C soft (GPIO 14/17)
│   │   ├── encodeur.py              comptage des encodeurs de roue
│   │   ├── deplacement.py           avancer/tourner précis, correction de trajectoire
│   │   └── arm.py                   contrôle bras complet (pince + bras + base)
│   │
│   └── communication/
│       └── pi_link.py               lecture/écriture USB série vers Pi (/dev/ttyUSB0)
│
├── tests/                           scripts de test individuels
│   ├── pi/
│   └── esp32/                       à exécuter depuis Thonny, sur l'ESP32
│
├── stl_objets/                      objets 3D imprimables à trier
│
├── requirements.txt                 dépendances Python Pi
├── .gitignore
└── README.md
```

---

## 10. Dépendances Python (Pi)

```
opencv-python  # capture caméra USB, traitement d'image, ArUco (cv2.aruco)
pyserial       # communication USB série avec ESP32
lgpio          # contrôle LEDs d'état (Pi 4/5 — remplace RPi.GPIO)
numpy
```

`ultralytics` (YOLO) reste pertinent pour l'identification de la forme d'un objet une fois le robot arrêté devant lui — c'est un problème indépendant de la navigation, non affecté par le passage TF-Luna → ArUco.

---

## 11. Points techniques clés

| Paramètre | Valeur | Description |
|---|---|---|
| `leds` | GPIO 17, 27, 23, 24 (Pi) | Bleue, Jaune, Verte, Rouge |
| `baudrate_USB` | 115200 | Vitesse communication Pi ↔ ESP32 via USB |
| `baudrate_TFLuna` | 115200 | Vitesse communication ESP32 ↔ TF-Luna |
| `port_USB_Pi` | /dev/ttyUSB0 | Port USB du Pi 5 pour communication ESP32 |
| `port_camera` | /dev/video0 | Port caméra USB |
| `portee_utile_TFLuna` | ~24 cm | Au-delà, le faisceau (monté bas) n'intercepte que le sol — voir section 2 |
| `arene` | 2m × 2m | Taille de l'arène |

---

*Document mis à jour dans le cadre du projet EEIA — Robot autonome de tri. La navigation par caméra + ArUco remplace le pipeline TF-Luna/A\*/interface web décrit dans les versions antérieures ; voir section 2.*
