# `esp32_link.py` — Communication Raspberry Pi → ESP32

## Projet Robot Voiture EEIA 2026

Ce module est le **client** qui pilote l'ESP32 depuis le Raspberry Pi. Il
expose une API Python simple — `avancer(30)`, `scanner()`, `saisir()` — et
masque entièrement le protocole série, les timeouts, les réessais et la
gestion des LEDs d'état.

Aucun autre module du Pi ne doit ouvrir le port série. Tout passe par ici.

---

## Table des matières

1. [Position dans l'architecture](#1-position-dans-larchitecture)
2. [Le piège DTR/RTS — à lire absolument](#2-le-piège-dtrrts--à-lire-absolument)
3. [Séquence de connexion](#3-séquence-de-connexion)
4. [Mécanisme d'envoi et de réessai](#4-mécanisme-denvoi-et-de-réessai)
5. [Le cas particulier du scan](#5-le-cas-particulier-du-scan)
6. [Intégration des LEDs d'état](#6-intégration-des-leds-détat)
7. [Référence des fonctions](#7-référence-des-fonctions)
8. [Choix des timeouts](#8-choix-des-timeouts)
9. [Exemples d'utilisation](#9-exemples-dutilisation)
10. [Dépannage](#10-dépannage)

---

## 1. Position dans l'architecture

```
        main.py  /  motion_planner.py  /  arm_controller.py
                              │
                              │  appels Python simples
                              ▼
        ┌─────────────────────────────────────────────┐
        │             esp32_link.py                   │
        │  ┌───────────────────────────────────────┐  │
        │  │ connecter() / deconnecter()           │  │
        │  │ _envoyer() / _lire_ligne()            │  │
        │  │ _attendre_reponse()                   │  │
        │  │ _envoyer_commande()  ← cœur du module │  │
        │  │ avancer() scanner() saisir() ...      │  │
        │  └───────────────────────────────────────┘  │
        └──────────┬──────────────────────┬───────────┘
                   │                      │
          pyserial │                      │ status_leds.py
                   ▼                      ▼
          /dev/ttyUSB0              LEDs GPIO 17/27/23/24
                   │
                   ▼
                ESP32
```

Le module a deux responsabilités qui pourraient sembler séparées mais sont
volontairement réunies : parler à l'ESP32, et refléter l'état du système sur
les LEDs. Les regrouper garantit que les LEDs ne mentent jamais — elles sont
mises à jour au moment exact où l'action commence et se termine.

---

## 2. Le piège DTR/RTS — à lire absolument

C'est **la** difficulté de ce module. Sans cette précaution, rien ne
fonctionne, et le symptôme est trompeur : le port s'ouvre sans erreur, mais
aucune donnée n'arrive jamais.

### Le mécanisme

Sur les cartes ESP32 équipées d'une puce CP2102 ou CH340, les lignes de
contrôle du port série sont câblées sur des broches critiques :

```
    DTR ──────────► broche EN    (reset du microcontrôleur)
    RTS ──────────► broche GPIO0 (sélection du mode de boot)
```

Ce câblage existe pour permettre à `esptool` de faire entrer la carte en mode
téléversement automatiquement, sans appuyer sur les boutons. C'est pratique
pour flasher — et catastrophique pour communiquer.

Quand pyserial ouvre un port, il **active DTR et RTS par défaut**. Sur l'ESP32,
cela déclenche exactement la séquence de mise en mode bootloader :

```
serial.Serial('/dev/ttyUSB0', 115200)
        │
        ├─► DTR activé  → EN passe bas    → reset du chip
        ├─► RTS activé  → GPIO0 passe bas → mode téléversement
        │
        ▼
    L'ESP32 redémarre en attente de firmware.
    MicroPython ne s'exécute pas. main.py n'est jamais lancé.
    Le port est ouvert, mais il n'y a personne au bout.
```

### La solution

Les propriétés `dtr` et `rts` doivent être posées à `False` **avant**
d'appeler `open()`. Cela impose de construire l'objet `Serial` vide, de le
configurer, puis de l'ouvrir manuellement :

```python
_serie          = serial.Serial()      # non ouvert
_serie.port     = PORT_USB
_serie.baudrate = BAUDRATE
_serie.timeout  = TIMEOUT_S
_serie.xonxoff  = False
_serie.rtscts   = False
_serie.dsrdtr   = False
_serie.dtr      = False    # ← empêche le reset
_serie.rts      = False    # ← empêche le mode bootloader
_serie.open()              # ← ouverture seulement maintenant
```

Le constructeur en une ligne — `serial.Serial(port, baudrate)` — ouvre
immédiatement le port et **ne laisse aucune occasion** de désactiver DTR/RTS
à temps. C'est pourquoi cette forme est proscrite dans ce module.

### Les autres drapeaux

Trois options désactivent tout contrôle de flux :

`xonxoff = False` coupe le contrôle logiciel. Sans cela, les octets `0x11` et
`0x13` présents dans les données seraient interprétés comme des commandes de
pause et de reprise, et disparaîtraient du flux.

`rtscts = False` et `dsrdtr = False` coupent le contrôle matériel. L'ESP32 ne
gère pas ces lignes ; les laisser actives ferait attendre pyserial
indéfiniment un signal qui ne viendra jamais.

L'erreur noyau `cp210x ttyUSB0: failed set request 0x12 status: -110` visible
dans `dmesg` correspond à une tentative de configuration de flux que la puce
refuse. Elle est sans conséquence une fois ces trois drapeaux désactivés.

---

## 3. Séquence de connexion

```
connecter()
    │
    ├─► led_systeme_attente()        LED bleue clignote
    │
    ├─► construction de l'objet Serial, DTR/RTS désactivés
    ├─► _serie.open()
    ├─► _serie.reset_input_buffer()  vide les octets parasites
    │
    ├─► sleep(2 s)                   temps de démarrage ESP32
    │
    ├─► _envoyer('STATUS')           sollicitation de relance
    │
    ├─► boucle d'attente de READY, jusqu'à 10 s
    │        │
    │        ├─ READY reçu ────────► led_systeme_pret()   LED bleue fixe
    │        │                       return
    │        │
    │        ├─ OK / ORIENTATION: ─► ESP32 deja demarre (READY perdu
    │        │   reçu (reponse a       avant notre connexion) : sa
    │        │   STATUS)               reponse a STATUS suffit comme
    │        │                         preuve qu'il est operationnel
    │        │                       led_systeme_pret() ; return
    │        │
    │        └─ timeout ────────────► led_erreur()         LED rouge clignote
    │                                 raise Exception
    ▼
```

### Pourquoi `reset_input_buffer()`

L'ouverture d'un port série laisse souvent des octets résiduels dans le tampon
du noyau — restes d'une session précédente, ou bruit électrique lors du
branchement. Les vider garantit que la première ligne lue est bien une réponse
réelle de l'ESP32.

### Pourquoi les 2 secondes d'attente

Même avec DTR/RTS désactivés, le simple fait de connecter le câble USB peut
provoquer un reset. L'ESP32 met alors 3 à 5 secondes à redémarrer : boot
MicroPython, import des drivers, recalibration éventuelle du bras, calibration
du MPU6050. Lire immédiatement ne donnerait rien.

### Pourquoi envoyer `STATUS`

Cas fréquent : l'ESP32 tournait déjà avant que le script Python ne démarre. Il
a émis son `READY` il y a plusieurs minutes, et personne ne l'a lu. Il attend
maintenant sagement une commande, sans jamais rien réémettre.

Sans sollicitation, le Pi attendrait 10 secondes puis déclarerait un échec sur
un ESP32 parfaitement fonctionnel. L'envoi de `STATUS` provoque une réponse
immédiate qui débloque la situation.

### Pourquoi 10 secondes de timeout

C'est le pire cas mesuré : premier démarrage sans fichier `arm_etats.json`,
donc recalibration complète du bras (environ 3 s de mouvements progressifs),
plus la calibration du MPU6050 (1 s), plus le boot MicroPython et les imports.
Une valeur plus courte produirait des échecs aléatoires au premier lancement.

---

## 4. Mécanisme d'envoi et de réessai

`_envoyer_commande()` est le cœur du module. Toutes les fonctions publiques —
sauf `scanner()` et `stop()` — passent par elle.

```
_envoyer_commande('FORWARD:30', timeout_s=30)
    │
    └─► boucle externe : jusqu'à MAX_ESSAIS (10) tentatives
            │
            ├─► _envoyer('FORWARD:30')
            │
            └─► boucle interne : lecture jusqu'à timeout_s
                    │
                    ├─ 'OK'          ─────► return True
                    │
                    ├─ 'BUSY'        ─────► sleep(0.5 s)
                    │                        break → nouvelle tentative
                    │
                    ├─ 'ERROR:...'   ─────► led_erreur()
                    │                        return False
                    │
                    ├─ 'ORIENTATION:' ────► ignoré, on continue d'attendre
                    │
                    └─ None (timeout) ────► led_erreur()
                                             return False
```

### La double boucle

La structure à deux niveaux résout un problème précis : l'ESP32 envoie
plusieurs lignes pour une seule commande.

Pour `FORWARD:30`, il émet d'abord `ORIENTATION:1.4`, puis `OK`. Une lecture
unique récupérerait `ORIENTATION:1.4` et conclurait à une réponse inattendue.

La boucle interne continue de lire jusqu'à obtenir une réponse **conclusive** —
`OK`, `BUSY`, ou `ERROR` — en ignorant les lignes d'information intermédiaires.
Cette conception permet d'ajouter de nouveaux messages informatifs côté ESP32
sans casser le client.

### Le traitement de `BUSY`

`BUSY` signifie que l'ESP32 exécutait déjà autre chose. La commande n'a pas
été perdue : elle n'a simplement pas été acceptée. Le module attend
`DELAI_BUSY_S` (0,5 s) et **renvoie la commande complète**.

Après `MAX_ESSAIS` (10) tentatives infructueuses, soit 5 secondes d'attente
cumulée, l'échec est déclaré. En pratique, `BUSY` ne devrait presque jamais
apparaître si le code appelant attend le retour de chaque fonction avant
d'appeler la suivante.

### Le for/else

La boucle interne utilise la construction `for ... else` de Python, peu
courante mais adaptée ici :

```python
while time.time() - debut < timeout_s:
    ...
    if reponse == 'BUSY':
        break        # sort de la boucle → le else est sauté
else:
    # atteint uniquement si la boucle s'est terminée sans break
    # donc si timeout_s est écoulé
    led_erreur()
    return False
```

Le `else` distingue « sortie par `break` » — un `BUSY`, il faut réessayer — de
« sortie par épuisement du temps » — un vrai timeout, il faut abandonner.

---

## 5. Le cas particulier du scan

`scanner()` ne passe **pas** par `_envoyer_commande()`, pour deux raisons : la
réponse n'est pas un simple `OK`, et il y a environ 181 lignes à collecter.

```python
points = []
led_scan_debut()
_envoyer('SCAN')

while True:
    ligne = _attendre_reponse(timeout_s=30)

    if ligne is None:              # timeout
        led_erreur()
        break

    if ligne == 'SCAN_DONE':       # fin normale
        led_scan_fin()
        break

    if ligne.startswith('SCAN:'):  # un point de mesure
        _, donnees  = ligne.split(':', 1)
        angle, dist = donnees.split(',')
        points.append((float(angle), float(dist)))

return points
```

### Format de retour

Une liste de tuples `(angle_degres, distance_cm)`, tous deux en `float` :

```python
[(0.0, 28.0), (1.0, 28.0), (2.0, 28.0), ..., (180.0, 32.0)]
```

C'est le format directement exploitable par `occupancy_grid.py` pour la
conversion en coordonnées cartésiennes.

### Le nombre de points varie

Ne jamais supposer 181 points. Les mesures dont l'amplitude sort de la plage
`[100, 65534]` sont écartées côté ESP32 et jamais transmises. Un
environnement sombre ou très réfléchissant réduit sensiblement le nombre de
points. Toujours travailler sur `len(points)`.

### Robustesse du parsing

Chaque ligne est parsée dans un `try / except` qui capture `ValueError` et
`IndexError`. Une ligne corrompue par du bruit électrique est affichée puis
ignorée, sans interrompre la collecte des 180 autres points.

### Timeout de 30 secondes entre points

Le timeout ne porte pas sur la durée totale du scan — environ 50 secondes —
mais sur l'attente **entre deux lignes consécutives**. Comme un point arrive
toutes les 250 ms environ, 30 secondes constituent une marge très large qui ne
se déclenche qu'en cas de blocage réel de l'ESP32.

---

## 6. Intégration des LEDs d'état

Les LEDs sont pilotées automatiquement. Le code appelant n'a rien à faire.

| Fonction appelée | LED au début | LED à la fin |
|---|---|---|
| `connecter()` | bleue clignote | bleue fixe, ou rouge si échec |
| `scanner()` | jaune clignote | jaune fixe, ou rouge si timeout |
| `avancer()` `reculer()` | verte clignote | verte fixe |
| `tourner_droite()` `tourner_gauche()` | verte clignote | verte fixe |
| `stop()` | rouge fixe | — |
| toute erreur `ERROR:` ou timeout | — | rouge clignote |
| `deconnecter()` | — | toutes éteintes |

Les commandes du bras — `saisir()`, `bras_bas()`, `commander_bras_rl()` — ne
touchent pas aux LEDs. Elles sont brèves et interviennent typiquement au
milieu d'une phase de navigation ; éteindre la LED verte à ce moment
brouillerait la lecture de l'état global.

Note importante : `led_navigation_fin()` n'est appelée **que si la commande a
réussi**. En cas d'échec, la LED verte reste en clignotement et la LED rouge
s'allume — l'opérateur voit immédiatement qu'un mouvement s'est interrompu.

---

## 7. Référence des fonctions

### Connexion

#### `connecter()`

Ouvre le port, attend `READY`. Lève une exception si l'ESP32 ne répond pas.
À appeler une seule fois au démarrage, avant toute autre fonction.

#### `deconnecter()`

Ferme le port et éteint toutes les LEDs. À appeler en fin de programme,
idéalement via `atexit.register(deconnecter)` pour garantir l'exécution même
en cas de plantage.

### Cartographie

#### `scanner()`

Lance un scan 0° → 180° et retourne la liste des points `(angle, distance)`.
Le servo revient automatiquement à 90° à la fin. Durée : environ 50 secondes.

### Déplacement

Toutes retournent `True` en cas de succès, `False` sinon.

| Fonction | Effet | Timeout |
|---|---|---|
| `avancer(distance_cm)` | avance de N cm, mesuré par encodeurs | 30 s |
| `reculer(distance_cm)` | recule de N cm | 30 s |
| `tourner_droite(angle)` | pivote à droite de N degrés | 15 s |
| `tourner_gauche(angle)` | pivote à gauche de N degrés | 15 s |

### Bras robotique

| Fonction | Effet | Timeout |
|---|---|---|
| `saisir()` | ferme la pince | 10 s |
| `relacher()` | ouvre la pince | 10 s |
| `bras_haut()` | position repos — pince fermée, bras couché, base centrée | 15 s |
| `bras_bas()` | position saisie — pince ouverte, bras avancé | 15 s |
| `commander_bras_rl(bras, pince)` | angles précis, interface du modèle RL | 15 s |
| `base_gauche()` | oriente la base à gauche | 10 s |
| `base_droite()` | oriente la base à droite | 10 s |
| `base_centre()` | recentre la base | 10 s |

`commander_bras_rl()` accepte n'importe quelle valeur : le driver `arm.py`
côté ESP32 applique un clamping automatique aux limites physiques. Le modèle
RL ne peut donc pas endommager le matériel, mais il n'est pas informé quand sa
valeur a été corrigée.

### Contrôle

#### `stop()`

Arrêt immédiat. N'utilise pas le mécanisme de réessai — un arrêt d'urgence ne
doit pas attendre. Allume la LED rouge fixe. Timeout court de 3 secondes.

#### `statut()`

Retourne l'orientation actuelle en degrés (`float`) ou `None`. Utile pour
vérifier la connexion sans déclencher d'action physique.

---

## 8. Choix des timeouts

| Constante | Valeur | Raisonnement |
|---|---|---|
| `TIMEOUT_S` | 0,1 s | timeout de `readline()` — court, la boucle repasse vite |
| `DELAI_BUSY_S` | 0,5 s | laisse à l'ESP32 le temps de finir une action courte |
| `MAX_ESSAIS` | 10 | 5 s cumulées — au-delà, il y a un vrai problème |
| `DELAI_BOOT_S` | 2 s | démarrage MicroPython et imports |
| `TIMEOUT_READY` | 10 s | pire cas avec recalibration du bras |

Les timeouts par commande sont dimensionnés sur la durée physique maximale
plus une marge d'environ trois fois.

Un `FORWARD:100` à la vitesse mesurée d'environ 18 cm/s prend 5,5 secondes.
Le timeout de 30 s couvre largement les cas dégradés — batterie faible, sol
adhérent, correction de trajectoire agressive.

Une rotation de 180° au pire prend 3 à 4 secondes ; 15 s suffisent.

Le scan est le seul cas où le timeout porte sur l'intervalle entre deux
messages plutôt que sur la durée totale.

---

## 9. Exemples d'utilisation

### Séquence minimale

```python
from pi.communication.esp32_link import connecter, deconnecter, avancer

connecter()
avancer(30)
deconnecter()
```

### Avec vérification systématique

```python
from pi.communication.esp32_link import (
    connecter, deconnecter, avancer, tourner_droite, stop
)

connecter()

try:
    if not avancer(50):
        print("Déplacement échoué — arrêt")
        stop()
    elif not tourner_droite(90):
        print("Rotation échouée — arrêt")
        stop()
finally:
    deconnecter()
```

### Scan et analyse

```python
from pi.communication.esp32_link import connecter, deconnecter, scanner

connecter()
points = scanner()
deconnecter()

print("{} points collectés".format(len(points)))

for angle, distance in points:
    if distance < 50:
        print("Obstacle proche à {}° — {} cm".format(angle, distance))
```

### Séquence complète de collecte

```python
from pi.communication.esp32_link import (
    connecter, deconnecter, avancer,
    bras_bas, saisir, bras_haut,
    base_droite, relacher, base_centre
)

connecter()

avancer(40)      # se placer devant l'objet
bras_bas()       # descendre le bras, pince ouverte
saisir()         # fermer la pince
bras_haut()      # relever
base_droite()    # orienter vers la poubelle
relacher()       # déposer
base_centre()    # remettre au neutre

deconnecter()
```

### Boucle de contrôle du modèle RL

```python
from pi.communication.esp32_link import connecter, commander_bras_rl

connecter()

for etape in range(50):
    angle_bras, angle_pince = agent_rl.predire(observation)
    commander_bras_rl(angle_bras, angle_pince)
    observation = capturer_observation()
```

---

## 10. Dépannage

### `SerialException: could not open port /dev/ttyUSB0`

Le port n'existe pas ou n'est pas accessible.

```bash
ls /dev/ttyUSB*                    # le port est-il présent ?
dmesg | tail -5                    # l'ESP32 est-il détecté ?
sudo usermod -a -G dialout $USER   # permissions — puis relancer la session
```

### `SerialException: write failed: [Errno 5] Input/output error`

Le périphérique USB a disparu en cours de session. L'ESP32 a redémarré, presque
toujours à cause d'un brownout au démarrage des moteurs.

Confirmez avec `dmesg | tail -15` — la présence de `USB disconnect` est sans
ambiguïté. C'est un problème d'alimentation, pas de logiciel.

### Timeout sur `READY` alors que Thonny voit bien l'ESP32

Thonny est probablement encore actif en arrière-plan et monopolise le port :

```bash
ps aux | grep thonny
pkill -f thonny
```

Si le problème persiste, c'est DTR/RTS. Vérifiez que `dtr = False` et
`rts = False` sont bien posés **avant** `open()` dans `connecter()`.

### Le port s'ouvre mais aucune donnée n'arrive

Symptôme classique du reset en mode bootloader. Test de diagnostic direct :

```bash
python3 -c "
import serial, time
s = serial.Serial()
s.port='/dev/ttyUSB0'; s.baudrate=115200; s.timeout=1
s.dtr=False; s.rts=False
s.open()
time.sleep(8)
for _ in range(30):
    l = s.readline()
    if l: print('Reçu :', l)
s.close()
"
```

Si `READY` apparaît ici mais pas dans le module, comparez ligne à ligne la
configuration du port.

### `OK` arrive anormalement vite sur un déplacement

Un encodeur ne compte pas. `deplacement.avancer()` détecte la panne après
300 ms, abandonne le mouvement et retourne — sans lever d'exception, donc
`pi_link` renvoie `OK`. Le robot n'a pas bougé.

Rebranchez Thonny et lancez `tests/esp32/test_encodeur.py` pour identifier le
capteur en cause.

### Le scan renvoie beaucoup moins de 181 points

Les mesures hors plage d'amplitude sont écartées. Causes fréquentes : surfaces
sombres qui absorbent l'infrarouge, objets à moins de 20 cm — sous la portée
minimale du TF-Luna, objets au-delà de 8 m, surfaces très réfléchissantes qui
saturent le capteur.

Un scan en espace ouvert renvoie naturellement moins de points qu'un scan dans
une arène fermée.

---

*Documentation rédigée dans le cadre du projet Robot Voiture EEIA 2026*
