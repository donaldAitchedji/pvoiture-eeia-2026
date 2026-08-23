# Cours 03 — Communication Pi ↔ ESP32

## Protocole, pièges et machine à états

Ce document traite du lien entre les deux cerveaux du robot. C'est la
partie qui nous a coûté le plus de temps de débogage, pour des raisons qui
n'ont rien à voir avec la difficulté du protocole lui-même — celui-ci est
simple. Les difficultés venaient de deux particularités matérielles qu'il
faut connaître pour ne pas y perdre des heures.

---

## Table des matières

1. [Le principe général](#1-le-principe-général)
2. [Le protocole](#2-le-protocole)
3. [Premier piège : l'UART0 de l'ESP32](#3-premier-piège--luart0-de-lesp32)
4. [Second piège : DTR et RTS côté Pi](#4-second-piège--dtr-et-rts-côté-pi)
5. [La lecture non bloquante](#5-la-lecture-non-bloquante)
6. [La machine à états côté ESP32](#6-la-machine-à-états-côté-esp32)
7. [La gestion des réessais côté Pi](#7-la-gestion-des-réessais-côté-pi)
8. [Le cas particulier du scan](#8-le-cas-particulier-du-scan)
9. [Diagnostic des pannes](#9-diagnostic-des-pannes)

---

## 1. Le principe général

Un seul câble USB relie le Pi à l'ESP32. Ce câble porte une liaison série
à 115200 bauds, et sert aussi à téléverser le code depuis Thonny.

```
        Raspberry Pi                        ESP32
        ────────────                        ─────
        esp32_link.py                       pi_link.py
             │                                   │
             │  "FORWARD:30\n"                   │
             ├──────────────────────────────────►│
             │                                   │ exécute avancer(30)
             │                                   │ ... 2 secondes ...
             │  "ORIENTATION:1.4\n"              │
             │◄──────────────────────────────────┤
             │  "OK\n"                           │
             │◄──────────────────────────────────┤
```

Le protocole est **textuel** : des chaînes de caractères terminées par
`\n`. Ce choix mérite d'être justifié, car un protocole binaire serait
plus compact et plus rapide.

Le texte est **lisible directement**. On peut brancher un terminal série
et voir ce qui circule, sans outil de décodage. Pendant le débogage, cela
change tout : on lit `FORWARD:30` et on comprend immédiatement.

Le texte est **facile à étendre**. Ajouter une commande ne demande aucune
renumérotation, aucun changement de structure.

Le débit est **largement suffisant**. À 115200 bauds, on transmet environ
11 000 caractères par seconde. Une commande fait une quinzaine de
caractères. Le protocole n'est jamais le facteur limitant — c'est
l'exécution physique qui prend du temps.

---

## 2. Le protocole

### 2.1 Les commandes du Pi vers l'ESP32

| Commande | Argument | Effet |
|---|---|---|
| `SCAN` | — | scan 0°–180°, puis retour du servo au centre |
| `FORWARD:30` | cm | avancer, mesuré par encodeurs |
| `BACKWARD:20` | cm | reculer |
| `ROTATE_RIGHT:90` | degrés | pivoter à droite |
| `ROTATE_LEFT:90` | degrés | pivoter à gauche |
| `GRAB` | — | fermer la pince |
| `RELEASE` | — | ouvrir la pince |
| `ARM_UP` | — | position repos |
| `ARM_DOWN` | — | position saisie |
| `ARM:120,90` | bras, pince | angles précis — pour le modèle RL |
| `BASE_LEFT` | — | base à gauche |
| `BASE_RIGHT` | — | base à droite |
| `BASE_CENTER` | — | base au centre |
| `STOP` | — | arrêt immédiat, prioritaire |
| `STATUS` | — | demander le cap actuel |

### 2.2 Les réponses de l'ESP32 vers le Pi

| Réponse | Signification |
|---|---|
| `READY` | ESP32 initialisé — émis une seule fois au démarrage |
| `SCAN:angle,distance` | un point de mesure |
| `SCAN_DONE` | scan terminé, servo recentré |
| `ORIENTATION:87.5` | cap en degrés |
| `OK` | commande exécutée **avec succès et terminée** |
| `BUSY` | commande refusée, ESP32 déjà occupé |
| `ERROR:message` | exception pendant l'exécution |

### 2.3 La règle du OK

C'est le point le plus important du protocole, et un choix de conception
qui a des conséquences partout.

**`OK` n'est pas un accusé de réception. Il signifie « l'action physique
est terminée ».**

```
Pi envoie "FORWARD:30"
    │
    │  ... l'ESP32 exécute le déplacement, 2 secondes ...
    │      pendant ce temps, aucune réponse
    │
    ▼
Pi reçoit "OK"  →  le robot a fini d'avancer
```

L'alternative aurait été d'envoyer `OK` dès la réception, puis un second
message à la fin. C'est plus complexe et n'apporte rien : le Pi n'a rien
d'utile à faire pendant que le robot avance.

La conséquence est qu'il faut des **timeouts généreux** côté Pi :

```python
avancer(30)          → timeout 30 s
tourner_droite(90)   → timeout 15 s
saisir()             → timeout 10 s
scanner()            → timeout 30 s entre deux points
```

Chaque timeout est dimensionné sur la durée physique maximale, multipliée
par environ trois pour absorber les cas dégradés — batterie faible, sol
adhérent, correction de trajectoire agressive.

### 2.4 Le format des arguments

```
Séparateur commande / argument   :   deux-points
Séparateur entre sous-arguments  :   virgule
```

```
FORWARD:30           → un argument
ARM:120,90           → deux arguments
SCAN:45,120          → deux valeurs dans une réponse
```

Le découpage utilise `split(':', 1)` avec une limite de 1 :

```python
def _parser_commande(commande):
    if ':' in commande:
        parties = commande.split(':', 1)
        return parties[0].strip(), parties[1].strip()
    return commande.strip(), None
```

La limite de 1 signifie « ne découpe qu'au premier deux-points ». Cela
permet à l'argument de contenir lui-même des deux-points sans casser le
parsing — utile si on ajoutait un jour une commande transportant du texte.

---

## 3. Premier piège : l'UART0 de l'ESP32

### 3.1 Ce qui ne fonctionne pas

L'approche naturelle est d'ouvrir le port série directement :

```python
from machine import UART
_uart = UART(0, baudrate=115200)
```

Résultat :

```
OSError: (-259, 'ESP_ERR_INVALID_STATE')
```

L'explication est que sur ESP32, le port USB est câblé sur **UART0**, qui
est déjà réservé par MicroPython pour deux usages : le REPL — la console
interactive de Thonny — et les flux standard `stdin` et `stdout`.

Tenter de l'instancier revient à demander une ressource déjà prise.

### 3.2 La fausse bonne solution

Il existe un moyen de libérer UART0 :

```python
import uos
uos.dupterm(None, 1)     # désactive le REPL
```

Techniquement, cela fonctionne. Mais l'inconvénient est rédhibitoire :
une fois cette ligne exécutée depuis `main.py`, **Thonny ne peut plus se
connecter**. On se retrouve verrouillé dehors, et il faut passer par le
bouton BOOT de la carte pour reflasher.

Pour un projet pédagogique où les participants modifieront le code en
permanence, c'est inacceptable. Nous avons donc écarté cette voie après
l'avoir essayée.

### 3.3 La bonne solution

MicroPython expose le même port USB à travers `sys.stdin` et
`sys.stdout`. On les utilise directement, sans toucher à l'UART.

```python
import sys

def _envoyer(message):
    sys.stdout.buffer.write((message + "\n").encode('utf-8'))
```

Deux détails importent.

**Pourquoi `.buffer` ?** L'attribut `.buffer` donne accès au flux en
**octets bruts**, sans passer par la couche texte du REPL qui peut
réencoder ou mettre en tampon. Côté Pi, pyserial lit des octets — on lui
envoie des octets.

**Pourquoi pas `flush()` ?** Cette méthode n'existe pas dans MicroPython.
L'appeler produit :

```
AttributeError: 'TextIOWrapper' object has no attribute 'flush'
```

L'écriture est directe, il n'y a rien à vider. C'est une différence avec
CPython qu'il faut avoir en tête.

### 3.4 Pourquoi `print()` ne convient pas

On pourrait penser utiliser `print()` :

```python
print("OK")           # NON
```

`print()` passe par la couche texte du REPL, qui peut ajouter des
caractères de contrôle, réencoder, ou différer l'envoi. Le résultat côté
Pi est imprévisible.

C'est pourquoi le driver utilise `sys.stdout.buffer.write()` pour le
protocole, et réserve `print()` aux messages de débogage locaux.

---

## 4. Second piège : DTR et RTS côté Pi

Celui-ci est le plus déroutant, car le symptôme ne suggère rien : le port
s'ouvre sans erreur, et pourtant aucune donnée n'arrive jamais.

### 4.1 Le mécanisme

Sur les cartes ESP32 équipées d'une puce CP2102 ou CH340, deux lignes de
contrôle du port série sont câblées sur des broches critiques du
microcontrôleur :

```
        DTR ──────────►  broche EN     (reset du microcontrôleur)
        RTS ──────────►  broche GPIO0  (sélection du mode de boot)
```

Ce câblage existe pour permettre à `esptool` de faire entrer la carte en
mode téléversement **automatiquement**, sans qu'on appuie sur les
boutons. C'est très pratique pour flasher.

C'est catastrophique pour communiquer.

### 4.2 Ce que fait pyserial par défaut

```python
serial.Serial('/dev/ttyUSB0', 115200)      # PIÈGE
```

Ce constructeur ouvre le port **et active DTR et RTS**. Sur l'ESP32, cela
déclenche exactement la séquence de mise en bootloader :

```
        ouverture du port
             │
             ├─► DTR activé → EN passe au niveau bas → reset
             ├─► RTS activé → GPIO0 au niveau bas    → mode téléversement
             │
             ▼
        L'ESP32 redémarre en attente de firmware.
        MicroPython ne s'exécute pas.
        main.py n'est jamais lancé.
        Le port est ouvert — mais il n'y a personne au bout.
```

### 4.3 La correction

Les propriétés `dtr` et `rts` doivent être mises à `False` **avant**
l'ouverture. Cela impose de construire l'objet vide, de le configurer,
puis de l'ouvrir explicitement :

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

Le constructeur en une ligne est donc **proscrit** dans ce projet. Il
n'offre aucune occasion de désactiver DTR et RTS à temps.

### 4.4 Les autres drapeaux

Trois options désactivent tout contrôle de flux.

`xonxoff = False` coupe le contrôle **logiciel**. Sans cela, les octets
`0x11` et `0x13` présents dans les données seraient interprétés comme des
ordres de pause et de reprise, et disparaîtraient du flux.

`rtscts = False` et `dsrdtr = False` coupent le contrôle **matériel**.
L'ESP32 ne gère pas ces lignes ; les laisser actives ferait attendre
pyserial un signal qui ne viendra jamais.

L'erreur noyau visible dans `dmesg` :

```
cp210x ttyUSB0: failed set request 0x12 status: -110
```

correspond à une tentative de configuration de flux que la puce refuse.
Elle est sans conséquence une fois ces trois drapeaux désactivés.

### 4.5 La séquence de connexion complète

```python
def connecter():
    led_systeme_attente()                 # LED bleue clignote

    # ... configuration et ouverture ...

    _serie.reset_input_buffer()           # vider les octets parasites
    time.sleep(DELAI_BOOT_S)              # 2 s de démarrage ESP32

    _envoyer('STATUS')                    # sollicitation de relance

    debut = time.time()
    while time.time() - debut < TIMEOUT_READY:      # 10 s
        ligne = _lire_ligne()

        if ligne == 'READY':
            led_systeme_pret()            # LED bleue fixe
            return

        # L'ESP32 tournait déjà : il ne renverra plus READY (déjà
        # envoyé et perdu avant notre connexion), mais sa réponse à
        # STATUS (OK ou ORIENTATION:) prouve qu'il est opérationnel.
        if ligne == 'OK' or (ligne and ligne.startswith('ORIENTATION:')):
            led_systeme_pret()
            return

        time.sleep(0.05)

    led_erreur()
    raise Exception("Timeout — ESP32 ne répond pas")
```

Chaque étape répond à un problème observé.

**`reset_input_buffer()`** vide le tampon du noyau. L'ouverture d'un port
laisse souvent des octets résiduels — restes d'une session antérieure, ou
bruit électrique au branchement. Les vider garantit que la première ligne
lue est une vraie réponse.

**Les 2 secondes d'attente** couvrent le démarrage de l'ESP32. Même avec
DTR et RTS désactivés, le simple branchement du câble peut provoquer un
reset, et l'ESP32 met 3 à 5 secondes à redémarrer complètement — boot
MicroPython, imports, recalibration éventuelle du bras, calibration du
MPU6050.

**L'envoi de `STATUS`** résout un cas fréquent : l'ESP32 tournait déjà
avant le lancement du script Python. Il a émis son `READY` il y a
plusieurs minutes, personne ne l'a lu, et il attend maintenant sagement
une commande sans plus rien réémettre. Sans sollicitation, le Pi
attendrait dix secondes puis déclarerait un échec sur un ESP32
parfaitement fonctionnel.

**Le timeout de 10 secondes** correspond au pire cas mesuré : premier
démarrage sans fichier `arm_etats.json`, donc recalibration complète du
bras — environ 3 secondes de mouvements progressifs — plus la calibration
du MPU6050 et le boot.

---

## 5. La lecture non bloquante

### 5.1 Le problème

`sys.stdin.read(1)` est **bloquant**. Appelé sans précaution, il fige le
programme jusqu'à réception d'un caractère. Le robot cesserait de
répondre.

### 5.2 uselect, l'équivalent de uart.any()

```python
import uselect

_poll = uselect.poll()
_poll.register(sys.stdin, uselect.POLLIN)
```

`_poll.poll(0)` avec un timeout de zéro retourne **immédiatement** : la
liste est non vide si un caractère attend, vide sinon. On ne lit que
lorsqu'on sait qu'il y a quelque chose.

### 5.3 L'accumulation caractère par caractère

Il n'existe pas de `readline()` non bloquant. On lit donc un caractère à
la fois et on accumule jusqu'au `\n` :

```python
_buffer = ''

def _lire_commande():
    global _buffer

    while _poll.poll(0):
        car = sys.stdin.read(1)
        if car is None:
            break
        if car == '\n':
            ligne  = _buffer.strip()
            _buffer = ''
            return ligne if ligne else None
        _buffer += car

    return None
```

Déroulé sur un exemple concret :

```
Le Pi envoie : "FORWARD:30\n"

Appel  1 → 'F'   → _buffer = "F"           → retourne None
Appel  2 → 'O'   → _buffer = "FO"          → retourne None
   ...
Appel 10 → '0'   → _buffer = "FORWARD:30"  → retourne None
Appel 11 → '\n'  → ligne complète           → retourne "FORWARD:30"
                   _buffer remis à ""
```

Le `while _poll.poll(0)` vide tout ce qui est disponible à chaque
passage. Si la commande complète est déjà arrivée dans le tampon série
matériel, elle est reconstituée en un seul appel.

**Conséquence à retenir** : `_lire_commande()` retourne `None` la plupart
du temps, et ce n'est pas une erreur. C'est le comportement normal quand
aucune ligne complète n'est disponible.

---

## 6. La machine à états côté ESP32

### 6.1 Le drapeau _occupe

L'ESP32 ne traite qu'une commande à la fois. Un simple booléen protège
contre les commandes concurrentes.

```
        ┌──────────────────────────────┐
        │      _occupe = False         │
        │      au repos, écoute        │
        └──────────┬───────────────────┘
                   │ commande reçue
                   ▼
        ┌──────────────────────────────┐
        │      _occupe = True          │
        │   _executer() en cours       │
        └──────────┬───────────────────┘
                   │
      ┌────────────┼────────────┐
      │            │            │
   succès      exception     STOP reçu
      │            │            │
      ▼            ▼            ▼
    'OK'      'ERROR:...'   arrêt + 'OK'
      │            │            │
      └────────────┴────────────┘
                   │ finally: _occupe = False
                   ▼
        ┌──────────────────────────────┐
        │      _occupe = False         │
        └──────────────────────────────┘
```

### 6.2 La boucle principale

```python
def demarrer():
    global _occupe

    _calibrer()
    _envoyer('READY')

    while True:
        commande = _lire_commande()

        if commande:
            nom, valeur = _parser_commande(commande)

            # STOP toujours prioritaire
            if nom == 'STOP':
                arreter()
                _occupe = False
                _envoyer('OK')

            # Occupé → refus
            elif _occupe:
                _envoyer('BUSY')

            # Exécution normale
            else:
                _occupe = True
                _executer(nom, valeur)

        time.sleep_ms(10)
```

Trois comportements, dans un ordre qui n'est pas anodin.

**`STOP` est testé en premier**, avant même la vérification de `_occupe`.
Le robot peut donc toujours être arrêté, y compris en plein déplacement.
C'est une mesure de sécurité : si le Pi détecte un obstacle imminent, il
ne doit pas attendre la fin du mouvement.

**Toute autre commande pendant une exécution reçoit `BUSY`.** L'ESP32 ne
met rien en file d'attente. Ce choix mérite justification : une file
aurait rendu le comportement moins prévisible — le Pi ne saurait pas
combien de commandes sont en attente ni quand elles s'exécuteraient. Avec
`BUSY`, le Pi garde le contrôle du rythme et réessaie lui-même.

**Le `sleep_ms(10)`** évite de saturer le processeur. À 100 Hz, la latence
de réaction reste imperceptible.

### 6.3 Le bloc finally

```python
def _executer(nom, valeur):
    global _occupe
    try:
        if nom == 'SCAN':
            scanner(_callback_scan)
            _envoyer('SCAN_DONE')
        # ... autres commandes ...
    except Exception as e:
        _envoyer("ERROR:{}".format(str(e)))
    finally:
        _occupe = False
```

Le `finally` s'exécute **quoi qu'il arrive** — succès, exception, ou
sortie anticipée par `return`.

Sans lui, une seule erreur laisserait `_occupe` à `True` pour toujours.
L'ESP32 répondrait `BUSY` à toutes les commandes suivantes, et seul un
reset matériel le débloquerait. C'est le genre de bug qui se manifeste une
fois sur cent et paraît inexplicable.

### 6.4 Les erreurs remontées au Pi

```python
except Exception as e:
    _envoyer("ERROR:{}".format(str(e)))
```

Le message inclut le texte de l'exception Python, ce qui aide énormément
au diagnostic depuis le Pi, sans rebrancher Thonny :

```
ERROR:could not convert string to float: 'abc'
    → FORWARD:abc — argument non numérique

ERROR:format attendu ARM:angle_bras,angle_pince
    → ARM:120 — un seul angle au lieu de deux

ERROR:commande inconnue - FORWARDS
    → faute de frappe
```

### 6.5 Les erreurs qui ne remontent pas

C'est un point de vigilance important. Certaines défaillances ne lèvent
aucune exception, donc l'ESP32 répond `OK` alors que rien ne s'est passé.

**Un encodeur défaillant.** `deplacement.avancer()` vérifie les capteurs
après 300 ms. Si le capteur ne compte pas, la fonction affiche un message
**local** et fait `return`. Aucune exception, donc `pi_link` envoie `OK`.
Le robot n'a pas bougé.

Le symptôme côté Pi est subtil : `OK` arrive anormalement vite. Un
`FORWARD:30` qui répond en 300 ms au lieu de 2 secondes signale
exactement ce problème.

**Un angle de bras hors limites.** `arm.py` applique un clamp et affiche
un avertissement, mais n'échoue pas. `ARM:250,90` applique 180° au bras.
C'est voulu — le modèle RL ne doit jamais casser le matériel — mais le Pi
n'est pas informé que sa valeur a été corrigée.

**Une mesure TF-Luna invalide.** Le point est simplement omis du scan. Si
l'environnement est très sombre, le scan renvoie beaucoup moins de points
que prévu, sans qu'aucune erreur ne soit signalée.

---

## 7. La gestion des réessais côté Pi

### 7.1 La fonction centrale

`_envoyer_commande()` est le cœur d'`esp32_link.py`. Toutes les fonctions
publiques y passent, sauf `scanner()` et `stop()`.

```python
def _envoyer_commande(commande, timeout_s=10):
    for essai in range(MAX_ESSAIS):
        _envoyer(commande)

        debut = time.time()
        while time.time() - debut < timeout_s:
            reponse = _attendre_reponse(timeout_s=1)

            if reponse is None:
                continue

            if reponse == 'OK':
                return True

            if reponse == 'BUSY':
                time.sleep(DELAI_BUSY_S)
                break                    # relancer la commande

            if reponse.startswith('ERROR'):
                led_erreur()
                return False

            # ORIENTATION: ou autre info → continuer d'attendre OK
        else:
            led_erreur()
            return False                 # timeout de la boucle interne

    led_erreur()
    return False
```

### 7.2 Pourquoi deux boucles imbriquées

La structure à deux niveaux résout un problème précis : **l'ESP32 envoie
plusieurs lignes pour une seule commande**.

```
Pi envoie   : "FORWARD:30"
ESP32 répond: "ORIENTATION:1.4"     ← information intermédiaire
              "OK"                   ← réponse conclusive
```

Une lecture unique récupérerait `ORIENTATION:1.4` et concluerait à une
réponse inattendue. La boucle interne continue de lire jusqu'à obtenir une
réponse **conclusive** — `OK`, `BUSY` ou `ERROR` — en ignorant les lignes
d'information.

Cette conception permet d'ajouter de nouveaux messages informatifs côté
ESP32 sans casser le client.

### 7.3 Le for/else de Python

```python
while time.time() - debut < timeout_s:
    ...
    if reponse == 'BUSY':
        break            # sort de la boucle → le else est sauté
else:
    # atteint uniquement si la boucle s'est terminée SANS break
    led_erreur()
    return False
```

La construction `while ... else` est peu courante en Python et mérite
d'être connue. Le bloc `else` s'exécute **si et seulement si** la boucle
s'est terminée normalement, sans `break`.

Ici, cela distingue deux situations très différentes : une sortie par
`break` signifie qu'on a reçu `BUSY` et qu'il faut réessayer ; une sortie
par épuisement du temps signifie un vrai timeout et un abandon.

Sans cette construction, il faudrait un drapeau booléen supplémentaire.

### 7.4 Le traitement de BUSY

`BUSY` signifie que l'ESP32 exécutait déjà autre chose. La commande n'a
pas été perdue : elle n'a simplement pas été acceptée. Le module attend
`DELAI_BUSY_S` — 0,5 seconde — et **renvoie la commande complète**.

Après `MAX_ESSAIS` tentatives, soit dix essais et cinq secondes d'attente
cumulée, l'échec est déclaré.

En pratique, `BUSY` ne devrait presque jamais apparaître si le code
appelant attend le retour de chaque fonction avant d'appeler la suivante.
C'est un filet de sécurité, pas un mécanisme de fonctionnement normal.

### 7.5 Les LEDs pilotées automatiquement

```python
def avancer(distance_cm):
    led_navigation_debut()                # LED verte clignote
    resultat = _envoyer_commande("FORWARD:{}".format(distance_cm),
                                  timeout_s=30)
    if resultat:
        led_navigation_fin()              # LED verte fixe
    return resultat
```

Le code appelant n'a rien à faire : les LEDs sont mises à jour au moment
exact où l'action commence et se termine.

Ce couplage garantit qu'elles ne mentent jamais. Une mise à jour manuelle
depuis le code applicatif risquerait de désynchroniser l'affichage de la
réalité — exactement ce qu'il faut éviter sur un système sans écran.

Un détail : `led_navigation_fin()` n'est appelée **que si** la commande a
réussi. En cas d'échec, la LED verte reste en clignotement et la rouge
s'allume — l'opérateur voit immédiatement qu'un mouvement s'est
interrompu.

---

## 8. Le cas particulier du scan

`scanner()` ne passe pas par `_envoyer_commande()`, pour deux raisons : la
réponse n'est pas un simple `OK`, et il y a environ 181 lignes à
collecter.

```python
def scanner():
    points = []
    led_scan_debut()
    _envoyer('SCAN')

    while True:
        ligne = _attendre_reponse(timeout_s=30)

        if ligne is None:                    # timeout
            led_erreur()
            break

        if ligne == 'SCAN_DONE':             # fin normale
            led_scan_fin()
            break

        if ligne.startswith('SCAN:'):        # un point
            try:
                _, donnees  = ligne.split(':', 1)
                angle, dist = donnees.split(',')
                points.append((float(angle), float(dist)))
            except (ValueError, IndexError):
                print("Point ignoré : {}".format(ligne))

    return points
```

### 8.1 Le format de retour

Une liste de couples, tous deux en `float` :

```python
[(0.0, 28.0), (1.0, 28.0), (2.0, 28.0), ..., (180.0, 32.0)]
```

C'est directement exploitable par `occupancy_grid.py` pour la conversion
en coordonnées cartésiennes.

### 8.2 Le nombre de points est variable

Il ne faut **jamais supposer 181 points**. Les mesures dont l'amplitude
sort de la plage valide sont écartées côté ESP32 et jamais transmises. Un
environnement sombre ou très réfléchissant réduit sensiblement le compte.

Toujours travailler sur `len(points)`.

### 8.3 La robustesse du parsing

Chaque ligne est parsée dans un `try / except` qui capture `ValueError` et
`IndexError`. Une ligne corrompue par un parasite électrique est affichée
puis ignorée, sans interrompre la collecte des 180 autres points.

C'est une application du principe : **une donnée douteuse est jetée, pas
devinée**.

### 8.4 Le timeout de 30 secondes

Ce timeout ne porte **pas** sur la durée totale du scan — environ
50 secondes — mais sur l'attente **entre deux lignes consécutives**.

Comme un point arrive toutes les 250 ms environ, trente secondes
constituent une marge très large qui ne se déclenche qu'en cas de blocage
réel de l'ESP32.

---

## 9. Diagnostic des pannes

### 9.1 Le port n'existe pas

```
SerialException: could not open port /dev/ttyUSB0
```

```bash
ls /dev/ttyUSB*                    # le port est-il présent ?
dmesg | tail -5                    # l'ESP32 est-il détecté ?
sudo usermod -a -G dialout $USER   # permissions — relancer la session
```

Dans `dmesg`, la ligne à chercher :

```
usb 3-1: cp210x converter now attached to ttyUSB0
```

### 9.2 Le port s'ouvre mais rien n'arrive

C'est le symptôme du reset en mode bootloader. Test de diagnostic
direct :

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

Si `READY` apparaît ici mais pas dans le module, comparer ligne à ligne la
configuration du port.

### 9.3 Timeout alors que Thonny voit l'ESP32

Thonny est probablement encore actif en arrière-plan et monopolise le
port :

```bash
ps aux | grep thonny
pkill -f thonny
```

Fermer la fenêtre de Thonny ne suffit pas toujours à libérer le port.

### 9.4 Le port disparaît en cours de session

```
SerialException: write failed: [Errno 5] Input/output error
```

Le périphérique USB a disparu. L'ESP32 a redémarré, presque toujours à
cause d'un **brownout** au démarrage des moteurs.

```bash
dmesg | tail -15
```

La présence de `USB disconnect` est sans ambiguïté. C'est un problème
d'**alimentation**, pas de logiciel — voir la section correspondante du
cours 01.

Le symptôme observé pendant notre développement :

```
Test 1 — STATUS         → OK
Test 2 — FORWARD 20cm   → OK
Test 3 — BACKWARD 20cm  → Errno 5
```

Deux commandes passent, la troisième échoue. C'est caractéristique : la
tension baisse progressivement et finit par franchir le seuil.

### 9.5 OK arrive trop vite

Un `FORWARD:30` qui répond en 300 ms au lieu de 2 secondes signale un
encodeur qui ne compte pas. `deplacement.avancer()` a détecté la panne,
abandonné, et retourné sans exception.

Rebrancher Thonny et lancer `tests/esp32/test_encodeur.py` pour
identifier le capteur en cause.

### 9.6 BUSY en permanence

Le drapeau `_occupe` est resté bloqué à `True`. En principe impossible
grâce au `finally`, sauf si le code a été modifié. Vérifier que le bloc
`finally: _occupe = False` est bien présent dans `_executer()`.

Un reset matériel débloque la situation.

---

## Ce qu'il faut retenir

**Le protocole est simple ; le matériel est piégeux.** Les deux journées
de débogage n'ont pas porté sur le format des messages mais sur l'UART0
réservé au REPL, et sur DTR/RTS qui redémarrent l'ESP32.

**`OK` signifie « terminé », pas « reçu ».** Ce choix simplifie la
logique côté Pi mais impose des timeouts généreux.

**Un seul accès à la fois, avec double garde.** Le drapeau `_occupe`
côté ESP32, les verrous côté Pi. La garde serveur est celle qui protège
réellement.

**Toute erreur remonte, sauf celles qui ne lèvent pas d'exception.** Il
faut connaître les trois cas identifiés — encodeur en panne, clamp
d'angle, mesure invalide — pour ne pas être trompé par un `OK`.

Le fichier suivant, `cours_04_cartographie.md`, traite de la géométrie :
conversion polaire, algorithme de Bresenham, dilatation, régression
linéaire des murs, et la construction du repère qui garantit que l'ordre
des poubelles ne change jamais.
