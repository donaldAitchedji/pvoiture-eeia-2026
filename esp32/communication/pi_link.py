# pi_link.py
# Communication USB serie avec le Raspberry Pi
# Projet Robot Voiture EEIA 2026
#
# Sur ESP32, l'UART0 est reserve au REPL MicroPython et a stdio.
# On ne peut pas l'instancier via UART(0) sans se verrouiller dehors.
# La methode correcte est d'utiliser sys.stdin / sys.stdout.buffer,
# qui pointent vers le meme port USB, avec uselect pour une lecture
# non bloquante (equivalent de uart.any()).
#
# Protocole :
#   Reception : commandes texte terminees par \n
#   Envoi     : reponses texte terminees par \n
#
# Regles :
#   - OK envoye APRES execution complete
#   - BUSY si une commande est deja en cours
#   - STOP toujours prioritaire
#   - ARM:angle_bras,angle_pince pour le modele RL
#   - DISTANCE / DISTANCE:angle pour une mesure ponctuelle
# ─────────────────────────────────────────────────────────────────

import sys
import uselect
import time

from drivers.deplacement import (
    calibrer        as _calibrer,
    avancer,
    reculer,
    tourner_droite,
    tourner_gauche,
    arreter,
    lire_orientation
)
from drivers.arm import (
    fermer_pince,
    ouvrir_pince,
    position_saisie,
    position_repos,
    orienter_base_gauche,
    orienter_base_droite,
    orienter_base_centre,
    bouger_bras,
    bouger_pince
)
from drivers import servo
from drivers.servo   import scanner
from drivers.tf_luna import lire_distance_stable

# ─────────────────────────────────────────
# Polling non bloquant sur stdin (USB)
#
# uselect.poll() permet de verifier si des donnees sont
# disponibles avant de lire — sans cette verification,
# sys.stdin.read() bloquerait le programme jusqu'a
# reception d'un caractere.
# ─────────────────────────────────────────
_poll = uselect.poll()
_poll.register(sys.stdin, uselect.POLLIN)

# ─────────────────────────────────────────
# Angle de repos du servo de scan
# ─────────────────────────────────────────
ANGLE_CENTRE  = 90
DELAI_SERVO_MS = 400      # temps pour que le servo atteigne sa cible

# ─────────────────────────────────────────
# Etat interne
# ─────────────────────────────────────────
_occupe = False   # True si une commande est en cours d'execution
_buffer = ''      # accumulation des caracteres jusqu'au \n

# ─────────────────────────────────────────
# Fonctions de communication
# ─────────────────────────────────────────

def _envoyer(message):
    """
    Envoie un message au Pi via sys.stdout.buffer (USB brut).

    L'ecriture en buffer (bytes) plutot qu'en texte evite tout
    formatage ou mise en tampon par la couche REPL.

    Parametre :
      message : str — message a envoyer (le \n est ajoute)
    """
    sys.stdout.buffer.write((message + "\n").encode('utf-8'))

def _lire_commande():
    """
    Lit une commande de facon non bloquante, caractere par caractere.

    Principe :
      1. _poll.poll(0) verifie sans attendre si un caractere est dispo
      2. On accumule les caracteres dans _buffer
      3. Des qu'on recoit \n, on retourne la ligne complete

    Retourne la commande sans \n, ou None si aucune ligne complete
    n'est disponible pour l'instant.
    """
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

def _parser_commande(commande):
    """
    Separe une commande en (nom, valeur).

    Exemples :
      'FORWARD:30'  → ('FORWARD', '30')
      'ARM:120,90'  → ('ARM', '120,90')
      'DISTANCE:45' → ('DISTANCE', '45')
      'SCAN'        → ('SCAN', None)
      'STOP'        → ('STOP', None)
    """
    if ':' in commande:
        parties = commande.split(':', 1)
        return parties[0].strip(), parties[1].strip()
    return commande.strip(), None

# ─────────────────────────────────────────
# Callback scan
# ─────────────────────────────────────────

def _callback_scan(angle):
    """
    Appele par scanner() a chaque pas du servo.
    Lit la distance TF-Luna stabilisee et envoie le point au Pi.

    Format envoye : SCAN:angle,distance
    Les mesures invalides (amplitude hors plage) sont ignorees.
    """
    distance = lire_distance_stable()
    if distance != -1:
        _envoyer("SCAN:{},{}".format(angle, distance))

# ─────────────────────────────────────────
# Mesure ponctuelle
# ─────────────────────────────────────────

def _mesurer(angle=None):
    """
    Mesure la distance frontale.

    Si un angle est fourni, oriente d'abord le servo, mesure,
    puis revient au centre. Sinon, mesure a l'orientation courante.

    Bien plus rapide qu'un scan complet — moins d'une seconde
    contre cinquante. Utilise pour :
      - la surveillance d'obstacle pendant les deplacements
      - l'approche fine devant un objet
      - le recalage partiel sur le mur

    Retourne la distance en cm, ou -1 si la mesure est invalide.
    """
    if angle is not None:
        servo.aller_a(angle)
        time.sleep_ms(DELAI_SERVO_MS)
        mesure = lire_distance_stable()
        servo.aller_a(ANGLE_CENTRE)
        time.sleep_ms(200)
        return mesure

    return lire_distance_stable()

# ─────────────────────────────────────────
# Dispatcher des commandes
# ─────────────────────────────────────────

def _executer(nom, valeur):
    """
    Execute une commande recue du Pi puis envoie la reponse.

    OK est envoye APRES execution complete de la commande.
    En cas d'exception, ERROR:message est envoye a la place.
    _occupe est remis a False dans tous les cas (finally).

    Parametres :
      nom    : str — nom de la commande (ex: 'FORWARD')
      valeur : str — valeur associee ou None (ex: '30')
    """
    global _occupe

    try:
        # ── Scan cartographie ──
        if nom == 'SCAN':
            scanner(_callback_scan)
            _envoyer('SCAN_DONE')

        # ── Mesure ponctuelle du telemetre ──
        elif nom == 'DISTANCE':
            if valeur is not None:
                mesure = _mesurer(float(valeur))
            else:
                mesure = _mesurer()
            _envoyer("DISTANCE:{}".format(mesure))
            _envoyer('OK')

        # ── Orientation du servo, sans mesure ──
        #
        # Contrairement a DISTANCE, le servo RESTE a l'angle
        # demande. Utilise pour le balayage camera : on oriente,
        # on photographie depuis le Pi, on passe a l'angle suivant.
        elif nom == 'SERVO':
            if valeur is None:
                _envoyer('ERROR:angle attendu, format SERVO:90')
                return
            angle = float(valeur)
            servo.aller_a(angle)
            time.sleep_ms(DELAI_SERVO_MS)
            _envoyer('OK')

        # ── Deplacements ──
        elif nom == 'FORWARD':
            avancer(float(valeur))
            _envoyer("ORIENTATION:{:.1f}".format(lire_orientation()))
            _envoyer('OK')

        elif nom == 'BACKWARD':
            reculer(float(valeur))
            _envoyer("ORIENTATION:{:.1f}".format(lire_orientation()))
            _envoyer('OK')

        elif nom == 'ROTATE_RIGHT':
            tourner_droite(float(valeur))
            _envoyer("ORIENTATION:{:.1f}".format(lire_orientation()))
            _envoyer('OK')

        elif nom == 'ROTATE_LEFT':
            tourner_gauche(float(valeur))
            _envoyer("ORIENTATION:{:.1f}".format(lire_orientation()))
            _envoyer('OK')

        # ── Bras : commandes predefinies ──
        elif nom == 'GRAB':
            fermer_pince()
            _envoyer('OK')

        elif nom == 'RELEASE':
            ouvrir_pince()
            _envoyer('OK')

        elif nom == 'ARM_UP':
            position_repos()
            _envoyer('OK')

        elif nom == 'ARM_DOWN':
            position_saisie()
            _envoyer('OK')

        # ── Bras : commande RL (angles precis) ──
        elif nom == 'ARM':
            parties = valeur.split(',') if valeur else []
            if len(parties) != 2:
                _envoyer('ERROR:format attendu ARM:angle_bras,angle_pince')
                return
            bouger_bras(float(parties[0]))
            bouger_pince(float(parties[1]))
            _envoyer('OK')

        # ── Base du bras ──
        elif nom == 'BASE_LEFT':
            orienter_base_gauche()
            _envoyer('OK')

        elif nom == 'BASE_RIGHT':
            orienter_base_droite()
            _envoyer('OK')

        elif nom == 'BASE_CENTER':
            orienter_base_centre()
            _envoyer('OK')

        # ── Arret ──
        elif nom == 'STOP':
            arreter()
            _envoyer('OK')

        # ── Etat systeme ──
        elif nom == 'STATUS':
            _envoyer("ORIENTATION:{:.1f}".format(lire_orientation()))
            _envoyer('OK')

        # ── Commande inconnue ──
        else:
            _envoyer("ERROR:commande inconnue - {}".format(nom))

    except Exception as e:
        _envoyer("ERROR:{}".format(str(e)))

    finally:
        _occupe = False

# ─────────────────────────────────────────
# Boucle principale
# ─────────────────────────────────────────

def demarrer():
    """
    Initialise le systeme et demarre la boucle de reception.

    Sequence :
      1. Calibration MPU6050 (~1s, robot immobile)
      2. Envoi de READY au Pi
      3. Boucle infinie : lecture → dispatch → execution

    Regles de la boucle :
      - STOP est traite en priorite, meme si _occupe est True
      - Toute autre commande recue pendant une execution → BUSY
    """
    global _occupe

    _calibrer()
    _envoyer('READY')

    while True:
        commande = _lire_commande()

        if commande:
            nom, valeur = _parser_commande(commande)

            # STOP toujours prioritaire — arret immediat
            if nom == 'STOP':
                arreter()
                _occupe = False
                _envoyer('OK')

            # Occupe → rejet, le Pi reessaiera
            elif _occupe:
                _envoyer('BUSY')

            # Execution normale
            else:
                _occupe = True
                _executer(nom, valeur)

        time.sleep_ms(10)
