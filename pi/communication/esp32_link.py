# esp32_link.py
# Communication USB serie avec l'ESP32
# Projet Robot Voiture EEIA 2026
#
# POINT CRITIQUE — DTR / RTS :
#   Sur les cartes ESP32 equipees d'un CP2102 ou CH340, les lignes
#   DTR et RTS du port serie sont cablees sur les broches EN (reset)
#   et GPIO0 (boot). Si pyserial les active a l'ouverture du port —
#   ce qu'il fait par defaut — l'ESP32 redemarre en mode bootloader
#   et n'execute plus aucun code : aucune donnee n'est jamais recue.
#   On les force donc a False AVANT d'ouvrir le port.
#
# Protocole :
#   Envoi     : commandes texte terminees par \n
#   Reception : reponses texte terminees par \n
#
# Regles :
#   - Attente de OK apres chaque commande (sauf SCAN)
#   - BUSY → reessai automatique apres DELAI_BUSY_S
#   - Timeout adapte a chaque type de commande
#
# LEDs d'etat gerees automatiquement :
#   LED 1 Bleue → connexion  |  LED 2 Jaune → scan
#   LED 3 Verte → navigation |  LED 4 Rouge → erreur
# ─────────────────────────────────────────────────────────────────

import os
import serial
import sys
import time

# Rend le fichier executable directement (python3 pi/communication/esp32_link.py),
# sans rien changer quand il est importe normalement comme pi.communication.esp32_link
# (__package__ est alors deja defini, ce bloc ne fait rien).
if __name__ == '__main__' and __package__ in (None, ''):
    sys.path.insert(0, os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..')))

from pi.leds.status_leds import (
    led_systeme_attente,
    led_systeme_pret,
    led_scan_debut,
    led_scan_fin,
    led_navigation_debut,
    led_navigation_fin,
    led_erreur,
    led_arret_urgence,
    toutes_eteintes
)

# ─────────────────────────────────────────
# Configuration
# ─────────────────────────────────────────
PORT_USB       = '/dev/ttyUSB0'
BAUDRATE       = 115200
TIMEOUT_S      = 0.1   # timeout lecture serie
DELAI_BUSY_S   = 0.5   # delai avant reessai si BUSY
MAX_ESSAIS     = 10    # nombre maximum de reessais si BUSY
DELAI_BOOT_S   = 2     # temps de demarrage de l'ESP32
TIMEOUT_READY  = 10    # attente max de READY (calibration MPU incluse)

# ─────────────────────────────────────────
# Connexion serie
# ─────────────────────────────────────────
_serie = None


def connecter():
    """
    Ouvre la connexion USB serie avec l'ESP32 et attend READY.

    DTR et RTS sont desactives AVANT l'ouverture du port pour
    empecher le reset automatique de l'ESP32 (voir en-tete).

    LED 1 clignote pendant l'attente, devient fixe quand pret.
    Leve une exception si l'ESP32 ne repond pas dans le delai.
    """
    global _serie

    print("[ESP32_LINK] Connexion sur {}...".format(PORT_USB))
    led_systeme_attente()

    _serie          = serial.Serial()
    _serie.port     = PORT_USB
    _serie.baudrate = BAUDRATE
    _serie.timeout  = TIMEOUT_S
    _serie.xonxoff  = False   # pas de controle de flux logiciel
    _serie.rtscts   = False   # pas de controle de flux materiel
    _serie.dsrdtr   = False   # pas de controle DSR/DTR
    _serie.dtr      = False   # ← empeche le reset de l'ESP32
    _serie.rts      = False   # ← empeche l'entree en bootloader
    _serie.open()

    _serie.reset_input_buffer()
    time.sleep(DELAI_BOOT_S)

    # Si l'ESP32 tournait deja, il a envoye READY avant notre
    # connexion — on le sollicite pour obtenir une reponse.
    _envoyer('STATUS')

    print("[ESP32_LINK] Attente de READY...")
    debut = time.time()
    while time.time() - debut < TIMEOUT_READY:
        ligne = _lire_ligne()

        if ligne == 'READY':
            led_systeme_pret()
            print("[ESP32_LINK] ESP32 pret !")
            return

        # L'ESP32 tournait deja : il ne renverra plus jamais READY
        # (deja envoye et perdu avant notre connexion), mais il vient
        # de repondre a notre STATUS — c'est la preuve qu'il est
        # operationnel. Sans ce cas, on attendrait ici les 10s pour
        # rien et connecter() echouerait alors que tout fonctionne.
        if ligne == 'OK' or (ligne and ligne.startswith('ORIENTATION:')):
            led_systeme_pret()
            print("[ESP32_LINK] ESP32 deja pret (reponse a STATUS) !")
            return

        time.sleep(0.05)

    led_erreur()
    raise Exception("[ESP32_LINK] Timeout — ESP32 ne repond pas")


def deconnecter():
    """Ferme la connexion serie et eteint toutes les LEDs."""
    global _serie
    if _serie and _serie.is_open:
        _serie.close()
    toutes_eteintes()
    print("[ESP32_LINK] Deconnecte")


# ─────────────────────────────────────────
# Fonctions internes
# ─────────────────────────────────────────

def _envoyer(message):
    """
    Envoie un message a l'ESP32 (le \n est ajoute automatiquement).
    """
    _serie.write((message + "\n").encode('utf-8'))
    _serie.flush()


def _lire_ligne():
    """
    Lit une ligne depuis le buffer serie.
    Retourne la ligne decodee sans \n, ou None si rien a lire.
    """
    ligne = _serie.readline()
    if ligne:
        try:
            return ligne.decode('utf-8').strip()
        except UnicodeDecodeError:
            return None
    return None


def _attendre_reponse(timeout_s=10):
    """
    Attend une reponse de l'ESP32 jusqu'au timeout.

    Parametre :
      timeout_s : float — duree maximale d'attente en secondes

    Retourne la reponse recue, ou None si timeout.
    """
    debut = time.time()
    while time.time() - debut < timeout_s:
        ligne = _lire_ligne()
        if ligne:
            return ligne
        time.sleep(0.01)
    return None


def _envoyer_commande(commande, timeout_s=10):
    """
    Envoie une commande et attend OK, en gerant les reessais.

    Comportement selon la reponse :
      OK     → succes, retourne True
      BUSY   → attend DELAI_BUSY_S et reessaie (max MAX_ESSAIS)
      ERROR  → echec, allume la LED rouge, retourne False
      None   → timeout, allume la LED rouge, retourne False

    Les lignes ORIENTATION: recues en amont de OK sont ignorees.

    Parametres :
      commande  : str — commande a envoyer
      timeout_s : float — timeout d'attente de la reponse

    Retourne True si OK recu, False sinon.
    """
    for essai in range(MAX_ESSAIS):
        _envoyer(commande)

        # L'ESP32 peut envoyer ORIENTATION: avant OK — on boucle
        # jusqu'a obtenir une reponse conclusive.
        debut = time.time()
        while time.time() - debut < timeout_s:
            reponse = _attendre_reponse(timeout_s=1)

            if reponse is None:
                continue

            if reponse == 'OK':
                return True

            if reponse == 'BUSY':
                print("[ESP32_LINK] BUSY — reessai {}/{}".format(
                    essai + 1, MAX_ESSAIS))
                time.sleep(DELAI_BUSY_S)
                break   # sortir pour relancer la commande

            if reponse.startswith('ERROR'):
                print("[ESP32_LINK] Erreur ESP32 : {}".format(reponse))
                led_erreur()
                return False

            # ORIENTATION: ou autre info → on continue d'attendre OK
        else:
            # timeout de la boucle interne
            print("[ESP32_LINK] Timeout sur : {}".format(commande))
            led_erreur()
            return False

    print("[ESP32_LINK] Echec apres {} essais".format(MAX_ESSAIS))
    led_erreur()
    return False


def _attendre_distance(timeout_s):
    """
    Attend une reponse DISTANCE: et retourne la valeur.

    Les lignes intermediaires — notamment OK — sont ignorees
    jusqu'a obtenir la mesure.

    Retourne la distance en cm, ou None si invalide ou timeout.
    """
    debut = time.time()
    while time.time() - debut < timeout_s:
        reponse = _attendre_reponse(timeout_s=1)

        if reponse is None:
            continue

        if reponse.startswith('DISTANCE:'):
            try:
                valeur = float(reponse.split(':')[1])
                return None if valeur < 0 else valeur
            except (ValueError, IndexError):
                return None

        if reponse.startswith('ERROR'):
            return None

    return None


# ─────────────────────────────────────────
# Commandes — Cartographie
# ─────────────────────────────────────────

def scanner():
    """
    Lance le scan TF-Luna de 0 a 180 degres et collecte tous
    les points.

    Le servo revient automatiquement au centre apres le scan.
    LED 2 clignote pendant le scan, devient fixe a la fin.

    Retourne une liste de tuples (angle_degres, distance_cm).
    """
    points = []
    led_scan_debut()
    _envoyer('SCAN')

    print("[ESP32_LINK] Scan en cours...")
    while True:
        ligne = _attendre_reponse(timeout_s=30)

        if ligne is None:
            print("[ESP32_LINK] Timeout scan")
            led_erreur()
            break

        if ligne == 'SCAN_DONE':
            led_scan_fin()
            print("[ESP32_LINK] Scan termine — {} points".format(len(points)))
            break

        if ligne.startswith('SCAN:'):
            try:
                _, donnees  = ligne.split(':', 1)
                angle, dist = donnees.split(',')
                points.append((float(angle), float(dist)))
            except (ValueError, IndexError):
                print("[ESP32_LINK] Point ignore : {}".format(ligne))

    return points


def distance_frontale():
    """
    Mesure ponctuelle du telemetre, a l'orientation courante
    du servo.

    Rapide — moins d'une seconde — contrairement a un scan
    complet. Utilisee pour la surveillance d'obstacle pendant
    les deplacements et pour l'approche fine.

    Retourne la distance en centimetres, ou None si la mesure
    est invalide.
    """
    _envoyer('DISTANCE')
    return _attendre_distance(timeout_s=5)


def distance_a_angle(angle_deg):
    """
    Oriente le servo puis mesure.

    Le servo revient automatiquement au centre apres la mesure.
    Utilisee pour le recalage partiel : viser le mur, mesurer,
    corriger.

    Parametre :
      angle_deg : angle du servo, entre 0 et 180

    Retourne la distance en centimetres, ou None.
    """
    _envoyer('DISTANCE:{}'.format(angle_deg))
    return _attendre_distance(timeout_s=8)


def orienter_servo(angle_deg):
    """
    Oriente le servo de scan et l'y laisse.

    Contrairement a distance_a_angle(), le servo ne revient pas
    au centre : il reste a l'angle demande jusqu'au prochain
    ordre. C'est ce qu'il faut pour le balayage camera, ou l'on
    photographie depuis le Pi entre deux orientations.

    Parametre :
      angle_deg : angle du servo, entre 0 et 180

    Retourne True si succes, False sinon.
    """
    return _envoyer_commande('SERVO:{}'.format(angle_deg), timeout_s=8)


# ─────────────────────────────────────────
# Commandes — Deplacement
# ─────────────────────────────────────────

def avancer(distance_cm):
    """
    Fait avancer le robot de distance_cm centimetres.
    LED 3 clignote pendant le deplacement.
    Retourne True si succes, False sinon.
    """
    led_navigation_debut()
    resultat = _envoyer_commande("FORWARD:{}".format(distance_cm), timeout_s=30)
    if resultat:
        led_navigation_fin()
    return resultat


def reculer(distance_cm):
    """
    Fait reculer le robot de distance_cm centimetres.
    LED 3 clignote pendant le deplacement.
    Retourne True si succes, False sinon.
    """
    led_navigation_debut()
    resultat = _envoyer_commande("BACKWARD:{}".format(distance_cm), timeout_s=30)
    if resultat:
        led_navigation_fin()
    return resultat


def tourner_droite(angle):
    """
    Fait tourner le robot a droite de angle degres.
    LED 3 clignote pendant la rotation.
    Retourne True si succes, False sinon.
    """
    led_navigation_debut()
    resultat = _envoyer_commande("ROTATE_RIGHT:{}".format(angle), timeout_s=15)
    if resultat:
        led_navigation_fin()
    return resultat


def tourner_gauche(angle):
    """
    Fait tourner le robot a gauche de angle degres.
    LED 3 clignote pendant la rotation.
    Retourne True si succes, False sinon.
    """
    led_navigation_debut()
    resultat = _envoyer_commande("ROTATE_LEFT:{}".format(angle), timeout_s=15)
    if resultat:
        led_navigation_fin()
    return resultat


# ─────────────────────────────────────────
# Commandes — Bras robotique
# ─────────────────────────────────────────

def saisir():
    """Ferme la pince pour saisir un objet."""
    return _envoyer_commande('GRAB', timeout_s=10)


def relacher():
    """Ouvre la pince pour relacher un objet."""
    return _envoyer_commande('RELEASE', timeout_s=10)


def bras_haut():
    """Met le bras en position repos (couche, base centree)."""
    return _envoyer_commande('ARM_UP', timeout_s=15)


def bras_bas():
    """Met le bras en position saisie (avance vers le sol)."""
    return _envoyer_commande('ARM_DOWN', timeout_s=15)


def commander_bras_rl(angle_bras, angle_pince):
    """
    Envoie des angles precis au bras — interface du modele RL.

    Les angles hors limites physiques sont automatiquement ramenes
    aux bornes par le driver arm.py cote ESP32 (clamping).

    Parametres :
      angle_bras  : float — angle du servo bras  (0 a 180)
      angle_pince : float — angle du servo pince (0 a 180)

    Retourne True si succes, False sinon.
    """
    return _envoyer_commande(
        "ARM:{},{}".format(angle_bras, angle_pince), timeout_s=15)


# ─────────────────────────────────────────
# Commandes — Base du bras
# ─────────────────────────────────────────

def base_gauche():
    """Oriente la base du bras vers la gauche."""
    return _envoyer_commande('BASE_LEFT', timeout_s=10)


def base_droite():
    """Oriente la base du bras vers la droite."""
    return _envoyer_commande('BASE_RIGHT', timeout_s=10)


def base_centre():
    """Recentre la base du bras en position neutre."""
    return _envoyer_commande('BASE_CENTER', timeout_s=10)


# ─────────────────────────────────────────
# Commandes — Controle et etat
# ─────────────────────────────────────────

def stop():
    """
    Arret immediat — prioritaire sur toute commande en cours.
    N'utilise pas le mecanisme de reessai BUSY.
    LED 4 rouge fixe.
    """
    led_arret_urgence()
    _envoyer('STOP')
    return _attendre_reponse(timeout_s=3) == 'OK'


def statut():
    """
    Demande l'orientation actuelle du robot a l'ESP32.
    Retourne l'orientation en degres, ou None en cas d'echec.
    """
    _envoyer('STATUS')
    debut = time.time()
    while time.time() - debut < 3:
        reponse = _attendre_reponse(timeout_s=1)
        if reponse and reponse.startswith('ORIENTATION:'):
            try:
                return float(reponse.split(':')[1])
            except (ValueError, IndexError):
                return None
    return None


# ─────────────────────────────────────────
# Test autonome
#
# python3 pi/communication/esp32_link.py
# Connecte l'ESP32, lit son orientation, deconnecte.
# ─────────────────────────────────────────

if __name__ == '__main__':
    print("[ESP32_LINK] Test autonome — connexion et statut")
    try:
        connecter()
        orientation = statut()
        print("[ESP32_LINK] Orientation actuelle : {}".format(orientation))
    finally:
        deconnecter()
