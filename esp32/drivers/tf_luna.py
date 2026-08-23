# tf_luna.py
# Lecture du capteur TF-Luna via UART1
# Projet Robot Voiture EEIA 2026

from machine import UART, Pin
import time

# ─────────────────────────────────────────
# Configuration UART1
# ─────────────────────────────────────────
BAUDRATE         = 115200
PIN_TX           = 4
PIN_RX           = 16
HEADER           = 0x59
TAILLE_TRAME     = 9
AMPLITUDE_MIN    = 100    # en dessous → signal faible, mesure ignorée
AMPLITUDE_SUREXP = 65535  # surexposition → mesure ignorée
TIMEOUT_MS       = 100    # timeout lecture trame en millisecondes
NB_MESURES       = 5      # nombre de mesures pour la médiane

# ─────────────────────────────────────────
# Initialisation
# ─────────────────────────────────────────
_uart = UART(1, baudrate=BAUDRATE, tx=Pin(PIN_TX), rx=Pin(PIN_RX))

# ─────────────────────────────────────────
# Fonctions internes
# ─────────────────────────────────────────

def _verifier_checksum(trame):
    """Vérifie que la trame reçue est valide."""
    total = sum(trame[:8]) & 0xFF
    return total == trame[8]

def _lire_trame():
    """
    Lit et valide une trame complète de 9 octets.
    Retourne None si timeout atteint ou trame invalide.
    """
    debut = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), debut) < TIMEOUT_MS:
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

def _amplitude_valide(amplitude):
    """
    Vérifie que l'amplitude est dans la plage fiable.
    Retourne False si signal faible ou surexposition.
    """
    if amplitude < AMPLITUDE_MIN:
        return False
    if amplitude == AMPLITUDE_SUREXP:
        return False
    return True

# ─────────────────────────────────────────
# Fonctions publiques
# ─────────────────────────────────────────

def lire_distance():
    """
    Retourne la distance mesurée en cm (lecture simple).
    Retourne -1 si timeout, amplitude invalide ou erreur.
    """
    trame = _lire_trame()
    if trame:
        amplitude = trame[4] + trame[5] * 256
        if not _amplitude_valide(amplitude):
            return -1
        return trame[2] + trame[3] * 256
    return -1

def lire_distance_stable():
    """
    Retourne la distance stabilisée par médiane sur NB_MESURES lectures.
    Plus robuste aux variations → recommandée pour la cartographie.
    Retourne -1 si pas assez de mesures valides.
    """
    mesures = []
    for _ in range(NB_MESURES):
        d = lire_distance()
        if d != -1:
            mesures.append(d)

    if not mesures:
        return -1

    mesures.sort()
    return mesures[len(mesures) // 2]

def lire_mesure_complete():
    """
    Retourne un dictionnaire avec distance, amplitude et température.
    Retourne None si timeout, amplitude invalide ou erreur.
    """
    trame = _lire_trame()
    if trame:
        amplitude = trame[4] + trame[5] * 256
        if not _amplitude_valide(amplitude):
            return None
        return {
            'distance'    : trame[2] + trame[3] * 256,
            'amplitude'   : amplitude,
            'temperature' : (trame[6] + trame[7] * 256) / 100
        }
    return None