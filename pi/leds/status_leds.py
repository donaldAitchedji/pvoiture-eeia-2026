# status_leds.py
# Gestion des LEDs d'état sur le Raspberry Pi
# Projet Robot Voiture EEIA 2026
#
# Compatible Pi 4 ET Pi 5 via lgpio
#
# 4 LEDs connectées aux GPIO du Pi :
#   LED 1 Bleue  → GPIO 17 → système prêt / communication établie
#   LED 2 Jaune  → GPIO 27 → scan en cours / traitement
#   LED 3 Verte  → GPIO 23 → navigation / déplacement
#   LED 4 Rouge  → GPIO 24 → erreur / arrêt d'urgence
#
# Câblage :
#   GPIO Pi → résistance 330Ω → anode LED (+) → cathode LED (−) → GND
#
# Comportements :
#   Clignotement lent   → opération en cours (scan, déplacement...)
#   Clignotement rapide → traitement en cours (cartographie, A*)
#   Fixe                → opération terminée / état stable
# ─────────────────────────────────────────────────────────────────

import lgpio
import threading
import time

# ─────────────────────────────────────────
# Configuration des pins GPIO
# ─────────────────────────────────────────
PIN_LED_BLEUE  = 17  # LED 1 — système
PIN_LED_JAUNE  = 27  # LED 2 — scan / traitement
PIN_LED_VERTE  = 23  # LED 3 — navigation
PIN_LED_ROUGE  = 24  # LED 4 — erreur

# ─────────────────────────────────────────
# Fréquences de clignotement
# ─────────────────────────────────────────
FREQ_LENT   = 0.5   # période en secondes (clignotement lent)
FREQ_RAPIDE = 0.15  # période en secondes (clignotement rapide)

# ─────────────────────────────────────────
# Initialisation lgpio
# ─────────────────────────────────────────
_chip = lgpio.gpiochip_open(0)

# Configuration des pins en sortie, état initial = éteint
for _pin in [PIN_LED_BLEUE, PIN_LED_JAUNE, PIN_LED_VERTE, PIN_LED_ROUGE]:
    lgpio.gpio_claim_output(_chip, _pin, 0)

# ─────────────────────────────────────────
# Gestion des threads de clignotement
#
# Un thread par LED pour le clignotement
# indépendant et non bloquant
# ─────────────────────────────────────────
_threads = {
    PIN_LED_BLEUE : None,
    PIN_LED_JAUNE : None,
    PIN_LED_VERTE : None,
    PIN_LED_ROUGE : None,
}
_stop_events = {
    PIN_LED_BLEUE : threading.Event(),
    PIN_LED_JAUNE : threading.Event(),
    PIN_LED_VERTE : threading.Event(),
    PIN_LED_ROUGE : threading.Event(),
}

# ─────────────────────────────────────────
# Fonctions internes
# ─────────────────────────────────────────

def _arreter_clignotement(pin):
    """
    Arrête le thread de clignotement d'une LED.
    Éteint la LED après l'arrêt.
    """
    _stop_events[pin].set()
    if _threads[pin] and _threads[pin].is_alive():
        _threads[pin].join(timeout=1)
    _stop_events[pin].clear()
    lgpio.gpio_write(_chip, pin, 0)

def _clignoter(pin, periode):
    """
    Thread de clignotement non bloquant.
    Continue jusqu'à ce que l'événement stop soit déclenché.

    Paramètres :
      pin     : int — numéro GPIO de la LED
      periode : float — période de clignotement en secondes
    """
    while not _stop_events[pin].is_set():
        lgpio.gpio_write(_chip, pin, 1)
        time.sleep(periode / 2)
        lgpio.gpio_write(_chip, pin, 0)
        time.sleep(periode / 2)

def _lancer_clignotement(pin, periode):
    """
    Lance un thread de clignotement pour une LED.
    Arrête le clignotement précédent si existant.

    Paramètres :
      pin     : int — numéro GPIO de la LED
      periode : float — période de clignotement en secondes
    """
    _arreter_clignotement(pin)
    _threads[pin] = threading.Thread(
        target=_clignoter,
        args=(pin, periode),
        daemon=True
    )
    _threads[pin].start()

def _allumer(pin):
    """Allume une LED en fixe (arrête le clignotement si actif)."""
    _arreter_clignotement(pin)
    lgpio.gpio_write(_chip, pin, 1)

def _eteindre(pin):
    """Éteint une LED (arrête le clignotement si actif)."""
    _arreter_clignotement(pin)
    lgpio.gpio_write(_chip, pin, 0)

# ─────────────────────────────────────────
# Fonctions publiques — LED 1 Bleue
# Système / Communication
# ─────────────────────────────────────────

def led_systeme_attente():
    """
    LED 1 Bleue clignote lentement.
    Signification : tentative de connexion ESP32 en cours.
    """
    _lancer_clignotement(PIN_LED_BLEUE, FREQ_LENT)

def led_systeme_pret():
    """
    LED 1 Bleue fixe.
    Signification : connexion ESP32 établie, système prêt.
    """
    _allumer(PIN_LED_BLEUE)

def led_systeme_eteindre():
    """Éteint la LED 1 Bleue."""
    _eteindre(PIN_LED_BLEUE)

# ─────────────────────────────────────────
# Fonctions publiques — LED 2 Jaune
# Scan / Traitement
# ─────────────────────────────────────────

def led_scan_debut():
    """
    LED 2 Jaune clignote lentement.
    Signification : scan TF-Luna en cours.
    """
    _lancer_clignotement(PIN_LED_JAUNE, FREQ_LENT)

def led_scan_fin():
    """
    LED 2 Jaune fixe.
    Signification : scan terminé.
    """
    _allumer(PIN_LED_JAUNE)

def led_traitement_debut():
    """
    LED 2 Jaune clignote rapidement.
    Signification : traitement cartographie / A* en cours.
    """
    _lancer_clignotement(PIN_LED_JAUNE, FREQ_RAPIDE)

def led_traitement_fin():
    """
    LED 2 Jaune fixe.
    Signification : traitement terminé, carte et itinéraire prêts.
    """
    _allumer(PIN_LED_JAUNE)

def led_scan_eteindre():
    """Éteint la LED 2 Jaune."""
    _eteindre(PIN_LED_JAUNE)

# ─────────────────────────────────────────
# Fonctions publiques — LED 3 Verte
# Navigation / Déplacement
# ─────────────────────────────────────────

def led_navigation_debut():
    """
    LED 3 Verte clignote lentement.
    Signification : robot en déplacement.
    """
    _lancer_clignotement(PIN_LED_VERTE, FREQ_LENT)

def led_navigation_fin():
    """
    LED 3 Verte fixe.
    Signification : robot arrivé à destination.
    """
    _allumer(PIN_LED_VERTE)

def led_navigation_eteindre():
    """Éteint la LED 3 Verte."""
    _eteindre(PIN_LED_VERTE)

# ─────────────────────────────────────────
# Fonctions publiques — LED 4 Rouge
# Erreur / Arrêt d'urgence
# ─────────────────────────────────────────

def led_erreur():
    """
    LED 4 Rouge clignote rapidement.
    Signification : erreur communication ou exécution.
    """
    _lancer_clignotement(PIN_LED_ROUGE, FREQ_RAPIDE)

def led_arret_urgence():
    """
    LED 4 Rouge fixe.
    Signification : arrêt d'urgence déclenché.
    """
    _allumer(PIN_LED_ROUGE)

def led_erreur_critique():
    """
    Toutes les LEDs clignotent rapidement.
    Signification : erreur critique système.
    """
    for pin in [PIN_LED_BLEUE, PIN_LED_JAUNE, PIN_LED_VERTE, PIN_LED_ROUGE]:
        _lancer_clignotement(pin, FREQ_RAPIDE)

def led_erreur_eteindre():
    """Éteint la LED 4 Rouge."""
    _eteindre(PIN_LED_ROUGE)

# ─────────────────────────────────────────
# Fonctions publiques — utilitaires
# ─────────────────────────────────────────

def toutes_eteintes():
    """
    Éteint toutes les LEDs et arrête tous les threads
    de clignotement. À appeler à la fin du programme.
    """
    for pin in [PIN_LED_BLEUE, PIN_LED_JAUNE, PIN_LED_VERTE, PIN_LED_ROUGE]:
        _eteindre(pin)

def mission_accomplie():
    """
    Toutes les LEDs allumées fixes.
    Signification : mission terminée avec succès.
    """
    toutes_eteintes()
    for pin in [PIN_LED_BLEUE, PIN_LED_JAUNE, PIN_LED_VERTE, PIN_LED_ROUGE]:
        _allumer(pin)

def nettoyer():
    """
    Éteint toutes les LEDs et libère le chip GPIO.
    À appeler impérativement avant de quitter le programme.

    Usage recommandé :
      import atexit
      atexit.register(nettoyer)
    """
    toutes_eteintes()
    lgpio.gpiochip_close(_chip)


# ─────────────────────────────────────────
# Test autonome
#
# python3 pi/leds/status_leds.py
# Fait défiler brièvement chaque état de LED.
# Aucun import du paquet pi n'est nécessaire ici : ce module ne
# dépend que de lgpio/threading/time, il est donc déjà exécutable
# directement sans manipulation de sys.path.
# ─────────────────────────────────────────

if __name__ == '__main__':
    import atexit
    atexit.register(nettoyer)

    print("[STATUS_LEDS] Test autonome — un passage rapide par état")
    for nom, fonction in [
        ("bleue attente",   led_systeme_attente),
        ("bleue prête",     led_systeme_pret),
        ("jaune scan",      led_scan_debut),
        ("jaune fixe",      led_scan_fin),
        ("verte navigation", led_navigation_debut),
        ("verte fixe",      led_navigation_fin),
        ("rouge erreur",    led_erreur),
        ("rouge urgence",   led_arret_urgence),
    ]:
        print("  {}".format(nom))
        fonction()
        time.sleep(1)

    toutes_eteintes()
    print("[STATUS_LEDS] Test terminé")
