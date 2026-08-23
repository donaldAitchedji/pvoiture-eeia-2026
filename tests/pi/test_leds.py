# test_leds.py
# Test des LEDs d'état
# Projet Robot Voiture EEIA 2026

import sys, os
sys.path.insert(0, os.path.abspath(
    os.path.join(os.path.dirname(__file__), '../..')))

from pi.leds.status_leds import (
    led_systeme_attente, led_systeme_pret,
    led_scan_debut, led_scan_fin,
    led_traitement_debut, led_traitement_fin,
    led_navigation_debut, led_navigation_fin,
    led_erreur, led_arret_urgence,
    led_erreur_critique, mission_accomplie,
    toutes_eteintes, nettoyer
)
import time
import atexit

atexit.register(nettoyer)

print("Test LEDs d'état démarré...")
print("─" * 50)

# Test 1 — Système
print("\nTest 1 — LED Bleue : attente connexion")
led_systeme_attente()
time.sleep(3)

print("LED Bleue : système prêt")
led_systeme_pret()
time.sleep(2)

# Test 2 — Scan
print("\nTest 2 — LED Jaune : scan en cours")
led_scan_debut()
time.sleep(3)

print("LED Jaune : scan terminé")
led_scan_fin()
time.sleep(2)

# Test 3 — Traitement
print("\nTest 3 — LED Jaune : traitement rapide")
led_traitement_debut()
time.sleep(3)

print("LED Jaune : traitement terminé")
led_traitement_fin()
time.sleep(2)

# Test 4 — Navigation
print("\nTest 4 — LED Verte : navigation")
led_navigation_debut()
time.sleep(3)

print("LED Verte : arrivé")
led_navigation_fin()
time.sleep(2)

# Test 5 — Erreur
print("\nTest 5 — LED Rouge : erreur")
led_erreur()
time.sleep(3)

print("LED Rouge : arrêt urgence")
led_arret_urgence()
time.sleep(2)

# Test 6 — Erreur critique
print("\nTest 6 — Toutes : erreur critique")
led_erreur_critique()
time.sleep(3)

# Test 7 — Mission accomplie
print("\nTest 7 — Mission accomplie")
mission_accomplie()
time.sleep(3)

toutes_eteintes()
print("\nTests terminés !")
