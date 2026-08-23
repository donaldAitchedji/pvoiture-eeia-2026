# test_deplacement.py
# Test des fonctions de déplacement
# Projet Robot Voiture EEIA 2026

from drivers.deplacement import (
    calibrer, avancer, reculer,
    tourner_droite, tourner_gauche, arreter
)
from time import sleep_ms


calibrer()
sleep_ms(2000)

# Test 1 — Avancer 30cm
avancer(30)
sleep_ms(2000)

# Test 2 — Reculer 30cm
reculer(30)
sleep_ms(2000)

# Test 3 — Tourner droite 90°
tourner_droite(90)
sleep_ms(2000)

# Test 4 — Tourner gauche 90°
tourner_gauche(90)
sleep_ms(2000)
