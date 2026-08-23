# test_servo.py
# Test individuel du servo SG90
# Projet Robot Voiture EEIA 2026

from drivers.servo   import aller_a, reinitialiser, scanner, lire_angle
from drivers.tf_luna import lire_distance_stable
import time

print("Test Servo SG90 démarré...")
print("─" * 50)

# ─────────────────────────────────────────
# Test 1 — Positions clés
# ─────────────────────────────────────────
print("\nTest 1 — Positions clés (0°, 90°, 180°)")
print("─" * 50)

for angle in [0, 90, 180]:
    aller_a(angle)
    time.sleep_ms(1000)
    print(f"Position : {lire_angle()}°")

# ─────────────────────────────────────────
# Test 2 — Scan complet avec TF-Luna
# ─────────────────────────────────────────
print("\nTest 2 — Scan complet 0° à 180°")
print("─" * 50)

def mesurer(angle):
    distance = lire_distance_stable()
    if distance != -1:
        print(f"Angle : {angle:3d}°  Distance : {distance} cm")
    else:
        print(f"Angle : {angle:3d}°  Distance : mesure invalide")

scanner(mesurer)
print("Scan terminé !")