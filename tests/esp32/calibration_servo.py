# calibration_servo.py
# Calibration interactive du servo SG90
# Projet Robot Voiture EEIA 2026
# 
# Objectif : trouver les valeurs DUTY_MIN et DUTY_MAX
# qui correspondent exactement à 0° et 180° sur ton servo

from machine import Pin, PWM
from time import sleep_ms

pwm = PWM(Pin(13), freq=50)

def appliquer_duty(duty):
    duty = max(0, min(1023, duty))
    pwm.duty(duty)
    print(f"Duty actuel : {duty}")

# ─────────────────────────────────────────
# ETAPE 1 — Trouver DUTY_MIN (position 0°)
# ─────────────────────────────────────────
# On commence par la valeur la plus basse
# et on augmente jusqu'à ce que le servo
# atteigne sa butée mécanique gauche (0°)
# ─────────────────────────────────────────

print("=" * 50)
print("ETAPE 1 — Recherche de DUTY_MIN (position 0°)")
print("=" * 50)
print("Le servo va se déplacer vers sa butée gauche")
print("Observe quand il s'arrête de bouger")
print()

duty = 10
appliquer_duty(duty)
sleep_ms(1000)

while True:
    print(f"Duty : {duty} — Est-ce la butée gauche (0°) ? (o/n)")
    reponse = input()
    if reponse == 'o':
        duty_min = duty
        print(f"DUTY_MIN trouvé : {duty_min}")
        break
    duty += 5
    appliquer_duty(duty)
    sleep_ms(500)

# ─────────────────────────────────────────
# ETAPE 2 — Trouver DUTY_MAX (position 180°)
# ─────────────────────────────────────────
# On part de DUTY_MIN et on augmente
# jusqu'à la butée mécanique droite (180°)
# ─────────────────────────────────────────

print()
print("=" * 50)
print("ETAPE 2 — Recherche de DUTY_MAX (position 180°)")
print("=" * 50)
print("Le servo va se déplacer vers sa butée droite")
print("Observe quand il s'arrête de bouger")
print()

duty = duty_min
appliquer_duty(duty)
sleep_ms(500)

while True:
    print(f"Duty : {duty} — Est-ce la butée droite (180°) ? (o/n)")
    reponse = input()
    if reponse == 'o':
        duty_max = duty
        print(f"DUTY_MAX trouvé : {duty_max}")
        break
    duty += 5
    appliquer_duty(duty)
    sleep_ms(500)

# ─────────────────────────────────────────
# ETAPE 3 — Vérification
# ─────────────────────────────────────────

print()
print("=" * 50)
print("ETAPE 3 — Vérification")
print("=" * 50)
print(f"DUTY_MIN = {duty_min}  →  doit être à 0°")
print(f"DUTY_MAX = {duty_max}  →  doit être à 180°")
print()

# Test aller-retour
print("Test aller-retour 0° → 180° → 0°")
for duty in [duty_min, duty_max, duty_min]:
    appliquer_duty(duty)
    sleep_ms(1500)

# ─────────────────────────────────────────
# ETAPE 4 — Résumé à copier dans servo.py
# ─────────────────────────────────────────

print()
print("=" * 50)
print("Copie ces valeurs dans servo.py :")
print("=" * 50)
print(f"DUTY_MIN = {duty_min}")
print(f"DUTY_MAX = {duty_max}")