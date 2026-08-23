# calibration_bras.py
# Calibration interactive des servos du bras
# Projet Robot Voiture EEIA 2026

from machine import Pin, PWM
from time import sleep_ms

# ─────────────────────────────────────────
# Initialisation des 3 servos
# ─────────────────────────────────────────
servos = {
    'base'  : PWM(Pin(2),  freq=50),
    'bras'  : PWM(Pin(21), freq=50),
    'pince' : PWM(Pin(22), freq=50),
}

resultats = {}

def appliquer_duty(servo, duty):
    duty = max(0, min(1023, duty))
    servos[servo].duty(duty)
    print(f"  [{servo}] Duty : {duty}")

# ─────────────────────────────────────────
# Fonction de calibration d'un servo
# ─────────────────────────────────────────
def calibrer_servo(nom, desc_min, desc_max):
    """
    Calibre un servo en trouvant ses valeurs DUTY_MIN et DUTY_MAX.
    
    nom      : nom du servo ('base', 'bras', 'pince')
    desc_min : description de la position minimum
    desc_max : description de la position maximum
    """
    print()
    print("=" * 50)
    print(f"Calibration servo : {nom.upper()}")
    print("=" * 50)

    # ── DUTY_MIN ──
    print(f"\nETAPE 1 — Position MIN ({desc_min})")
    duty = 114
    appliquer_duty(nom, duty)
    sleep_ms(500)

    while True:
        print(f"Duty {duty} — Position atteinte ({desc_min}) ? (o/n)")
        rep = input()
        if rep == 'o':
            duty_min = duty
            print(f"  DUTY_MIN = {duty_min}")
            break
        duty += 5
        appliquer_duty(nom, duty)
        sleep_ms(500)

    # ── DUTY_MAX ──
    print(f"\nETAPE 2 — Position MAX ({desc_max})")
    duty = duty_min
    appliquer_duty(nom, duty)
    sleep_ms(500)

    while True:
        print(f"Duty {duty} — Position atteinte ({desc_max}) ? (o/n)")
        rep = input()
        if rep == 'o':
            duty_max = duty
            print(f"  DUTY_MAX = {duty_max}")
            break
        duty += 5
        appliquer_duty(nom, duty)
        sleep_ms(500)

    # ── Vérification ──
    print(f"\nVerification — aller-retour MIN → MAX → MIN")
    for d in [duty_min, duty_max, duty_min]:
        appliquer_duty(nom, d)
        sleep_ms(1500)

    print(f"  Le mouvement est correct ? (o/n)")
    rep = input()
    if rep != 'o':
        print("  Relance la calibration pour ce servo.")
        return None, None

    resultats[nom] = {'duty_min': duty_min, 'duty_max': duty_max}
    return duty_min, duty_max

# ─────────────────────────────────────────
# Calibration des 3 servos
# ─────────────────────────────────────────
#calibrer_servo('base',  'gauche (0°)',  'droite (180°)')
#calibrer_servo('bras',  'bas (0°)',     'haut (180°)')
calibrer_servo('pince', 'ouvert (0°)', 'fermé (180°)')

# ─────────────────────────────────────────
# Résumé final
# ─────────────────────────────────────────
print()
print("=" * 50)
print("Résumé — Copie ces valeurs dans arm.py :")
print("=" * 50)
for nom, valeurs in resultats.items():
    print(f"DUTY_MIN_{nom.upper()} = {valeurs['duty_min']}")
    print(f"DUTY_MAX_{nom.upper()} = {valeurs['duty_max']}")