# test_arm.py
# Test individuel des servos du bras
# Projet Robot Voiture EEIA 2026

from drivers.arm import (
    bouger_base, bouger_bras, bouger_pince,
    position_repos, position_saisie,
    ouvrir_pince, fermer_pince,
    orienter_base_gauche, orienter_base_droite,
    orienter_base_centre, deposer
)
from time import sleep_ms

print("Test bras robotique démarré...")
print("─" * 50)

# ─────────────────────────────────────────
# Test 1 — Fonctions de base (garde-fous)
# ─────────────────────────────────────────
# print("\nTest 1 — Fonctions de base avec garde-fous")
# print("─" * 50)
# 
# # Angles valides
# print("Angles valides :")
# bouger_base(0)  ;sleep_ms(2000)
# bouger_base(90)   ; sleep_ms(2000)
# bouger_base(180)  ; sleep_ms(2000)
# 
# bouger_bras(0)    ; sleep_ms(2000)
# bouger_bras(90)   ; sleep_ms(2000)
# bouger_bras(180)  ; sleep_ms(2000)
# 
# bouger_pince(0)   ; sleep_ms(2000)
# bouger_pince(180) ; sleep_ms(2000)
# 
# # # Angles invalides → doivent être ignorés avec message
# print("\nAngles invalides (doivent afficher une erreur) :")
# bouger_base(200)   # hors limites
# bouger_bras(-10)   # hors limites
# bouger_pince(300)  # hors limites
#  
# # # ─────────────────────────────────────────
# # # Test 2 — Positions prédéfinies
# # # ─────────────────────────────────────────
# print("\nTest 2 — Positions prédéfinies")
# print("─" * 50)
# 
# print("Position repos...")
# position_repos()
# sleep_ms(2000)
# 
# print("Position saisie...")
# position_saisie()
# sleep_ms(2000)
# 
# print("Fermer pince...")
# fermer_pince()
# sleep_ms(2000)
# 
# print("Position repos...")
# position_repos()
# sleep_ms(2000)
# # bouger_base(90)   ; sleep_ms(2000)
# bouger_base(180)  ; sleep_ms(2000)
# 
# bouger_bras(0)    ; sleep_ms(2000)
# bouger_bras(90)   ; sleep_ms(2000)
# bouger_bras(180)  ; sleep_ms(2000)
# 
# bouger_pince(0)   ; sleep_ms(2000)
# bouger_pince(180) ; sleep_ms(2000)
# 
# # # Angles invalides → doivent être ignorés avec message
# print("\nAngles invalides (doivent afficher une erreur) :")
# bouger_base(200)   # hors limites
# bouger_bras(-10)   # hors limites
# bouger_pince(300)  # hors limites
# 
# # # ─────────────────────────────────────────
# # # Test 2 — Positions prédéfinies
# # # ─────────────────────────────────────────
# print("\nTest 2 — Positions prédéfinies")
# print("─" * 50)
# 
# print("Position repos...")
# position_repos()
# sleep_ms(2000)
# 
# print("Position saisie...")
# position_saisie()
# sleep_ms(2000)
# 
# print("Fermer pince...")
# fermer_pince()
# sleep_ms(2000)
# 
# print("Position repos...")
# position_repos()
# sleep_ms(2000)
# 
# # # ─────────────────────────────────────────
# # # Test 3 — Séquence complète
# # # ─────────────────────────────────────────
# print("\nTest 3 — Séquence complète saisie + dépôt")
# print("─" * 50)
# 
# print("1. Position repos")
# position_repos()
# sleep_ms(2000)
# 
# print("2. Position saisie")
# position_saisie()
# sleep_ms(2000)
# 
# print("3. Fermer pince (saisir objet)")
# fermer_pince()
# sleep_ms(2000)
# 
# print("4. Orienter vers droite (poubelle droite)")
# orienter_base_droite()
# sleep_ms(2000)
# 
# print("5. Déposer")
# deposer()
# sleep_ms(2000)
# 
# print("Séquence terminée !")
# # # ─────────────────────────────────────────
# # # Test 3 — Séquence complète
# # # ─────────────────────────────────────────
# print("\nTest 3 — Séquence complète saisie + dépôt")
# print("─" * 50)
# 
# print("1. Position repos")
# position_repos()
# sleep_ms(2000)
# 
# print("2. Position saisie")
# position_saisie()
# sleep_ms(2000)
# 
# print("3. Fermer pince (saisir objet)")
# fermer_pince()
# sleep_ms(2000)
# 
# print("4. Orienter vers droite (poubelle droite)")
# orienter_base_droite()
# sleep_ms(2000)
# 
# print("5. Déposer")
# deposer()
# sleep_ms(2000)
# 
# print("Séquence terminée !")