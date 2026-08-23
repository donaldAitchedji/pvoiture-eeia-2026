# deplacement.py
# Fonctions de déplacement du robot
# Projet Robot Voiture EEIA 2026
#
# Utilise :
#   motors.py   → contrôle des roues (PWM)
#   mpu6050.py  → correction de trajectoire (gyroscope Z)
#               → précision des rotations
#   encodeur.py → mesure de la distance parcourue
#
# Principe de la distance :
#   Le robot avance jusqu'à ce que l'encodeur mesure
#   la distance cible — indépendant des piles et du sol.
#
# Correction de trajectoire — Correcteur Proportionnel-Intégral (PI) :
#   correction = deviation × Kp + (somme des deviations dans le temps) × Ki
#   Le terme P réagit à l'erreur du moment. Seul, il ne peut jamais
#   annuler complètement un biais mécanique constant (roue/moteur plus
#   fort d'un côté) : il faut toujours un peu d'erreur résiduelle pour
#   que la correction reste appliquée. Le terme I accumule cette
#   erreur résiduelle dans le temps et continue à augmenter la
#   correction tant qu'elle n'est pas nulle — c'est lui qui élimine
#   le biais constant, là où augmenter Kp seul plafonne.
#
# Séquence de déplacement :
#   1. Réinitialiser encodeur + angle Z
#   2. Boucle de correction jusqu'à distance atteinte — la vérification
#      des capteurs (après DELAI_VERIF_CAPTEURS_MS) se fait DANS cette
#      boucle, pas avant, pour que la correction de trajectoire
#      commence dès le premier tour au lieu de laisser les moteurs
#      tourner à pleine vitesse sans correction en l'attendant.
#   3. Arrêt garanti HORS de la boucle
# ─────────────────────────────────────────────────────────────────

from drivers.motors import (
    tourner_droite as _tourner_droite_moteurs,
    tourner_gauche as _tourner_gauche_moteurs,
    arreter        as _arreter_moteurs,
    vitesse_droite as _vitesse_droite,
    vitesse_gauche as _vitesse_gauche,
    VITESSE_NORMAL, VITESSE_LENTE, VITESSE_MAX
)
from drivers.mpu6050  import MPU6050
from drivers.encodeur import (
    reinitialiser        as _reinit_encodeur,
    lire_distance_moyenne,
    capteurs_ok,
    afficher_etat        as _afficher_encodeur
)
from time import sleep_ms, ticks_ms, ticks_diff

# ─────────────────────────────────────────
# Instance MPU6050
# ─────────────────────────────────────────
_mpu = MPU6050()

# Terme intégral du correcteur PI — accumulé pendant un déplacement,
# remis à zéro au début de chaque avancer()/reculer() (voir
# _reinitialiser_correction()).
_integrale_deviation = 0.0

# Horodatage (ticks_ms) du dernier tour de boucle de correction — sert
# à mesurer le dt réel entre deux tours plutôt que de le supposer fixe.
_dernier_tick_ms = 0

# ─────────────────────────────────────────
# Constantes de correction de trajectoire
#
# Correcteur PI :
#   correction = deviation × Kp + integrale_deviation × Ki
#
# Kp trop petit  → correction insuffisante, robot dévie
# Kp trop grand  → oscillations gauche/droite
# Ki trop petit  → l'erreur résiduelle (biais constant) met longtemps
#                  à disparaître, ou ne disparaît jamais
# Ki trop grand  → dépassement / oscillations lentes (l'intégrale met
#                  du temps à redescendre une fois l'erreur corrigée)
#
# Pour ajuster, dans l'ordre :
#   1. Régler Kp seul (Ki = 0) jusqu'à ce que ça dévie encore un peu
#      sans osciller — c'est normal, un P seul ne va jamais à zéro.
#   2. Monter Ki progressivement (ex: 1, 2, 5) jusqu'à ce que l'erreur
#      résiduelle disparaisse, sans provoquer de dépassement/oscillation.
# ─────────────────────────────────────────
Kp                = 20    # gain proportionnel correction trajectoire
Ki                = 1.5   # gain intégral — élimine l'erreur résiduelle
LIMITE_INTEGRALE  = 300   # anti-windup : borne l'accumulation de l'intégrale
MARGE_INERTIE     = 3     # degrés soustraits de la cible (inertie moteurs)

# Pause apres l'arret moteur d'une rotation, avant de renvoyer la main
# (donc avant que la commande suivante ne puisse demarrer). Le duty
# PWM tombe a 0 instantanement, mais le chassis continue de tourner
# un court instant par elan — sans cette pause, un avancer() lance
# juste apres peut demarrer alors que la rotation n'est pas encore
# vraiment terminee physiquement. A ajuster empiriquement.
DELAI_STABILISATION_MS = 500

# ─────────────────────────────────────────
# Délai de vérification des capteurs
# Temps minimum, depuis le départ, avant de juger qu'un encodeur ne
# compte pas (panne). Vérifié DANS la boucle de correction (voir
# avancer()/reculer()), pas avant, pour ne jamais bloquer la
# correction de trajectoire en l'attendant.
# ─────────────────────────────────────────
DELAI_VERIF_CAPTEURS_MS = 300

# ─────────────────────────────────────────
# Fonctions utilitaires publiques
# ─────────────────────────────────────────

def calibrer():
    """
    Calibre le MPU6050.
    À appeler au démarrage, robot IMMOBILE sur surface plane.
    Durée : ~1 seconde.
    """
    print("[DEPLACEMENT] Calibration MPU6050 — ne pas bouger...")
    _mpu.calibrer()
    print("[DEPLACEMENT] Système prêt !")

def lire_orientation():
    """
    Retourne l'orientation actuelle du robot en degrés.
    Valeur cumulée depuis le dernier reinitialiser_angle_z().
    """
    return _mpu.lire_angle_z()

def arreter():
    """Arrête immédiatement tous les moteurs."""
    _arreter_moteurs()

# ─────────────────────────────────────────
# Fonction interne — correction trajectoire
# ─────────────────────────────────────────

def _reinitialiser_correction():
    """
    Remet à zéro l'état du correcteur PI avant un nouveau déplacement.

    Sans ça, l'intégrale d'un trajet précédent fausserait le suivant
    (elle porterait un biais qui n'a plus de raison d'être une fois
    le robot réorienté).
    """
    global _integrale_deviation, _dernier_tick_ms
    _integrale_deviation = 0.0
    _dernier_tick_ms = ticks_ms()
    _mpu.reinitialiser_angle_z()

def _appliquer_correction(sens):
    """
    Applique une correction proportionnelle-intégrale à la déviation
    pour maintenir la ligne droite pendant un déplacement.

    La vitesse de base est VITESSE_MAX des deux côtés (nécessaire
    ici pour avoir assez de couple vu le poids du robot — voir
    motors.py). Ça exclut d'« accélérer » un côté au-delà du
    plafond PWM : un seul levier reste possible, ralentir le côté
    qui dévie. Le gain est donc doublé par rapport à un correcteur
    symétrique classique, pour compenser qu'un seul côté absorbe
    toute la correction au lieu de deux.

    correction > 0 → robot dévie à droite → ralentir le côté droit
    correction < 0 → robot dévie à gauche → ralentir le côté gauche

    La réduction est bornée à VITESSE_MAX pour éviter une vitesse
    négative. L'intégrale est bornée à LIMITE_INTEGRALE (anti-windup)
    pour éviter qu'elle ne s'envole pendant que la correction est déjà
    saturée, ce qui provoquerait un dépassement une fois l'erreur
    revenue à zéro.

    Paramètre :
      sens :  1 → avancer (FWD actif, BWD = 0)
             -1 → reculer (BWD actif, FWD = 0)
    """
    global _integrale_deviation, _dernier_tick_ms

    maintenant = ticks_ms()
    dt_s = ticks_diff(maintenant, _dernier_tick_ms) / 1000.0
    _dernier_tick_ms = maintenant

    deviation = _mpu.mettre_a_jour_angle_z()

    _integrale_deviation += deviation * dt_s
    _integrale_deviation = max(-LIMITE_INTEGRALE,
                                min(LIMITE_INTEGRALE, _integrale_deviation))

    correction = (deviation * Kp + _integrale_deviation * Ki) * 2
    reduction  = max(0, min(VITESSE_MAX, int(abs(correction))))

    if correction > 0:
        v_droite = VITESSE_MAX - reduction
        v_gauche = VITESSE_MAX
    else:
        v_droite = VITESSE_MAX
        v_gauche = VITESSE_MAX - reduction

    if sens == 1:
        _vitesse_droite(v_droite, 0)
        _vitesse_gauche(v_gauche, 0)
    else:
        _vitesse_droite(0, v_droite)
        _vitesse_gauche(0, v_gauche)

# ─────────────────────────────────────────
# Fonctions de déplacement
# ─────────────────────────────────────────

def avancer(distance_cm):
    """
    Fait avancer le robot d'une distance précise en cm.

    Principe :
      1. Réinitialisation encodeur + cap de référence
      2. Boucle de correction jusqu'à distance atteinte — la
         vérification des capteurs se fait au premier tour après
         DELAI_VERIF_CAPTEURS_MS, sans jamais interrompre la
         correction en cours
      3. Arrêt garanti HORS de la boucle

    Si les capteurs ne fonctionnent pas après le délai
    de vérification → arrêt immédiat + message d'erreur.

    Paramètre :
      distance_cm : float — distance à parcourir en cm (> 0)
    """
    print(f"[DEPLACEMENT] Avancer {distance_cm}cm")

    # Réinitialisation
    _reinit_encodeur()
    _reinitialiser_correction()

    debut_ms = ticks_ms()
    capteurs_verifies = False

    # Boucle de correction jusqu'à distance atteinte
    while lire_distance_moyenne() < distance_cm:
        _appliquer_correction(sens=1)

        if not capteurs_verifies and ticks_diff(ticks_ms(), debut_ms) >= DELAI_VERIF_CAPTEURS_MS:
            etat = capteurs_ok()
            if not etat['ok']:
                _arreter_moteurs()
                print(f"[DEPLACEMENT] Erreur capteur(s) :")
                print(f"  Avant   : {'OK' if etat['avant'] else 'KO'}")
                print(f"  Arrière : {'OK' if etat['arriere'] else 'KO'}")
                return
            capteurs_verifies = True

        sleep_ms(10)

    # Arrêt immédiat garanti hors de la boucle
    _arreter_moteurs()
    print(f"[DEPLACEMENT] Avancé — distance mesurée : "
          f"{lire_distance_moyenne():.2f}cm")

def reculer(distance_cm):
    """
    Fait reculer le robot d'une distance précise en cm.

    Même principe que avancer() :
      - Réinitialisation encodeur + cap
      - Vérification capteurs faite dans la boucle, sans interrompre
        la correction
      - Correction proportionnelle-intégrale de trajectoire
      - Arrêt garanti hors de la boucle

    Paramètre :
      distance_cm : float — distance à reculer en cm (> 0)
    """
    print(f"[DEPLACEMENT] Reculer {distance_cm}cm")

    _reinit_encodeur()
    _reinitialiser_correction()

    debut_ms = ticks_ms()
    capteurs_verifies = False

    while lire_distance_moyenne() < distance_cm:
        _appliquer_correction(sens=-1)

        if not capteurs_verifies and ticks_diff(ticks_ms(), debut_ms) >= DELAI_VERIF_CAPTEURS_MS:
            etat = capteurs_ok()
            if not etat['ok']:
                _arreter_moteurs()
                print(f"[DEPLACEMENT] Erreur capteur(s) :")
                print(f"  Avant   : {'OK' if etat['avant'] else 'KO'}")
                print(f"  Arrière : {'OK' if etat['arriere'] else 'KO'}")
                return
            capteurs_verifies = True

        sleep_ms(10)

    _arreter_moteurs()
    print(f"[DEPLACEMENT] Reculé — distance mesurée : "
          f"{lire_distance_moyenne():.2f}cm")

def tourner_droite(angle):
    """
    Fait tourner le robot vers la droite de l'angle donné.

    Utilise le gyroscope Z pour s'arrêter précisément.
    MARGE_INERTIE degrés soustraits de la cible pour compenser
    l'inertie des moteurs après arrêt.

    Vitesse lente (VITESSE_LENTE) pour plus de précision.

    Formule d'arrêt :
      arrêter quand abs(angle_actuel) >= angle - MARGE_INERTIE

    Paramètre :
      angle : float — angle de rotation en degrés (> 0)
    """
    print(f"[DEPLACEMENT] Tourner droite {angle}°")
    _mpu.reinitialiser_angle_z()
    _tourner_droite_moteurs(vitesse=VITESSE_MAX)

    while True:
        angle_actuel = _mpu.mettre_a_jour_angle_z()
        if abs(angle_actuel) >= angle - MARGE_INERTIE:
            _arreter_moteurs()
            sleep_ms(DELAI_STABILISATION_MS)
            print(f"[DEPLACEMENT] Rotation droite : {angle_actuel:.1f}°")
            break
        sleep_ms(10)

def tourner_gauche(angle):
    """
    Fait tourner le robot vers la gauche de l'angle donné.

    Même principe que tourner_droite() avec marge d'inertie.

    Paramètre :
      angle : float — angle de rotation en degrés (> 0)
    """
    print(f"[DEPLACEMENT] Tourner gauche {angle}°")
    _mpu.reinitialiser_angle_z()
    _tourner_gauche_moteurs(vitesse=VITESSE_MAX)

    while True:
        angle_actuel = _mpu.mettre_a_jour_angle_z()
        if abs(angle_actuel) >= angle - MARGE_INERTIE:
            _arreter_moteurs()
            sleep_ms(DELAI_STABILISATION_MS)
            print(f"[DEPLACEMENT] Rotation gauche : {angle_actuel:.1f}°")
            break
        sleep_ms(10)