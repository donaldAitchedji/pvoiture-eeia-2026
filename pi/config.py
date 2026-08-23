# config.py
# Paramètres du Robot Voiture EEIA 2026
#
# ─────────────────────────────────────────────────────────────────
#  Les valeurs ci-dessous sont les valeurs PAR DÉFAUT.
#
#  Elles peuvent être surchargées par data/config_local.json (fichier
#  local, non versionné : chaque robot a ses propres réglages).
#
#  Pour qu'un paramètre soit modifiable à chaud, le code doit le
#  LIRE au moment de l'utiliser :
#
#      import pi.config as config
#      correction = deviation * config.KP_TRAJECTOIRE     # OUI
#
#      from pi.config import KP_TRAJECTOIRE               # NON
#      correction = deviation * KP_TRAJECTOIRE            # figé
# ─────────────────────────────────────────────────────────────────

import json
import os
import sys


FICHIER_LOCAL = 'data/config_local.json'


# ═════════════════════════════════════════
# ARÈNE ET POUBELLES
# ═════════════════════════════════════════

ARENE_LARGEUR_CM = 200.0
ARENE_HAUTEUR_CM = 200.0

NB_POUBELLES           = 4
POUBELLE_LARGEUR_CM    = 22.4     # le long du mur
POUBELLE_PROFONDEUR_CM = 21.5     # saillie depuis le mur
POUBELLE_ESPACEMENT_CM = 20.0     # bord a bord — entraxe 42,4 cm

# Correspondance position → forme, dans l'ordre du repère.
# La première est toujours la même poubelle physique, quelle que
# soit la position du robot — voir cours_04, section 10.
ORDRE_POUBELLES = ['cube', 'pave', 'sphere', 'cylindre']


# ═════════════════════════════════════════
# GRILLE
# ═════════════════════════════════════════

RESOLUTION_GRILLE_CM = 5.0
RAYON_DILATATION_CM  = 20.0       # demi-dimension robot + marge


# ═════════════════════════════════════════
# DÉTECTION
# ═════════════════════════════════════════

SEUIL_POINTS_MUR         = 15     # points alignés minimum
SEUIL_POINTS_OBJET       = 8      # points maximum pour un objet
POINTS_MIN_OBJET         = 2
POINTS_MIN_POUBELLE      = 5
TOLERANCE_ALIGNEMENT_CM  = 5.0
TOLERANCE_ESPACEMENT_CM  = 8.0
TOLERANCE_PROFONDEUR_CM  = 8.0
TOLERANCE_LARGEUR_CM     = 8.0
SEUIL_SAUT_AMAS_CM       = 15.0
SEUIL_SAUT_OBJET_CM      = 10.0


# ═════════════════════════════════════════
# NAVIGATION
# ═════════════════════════════════════════

# ── Position de depart, fixe ──
#
# Le robot est pose au milieu du mur oppose aux poubelles, tourne
# vers elles. Cette position sert de trois facons :
#   - origine de la cartographie, sans estimation
#   - garantie que les poubelles sont vues sous un bon angle
#   - point de retour en fin de mission
#
# Le cap de 90 degres correspond a l'axe y positif, c'est-a-dire
# vers le mur des poubelles.
DEPART_X_CM              = 100.0   # milieu du mur
DEPART_Y_CM              = 20.0    # distance au mur arriere
CAP_INITIAL_DEG          = 90.0    # face aux poubelles
DISTANCE_MANOEUVRE_CM    = 60.0   # avancée avant cartographie
DISTANCE_SAISIE_CM       = 15.0   # arrêt devant un objet
TOLERANCE_APPROCHE_CM    = 2.0
MAX_ESSAIS_APPROCHE      = 8
CORRECTION_MAX_CM        = 10.0

SEUIL_ROTATION_DEG       = 3.0    # rotation minimale émise
SEUIL_DISTANCE_CM        = 3.0    # avance minimale émise

TRANCHE_SURVEILLANCE_CM  = 15.0   # découpage des avances
DISTANCE_ALERTE_CM       = 25.0   # obstacle imprévu


# ═════════════════════════════════════════
# RECALAGE
# ═════════════════════════════════════════

RECALAGE_ACTIF        = True
DERIVE_MAX_CM         = 8.0       # seuil déclenchant un recalage
RECALAGE_TOUS_LES_N   = 3         # recalage complet tous les N objets


# ═════════════════════════════════════════
# VISION
# ═════════════════════════════════════════

MODE_VISION        = True
SEUIL_CONFIANCE    = 0.60
CAMERA_INDEX       = 0
CAMERA_LARGEUR_PX  = 640
CAMERA_HAUTEUR_PX  = 480
CAMERA_FOV_DEG     = 64.0         # à mesurer, voir cours_08
NB_VUES_VOTE       = 1            # 1 = pas de vote, 3 = vote
SAUVEGARDER_IMAGES = True
CHEMIN_MODELE_YOLO = 'pi/vision/best.pt'

# Balayage camera — le servo pivote, le robot reste immobile.
# Cinq vues sur 180 degres donnent un recouvrement de 19 degres
# entre vues consecutives : un objet est presque toujours
# entierement visible dans au moins une image.
BALAYAGE_NB_VUES   = 5

# Dimension caracteristique des objets imprimes, en cm.
# Sert a estimer la distance par la taille apparente :
#     d = f * T / w
# ou f est la focale en pixels, T cette valeur, w la largeur
# de la boite englobante.
OBJET_TAILLE_CM    = 5.0

# Sous ce seuil, l'objet le plus proche est considere comme droit
# devant la camera plutot que decale a gauche/droite.
SEUIL_ANGLE_DROIT_DEG = 2.0

# Fichier produit par calibration_camera.py (focale, centre optique,
# distorsion). Chemin relatif a la racine du projet (~/voiture).
CHEMIN_CALIBRATION_CAMERA = 'calibration_camera.json'


# ═════════════════════════════════════════
# BRAS
# ═════════════════════════════════════════

MODE_RL          = False
CHEMIN_MODELE_RL = 'models/rl/bras_agent.pt'


# ═════════════════════════════════════════
# COMMUNICATION
# ═════════════════════════════════════════

PORT_USB = '/dev/ttyUSB0'
BAUDRATE = 115200


# ═════════════════════════════════════════
# PARAMÈTRES TRANSMIS À L'ESP32
# ═════════════════════════════════════════

KP_TRAJECTOIRE   = 5              # gain du correcteur proportionnel
SEUIL_CORRECTION = 1              # déviation minimale corrigée
MARGE_INERTIE    = 3              # degrés avant la cible en rotation


# ═════════════════════════════════════════
# Chargement des surcharges
# ═════════════════════════════════════════

def _charger_surcharges():
    """
    Applique les surcharges du fichier JSON aux variables de ce
    module.

    Ne doit JAMAIS empêcher le démarrage : un fichier corrompu ou
    un paramètre inconnu provoque un avertissement, pas un arrêt.
    """
    if not os.path.exists(FICHIER_LOCAL):
        return {}

    try:
        with open(FICHIER_LOCAL, 'r') as f:
            surcharges = json.load(f)
    except (ValueError, OSError) as e:
        print("[CONFIG] Fichier local illisible : {}".format(e))
        print("[CONFIG] Valeurs par défaut conservées")
        return {}

    module = sys.modules[__name__]
    appliquees = {}

    for cle, valeur in surcharges.items():
        if not hasattr(module, cle):
            print("[CONFIG] Paramètre inconnu ignoré : {}".format(cle))
            continue
        setattr(module, cle, valeur)
        appliquees[cle] = valeur

    if appliquees:
        print("[CONFIG] {} surcharge(s) appliquée(s)".format(len(appliquees)))

    return appliquees


SURCHARGES_ACTIVES = _charger_surcharges()


# ═════════════════════════════════════════
# Valeurs dérivées
#
# Recalculées APRÈS les surcharges, sinon modifier l'espacement
# dans data/config_local.json ne changerait pas l'entraxe.
# ═════════════════════════════════════════

ENTRAXE_POUBELLES_CM = POUBELLE_LARGEUR_CM + POUBELLE_ESPACEMENT_CM


# ═════════════════════════════════════════
# Paquet de paramètres pour les modules
#
# Les modules internes reçoivent un dictionnaire en minuscules
# plutôt que d'importer ce fichier. Cela les rend testables
# isolément, avec des valeurs arbitraires.
# ═════════════════════════════════════════

def parametres():
    """
    Assemble le dictionnaire de paramètres attendu par les modules
    carte/ et pilotage/.
    """
    return {
        # Arène
        'arene_largeur_cm'      : ARENE_LARGEUR_CM,
        'arene_hauteur_cm'      : ARENE_HAUTEUR_CM,
        'nb_poubelles'          : NB_POUBELLES,
        'poubelle_largeur'      : POUBELLE_LARGEUR_CM,
        'poubelle_profondeur'   : POUBELLE_PROFONDEUR_CM,
        'entraxe'               : ENTRAXE_POUBELLES_CM,
        'ordre_poubelles'       : list(ORDRE_POUBELLES),

        # Grille
        'resolution_cm'         : RESOLUTION_GRILLE_CM,
        'rayon_dilatation_cm'   : RAYON_DILATATION_CM,

        # Détection
        'seuil_points_mur'      : SEUIL_POINTS_MUR,
        'seuil_points_objet'    : SEUIL_POINTS_OBJET,
        'points_min_objet'      : POINTS_MIN_OBJET,
        'points_min_poubelle'   : POINTS_MIN_POUBELLE,
        'tolerance_alignement'  : TOLERANCE_ALIGNEMENT_CM,
        'tolerance_espacement'  : TOLERANCE_ESPACEMENT_CM,
        'tolerance_profondeur'  : TOLERANCE_PROFONDEUR_CM,
        'tolerance_largeur'     : TOLERANCE_LARGEUR_CM,
        'seuil_saut_amas'       : SEUIL_SAUT_AMAS_CM,
        'seuil_saut_objet'      : SEUIL_SAUT_OBJET_CM,

        # Navigation
        'cap_initial'           : CAP_INITIAL_DEG,
        'depart_x_cm'           : DEPART_X_CM,
        'depart_y_cm'           : DEPART_Y_CM,
        'distance_manoeuvre_cm' : DISTANCE_MANOEUVRE_CM,
        'distance_saisie_cm'    : DISTANCE_SAISIE_CM,
        'tolerance_approche_cm' : TOLERANCE_APPROCHE_CM,
        'max_essais_approche'   : MAX_ESSAIS_APPROCHE,
        'correction_max_cm'     : CORRECTION_MAX_CM,
        'seuil_rotation_deg'    : SEUIL_ROTATION_DEG,
        'seuil_distance_cm'     : SEUIL_DISTANCE_CM,
        'tranche_surveillance_cm': TRANCHE_SURVEILLANCE_CM,
        'distance_alerte_cm'    : DISTANCE_ALERTE_CM,

        # Recalage
        'recalage_actif'        : RECALAGE_ACTIF,
        'derive_max_cm'         : DERIVE_MAX_CM,
        'recalage_tous_les_n'   : RECALAGE_TOUS_LES_N,

        # Vision
        'mode_vision'           : MODE_VISION,
        'seuil_confiance'       : SEUIL_CONFIANCE,
        'camera_fov_deg'        : CAMERA_FOV_DEG,
        'camera_largeur_px'     : CAMERA_LARGEUR_PX,
        'nb_vues_vote'          : NB_VUES_VOTE,
        'balayage_nb_vues'      : BALAYAGE_NB_VUES,
        'objet_taille_cm'       : OBJET_TAILLE_CM,
        'seuil_angle_droit_deg' : SEUIL_ANGLE_DROIT_DEG,
        'chemin_calibration'    : CHEMIN_CALIBRATION_CAMERA,
    }


# ─────────────────────────────────────────
# Test autonome
#
# python3 pi/config.py
# Affiche les surcharges actives et un extrait des paramètres
# effectifs — utile pour vérifier data/config_local.json sans
# lancer le reste du système. Aucune dépendance au paquet pi.
# ─────────────────────────────────────────

if __name__ == '__main__':
    print("[CONFIG] Fichier de surcharges : {}".format(FICHIER_LOCAL))

    if SURCHARGES_ACTIVES:
        print("[CONFIG] Surcharges actives :")
        for cle, valeur in SURCHARGES_ACTIVES.items():
            print("  {} = {}".format(cle, valeur))
    else:
        print("[CONFIG] Aucune surcharge — valeurs par défaut")

    print("[CONFIG] Entraxe poubelles : {} cm".format(ENTRAXE_POUBELLES_CM))
    print("[CONFIG] Port ESP32 : {} @ {}".format(PORT_USB, BAUDRATE))
