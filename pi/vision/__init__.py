# __init__.py
# Paquet vision — capture et identification
# Projet Robot Voiture EEIA 2026
#
# L'import de Camera est TOLERANT : si OpenCV est absent ou si
# camera.py manque, le paquet reste importable et Camera vaut
# None. Le serveur web demarre alors normalement, en mode sans
# vision, au lieu de refuser de se lancer.
#
# C'est le meme principe que le repli des modules de l'atelier :
# un composant manquant degrade le systeme, il ne l'arrete pas.

try:
    from pi.vision.camera import Camera
    CAMERA_DISPONIBLE = True
except Exception as _e:          # ImportError, ou erreur dans camera.py
    Camera = None
    CAMERA_DISPONIBLE = False
    _RAISON = str(_e)
    print("[VISION] Camera indisponible : {}".format(_RAISON))

__all__ = ['Camera', 'CAMERA_DISPONIBLE']
