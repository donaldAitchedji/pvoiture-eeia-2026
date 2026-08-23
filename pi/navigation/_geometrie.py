# _geometrie.py
# Fonctions géométriques internes
# Projet Robot Voiture EEIA 2026
#
# ─────────────────────────────────────────────────────────────────
#  MODULE INTERNE — ne pas importer depuis l'extérieur du paquet
#
#  Ce module contient toute la géométrie du projet : conversions de
#  repères, régression linéaire, produits scalaires et vectoriels.
#  Il est délibérément isolé pour que le reste du code n'ait jamais
#  à manipuler d'angles ni de coordonnées brutes.
#
#  Voir cours_04_cartographie.md pour les démonstrations.
# ─────────────────────────────────────────────────────────────────

import math


# ═════════════════════════════════════════
# Conversions polaire ↔ cartésien
# ═════════════════════════════════════════

def polaire_vers_cartesien(angle_deg, distance):
    """
    Convertit un point polaire en coordonnées cartésiennes.

        x = d · cos(θ)
        y = d · sin(θ)

    L'angle est en degrés ; la conversion en radians est faite ici,
    une fois pour toutes, pour qu'on n'ait jamais à y penser ailleurs.
    """
    rad = math.radians(angle_deg)
    return (distance * math.cos(rad), distance * math.sin(rad))


def cartesien_vers_polaire(x, y):
    """
    Conversion inverse.

        d = √(x² + y²)
        θ = atan2(y, x)     en degrés

    atan2 gère les quatre quadrants et le cas x = 0.
    """
    return (math.hypot(x, y), math.degrees(math.atan2(y, x)))


# ═════════════════════════════════════════
# Angles
# ═════════════════════════════════════════

def normaliser_angle(angle_deg):
    """
    Ramène un angle dans l'intervalle ]-180°, +180°].

    Garantit qu'on tourne toujours du plus petit côté :
        -340°  →  +20°
        +350°  →  -10°
    """
    return (angle_deg + 180.0) % 360.0 - 180.0


def ecart_angulaire(angle_a, angle_b):
    """
    Plus petit écart entre deux angles, signé.
    Positif si b est dans le sens antihoraire depuis a.
    """
    return normaliser_angle(angle_b - angle_a)


def angle_occupe(demi_largeur, distance):
    """
    Angle sous lequel un objet est vu, en degrés.

        α = 2 · atan(demi_largeur / distance)

    Sert à estimer combien de points de scan un objet produira.
    """
    if distance <= 0:
        return 0.0
    return 2.0 * math.degrees(math.atan(demi_largeur / distance))


# ═════════════════════════════════════════
# Vecteurs
# ═════════════════════════════════════════

def produit_scalaire(a, b):
    """Produit scalaire de deux vecteurs 2D."""
    return a[0] * b[0] + a[1] * b[1]


def produit_vectoriel(a, b):
    """
    Composante z du produit vectoriel de deux vecteurs 2D.

        a × b = a_x · b_y − a_y · b_x

    Son SIGNE indique le sens de rotation de a vers b :
        positif → sens antihoraire (base directe)
        négatif → sens horaire
    """
    return a[0] * b[1] - a[1] * b[0]


def normale(u):
    """
    Vecteur normal à u, obtenu par rotation de +90°.

        u = (u_x, u_y)  →  n = (−u_y, u_x)
    """
    return (-u[1], u[0])


def normaliser_vecteur(v):
    """Retourne un vecteur unitaire de même direction."""
    longueur = math.hypot(v[0], v[1])
    if longueur < 1e-9:
        return (1.0, 0.0)
    return (v[0] / longueur, v[1] / longueur)


def opposer(u):
    """Retourne le vecteur opposé."""
    return (-u[0], -u[1])


# ═════════════════════════════════════════
# Régression linéaire par direction principale
# ═════════════════════════════════════════

def direction_principale(points):
    """
    Trouve la meilleure droite passant par un nuage de points.

    Contrairement à la régression y = ax + b, cette méthode
    fonctionne pour TOUTES les orientations, y compris verticale
    où la pente tendrait vers l'infini.

    Principe — on cherche la direction qui maximise l'étalement :

        centre = moyenne des points
        S_xx = Σ(x − x̄)²
        S_yy = Σ(y − ȳ)²
        S_xy = Σ(x − x̄)(y − ȳ)
        α    = ½ · atan2(2·S_xy , S_xx − S_yy)
        u    = (cos α, sin α)

    Retourne (centre, u) où centre est un point de la droite
    et u son vecteur directeur unitaire.

    Le SENS de u est arbitraire — voir orienter_vecteur().
    """
    n = len(points)
    if n < 2:
        return ((0.0, 0.0), (1.0, 0.0))

    x_moy = sum(p[0] for p in points) / n
    y_moy = sum(p[1] for p in points) / n

    s_xx = 0.0
    s_yy = 0.0
    s_xy = 0.0

    for x, y in points:
        dx = x - x_moy
        dy = y - y_moy
        s_xx += dx * dx
        s_yy += dy * dy
        s_xy += dx * dy

    alpha = 0.5 * math.atan2(2.0 * s_xy, s_xx - s_yy)
    u = (math.cos(alpha), math.sin(alpha))

    return ((x_moy, y_moy), u)


def ecart_rms(points, centre, u):
    """
    Écart quadratique moyen des points à la droite.

    Mesure la qualité de l'alignement : proche de zéro pour des
    points parfaitement alignés, grand pour un nuage désorganisé.

        écart_k = |(p_k − centre) · n|
        RMS     = √( Σ écart_k² / n )
    """
    if not points:
        return 0.0

    n_vec = normale(u)
    somme = 0.0

    for x, y in points:
        d = (x - centre[0]) * n_vec[0] + (y - centre[1]) * n_vec[1]
        somme += d * d

    return math.sqrt(somme / len(points))


def orienter_vecteur(u, reference):
    """
    Fixe le sens d'un vecteur directeur de façon déterministe.

    La régression retourne u ou −u de façon imprévisible. Cette
    fonction impose que le couple (u, reference) forme une base
    DIRECTE, en testant le signe du produit vectoriel.

    Dans le projet, `reference` est le vecteur qui va du mur vers
    le robot. Comme le robot est toujours à l'intérieur de l'arène,
    ce vecteur pointe toujours du même côté — et l'orientation
    obtenue est donc invariante.

    Voir cours_04, section 10.
    """
    if produit_vectoriel(u, reference) < 0:
        return opposer(u)
    return u


# ═════════════════════════════════════════
# Repère lié à une droite
# ═════════════════════════════════════════

def vers_repere_droite(point, centre, u):
    """
    Exprime un point dans le repère d'une droite.

        s = (p − centre) · u        position LE LONG de la droite
        h = (p − centre) · n        distance À la droite

    Ce changement de repère est ce qui transforme la détection des
    poubelles en un problème à une dimension : chercher des
    renflements dans le profil h(s).
    """
    n_vec = normale(u)
    dx = point[0] - centre[0]
    dy = point[1] - centre[1]

    s = dx * u[0]     + dy * u[1]
    h = dx * n_vec[0] + dy * n_vec[1]

    return (s, h)


def depuis_repere_droite(s, h, centre, u):
    """
    Conversion inverse : du repère de la droite vers le plan.

        p = centre + s·u + h·n
    """
    n_vec = normale(u)
    x = centre[0] + s * u[0] + h * n_vec[0]
    y = centre[1] + s * u[1] + h * n_vec[1]
    return (x, y)


# ═════════════════════════════════════════
# Distances
# ═════════════════════════════════════════

def distance(a, b):
    """Distance euclidienne entre deux points."""
    return math.hypot(b[0] - a[0], b[1] - a[1])


def distance_octile(dx, dy):
    """
    Distance sur une grille à connexité 8, avec coût √2
    en diagonale.

        h = max(dx,dy) + (√2 − 1) · min(dx,dy)

    C'est l'heuristique admissible la plus serrée pour ce modèle
    de déplacement — elle est même exacte en terrain dégagé.
    """
    dx = abs(dx)
    dy = abs(dy)
    return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)


# ═════════════════════════════════════════
# Regroupement
# ═════════════════════════════════════════

def grouper_par_proximite(valeurs, seuil):
    """
    Regroupe des valeurs numériques triées en amas séparés
    par au moins `seuil`.

    Utilisé pour découper le profil d'un mur en segments
    correspondant aux poubelles.

    Retourne une liste de listes d'indices.
    """
    if not valeurs:
        return []

    indices_tries = sorted(range(len(valeurs)), key=lambda k: valeurs[k])

    groupes = [[indices_tries[0]]]

    for k in indices_tries[1:]:
        precedent = groupes[-1][-1]
        if abs(valeurs[k] - valeurs[precedent]) <= seuil:
            groupes[-1].append(k)
        else:
            groupes.append([k])

    return groupes


# ─────────────────────────────────────────
# Test autonome
#
# python3 pi/navigation/_geometrie.py
# Vérifie quelques conversions sur des cas connus. Module sans
# dépendance au paquet pi, déjà exécutable directement.
# ─────────────────────────────────────────

if __name__ == '__main__':
    print("[GEOMETRIE] Test autonome — vérifications sur cas connus")

    cas = [(0, 100, 100, 0), (90, 100, 0, 100), (180, 100, -100, 0)]
    for angle, distance, x_attendu, y_attendu in cas:
        x, y = polaire_vers_cartesien(angle, distance)
        ok = abs(x - x_attendu) < 0.5 and abs(y - y_attendu) < 0.5
        print("  {:3d}° à {:3d} cm → x={:7.1f} y={:7.1f}   {}".format(
            angle, distance, x, y, "OK" if ok else "ÉCHEC"))

    print("  normaliser_angle(-340) = {}  (attendu 20.0)".format(
        normaliser_angle(-340)))
    print("  normaliser_angle(350)  = {}  (attendu -10.0)".format(
        normaliser_angle(350)))