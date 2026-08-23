# Cours 08 — Vision et identification des formes

## Du pixel à la décision de tri

Le lidar dit **où** sont les choses. Il ne dit jamais **ce qu'elles
sont**. C'est le rôle de la caméra, et c'est la dernière brique
manquante avant que le robot puisse trier.

Ce document présente le problème, les choix techniques disponibles, et
une difficulté que la géométrie de nos objets rend inévitable — il vaut
mieux la connaître avant de constituer le jeu de données.

---

## Table des matières

1. [Le problème](#1-le-problème)
2. [Classification ou détection](#2-classification-ou-détection)
3. [La difficulté propre à nos formes](#3-la-difficulté-propre-à-nos-formes)
4. [Le jeu de données](#4-le-jeu-de-données)
5. [L'augmentation de données](#5-laugmentation-de-données)
6. [L'entraînement](#6-lentraînement)
7. [L'inférence sur le Raspberry Pi](#7-linférence-sur-le-raspberry-pi)
8. [La calibration de la caméra](#8-la-calibration-de-la-caméra)
9. [Le seuil de confiance](#9-le-seuil-de-confiance)
10. [Les stratégies de repli](#10-les-stratégies-de-repli)

---

## 1. Le problème

### 1.1 Ce qu'on demande

Le robot s'est arrêté à quinze centimètres d'un objet. Il prend une
image. Il doit répondre à une question à cinq issues :

```
        cube          → poubelle P1
        pavé droit    → poubelle P2
        sphère        → poubelle P3
        cylindre      → poubelle P4
        autre chose   → ignorer, passer au suivant
```

### 1.2 Pourquoi c'est un problème d'apprentissage

On pourrait imaginer écrire des règles : « si le contour est circulaire,
c'est une sphère ». C'est ce qu'on appelait la vision par ordinateur
classique, et cela fonctionne mal en pratique.

Les raisons sont l'éclairage qui change tout, les ombres qui créent de
faux contours, l'angle de vue qui déforme, et le fond qui varie. Une
règle qui fonctionne dans une pièce échoue dans une autre.

Un réseau de neurones apprend ces variations **depuis des exemples**
plutôt que depuis des règles écrites. C'est ce qui le rend robuste — à
condition que les exemples couvrent les conditions réelles.

### 1.3 La contrainte matérielle

Le modèle tourne sur un Raspberry Pi, sans carte graphique.

```
        Ordinateur avec GPU  : YOLOv8-large, 40 images/seconde
        Raspberry Pi 5       : YOLOv8-nano,  2 à 4 images/seconde
        Raspberry Pi 4       : YOLOv8-nano,  0,5 à 1 image/seconde
```

Heureusement, notre besoin est modeste : **une seule image par objet**, une
fois le robot arrêté. Pas de temps réel, pas de suivi de mouvement. Même
une seconde d'inférence est acceptable.

C'est une contrainte allégée qui ouvre des possibilités — on pourrait même
prendre trois images sous des angles différents et voter, ce qui serait
impensable en temps réel.

---

## 2. Classification ou détection

### 2.1 Deux problèmes distincts

**La classification** répond : « quelle est la classe de cette image ? »
Une image entre, une étiquette sort.

```
        [image] → "cube" (confiance 0,94)
```

**La détection** répond : « quels objets y a-t-il, et où ? » Une image
entre, une liste de boîtes englobantes sort.

```
        [image] → [ {classe: "cube",  boîte: (120,80,60,55), conf: 0,94},
                    {classe: "sphère", boîte: (300,90,40,42), conf: 0,88} ]
```

### 2.2 Le cas favorable à la classification

Notre robot **navigue jusqu'à l'objet** avant de photographier. À quinze
centimètres, un objet de cinq centimètres occupe une bonne partie du
cadre, et il est censé être centré.

Dans ces conditions, la classification suffit — et elle est bien moins
coûteuse.

```
        Classification, MobileNetV2 : ~50 ms sur Pi 5
        Détection, YOLOv8-nano      : ~300 ms sur Pi 5
```

Six fois plus rapide, et un jeu de données bien plus simple à
constituer : il suffit de ranger les images dans des dossiers par classe,
sans tracer de boîtes.

### 2.3 Le cas favorable à la détection

Trois arguments pèsent dans l'autre sens.

**Le centrage latéral.** La boîte englobante donne la position
horizontale de l'objet dans l'image. Combinée à la distance mesurée par le
TF-Luna, elle permet de calculer le décalage réel en centimètres — et donc
de corriger avant la saisie. C'est directement utile, comme le cours 07
l'a montré.

**La robustesse au décentrage.** Si la dérive a mal placé le robot,
l'objet n'est pas au centre. Un classifieur verrait alors surtout du fond
et se tromperait. Un détecteur trouve l'objet où qu'il soit.

**La gestion de plusieurs objets.** Si deux objets sont proches, le
détecteur les sépare et permet de choisir celui qui est visé.

### 2.4 Le choix retenu

**La détection, avec YOLOv8-nano.** L'argument du centrage est décisif :
sans lui, il faudrait le balayage au servo décrit au cours 07, qui prend
plusieurs secondes. Trois cents millisecondes d'inférence contre plusieurs
secondes de balayage, le calcul est vite fait.

Et l'effort supplémentaire de labellisation est modéré : tracer une boîte
autour d'un objet unique et centré prend deux secondes par image.

### 2.5 L'alternative Edge Impulse

Edge Impulse est une plateforme qui simplifie tout le cycle — collecte,
labellisation, entraînement, export. Elle est particulièrement adaptée aux
microcontrôleurs.

Elle serait le bon choix si le modèle devait tourner sur l'ESP32-CAM.
Sur un Raspberry Pi, `ultralytics` offre plus de contrôle et une
documentation plus riche, pour un effort comparable.

Les deux restent des options valables. Edge Impulse a l'avantage d'une
interface graphique qui rend le processus plus lisible pour des
participants découvrant le domaine.

---

## 3. La difficulté propre à nos formes

C'est le point le plus important de ce document, et il faut le voir avant
de photographier quoi que ce soit.

### 3.1 L'ambiguïté cube / pavé droit

Un pavé droit vu par sa face carrée est **indistinguable** d'un cube.

```
        Cube vu de face          Pavé droit vu par sa face carrée

        ┌────────┐               ┌────────┐
        │        │               │        │
        │        │               │        │
        └────────┘               └────────┘

        Ces deux images sont identiques.
```

Aucun réseau de neurones ne peut résoudre cela : l'information n'est pas
dans l'image. C'est une limite **informationnelle**, pas une limite du
modèle.

### 3.2 L'ambiguïté cylindre / pavé droit

Un cylindre vu de côté a un contour rectangulaire.

```
        Cylindre vu de côté      Pavé droit

        ┌────────┐               ┌────────┐
        │        │               │        │
        │        │               │        │
        └────────┘               └────────┘
```

Le contour est le même. Ce qui diffère, c'est l'**ombrage** : un cylindre
présente un dégradé continu de luminosité de son axe vers ses bords, un
pavé présente des faces plates séparées par des arêtes nettes.

### 3.3 L'ambiguïté sphère / cylindre

Un cylindre vu dans l'axe est un cercle, comme une sphère.

```
        Sphère                   Cylindre vu dans l'axe

           ╭────╮                    ╭────╮
          │      │                  │      │
          │      │                  │      │
           ╰────╯                    ╰────╯
```

Là encore, seul l'ombrage distingue : la sphère a un dégradé radial avec
un reflet spéculaire ponctuel, le cylindre vu dans l'axe présente une face
plate uniformément éclairée.

### 3.4 Ce que le réseau peut apprendre

L'ombrage est précisément le genre d'indice qu'un réseau convolutif
apprend bien, à condition que le jeu de données le lui montre.

```
        Sphère    : dégradé radial, reflet ponctuel, aucune arête
        Cylindre  : dégradé linéaire perpendiculaire à l'axe,
                    deux arêtes parallèles
        Cube      : faces uniformes, arêtes nettes, angles droits
        Pavé      : idem cube, mais proportions différentes
```

Cela impose une contrainte forte sur l'éclairage : **il doit produire un
ombrage lisible**. Un éclairage plat et diffus supprime les dégradés et
rend les formes indistinguables. Un éclairage directionnel les révèle.

C'est un point contre-intuitif : pour la vision, un éclairage
« parfaitement uniforme » est souvent le pire.

### 3.5 Les solutions possibles

**Prises de vue multiples.** Le robot pivote de quinze degrés, prend une
seconde image, et combine les deux prédictions. Cela lève la plupart des
ambiguïtés géométriques, au prix d'une rotation et d'une inférence
supplémentaires.

```python
def identifier_avec_vote(nb_vues=3, rotation_deg=15):
    """
    Prend plusieurs images sous des angles légèrement différents
    et retient la classe la plus souvent prédite, pondérée
    par la confiance.
    """
    votes = {}

    for k in range(nb_vues):
        classe, confiance = identifier_une_vue()
        if classe is not None:
            votes[classe] = votes.get(classe, 0) + confiance

        if k < nb_vues - 1:
            esp32_link.tourner_droite(rotation_deg)

    # Revenir à l'orientation initiale
    esp32_link.tourner_gauche(rotation_deg * (nb_vues - 1))

    if not votes:
        return None, 0.0

    meilleure = max(votes, key=votes.get)
    return meilleure, votes[meilleure] / nb_vues
```

**Différenciation par la taille.** Si les objets imprimés ont des tailles
nettement distinctes, la boîte englobante combinée à la distance du
TF-Luna donne la taille réelle — un indice géométrique indépendant de la
forme.

```
        taille_réelle ≈ (largeur_boîte_px / largeur_image_px)
                        × 2 × distance × tan(FOV/2)
```

**Différenciation par la couleur.** Imprimer chaque forme dans une couleur
distincte résout le problème complètement. C'est une forme de triche vis à
vis du problème de reconnaissance de formes, mais c'est une pratique
courante en robotique de compétition — et cela déplace la difficulté vers
d'autres parties du projet, qui en ont assez.

**Le choix pédagogique.** Si l'objectif est d'enseigner la vision, garder
des objets de même couleur et accepter des erreurs est plus instructif. Si
l'objectif est un robot qui fonctionne en démonstration, la couleur est le
choix raisonnable.

C'est une décision à prendre en connaissance de cause, pas à découvrir
après cinq cents images annotées.

---

## 4. Le jeu de données

### 4.1 Combien d'images

Pour cinq classes, avec un modèle pré-entraîné dont on ne réentraîne que
les dernières couches :

```
        Minimum viable      :  50 images par classe  →  250 au total
        Confortable         : 150 images par classe  →  750
        Bon                 : 300 images par classe  → 1500
```

Le minimum viable permet de vérifier que la chaîne fonctionne. Il ne
donnera pas un modèle fiable.

### 4.2 Ce qui compte plus que le nombre

La **variété** compte davantage que la quantité. Trois cents images prises
dans des conditions identiques valent moins que cinquante images variées.

Les dimensions de variation à couvrir :

| Dimension | À faire varier |
|---|---|
| Angle de vue | tourner l'objet, tourner le robot |
| Distance | de 10 à 25 cm autour de la distance nominale |
| Éclairage | jour, soir, lampe, ombre portée |
| Fond | sol de l'arène, mais aussi variations |
| Position dans le cadre | centré, mais aussi décalé |
| Orientation de l'objet | posé sur chaque face possible |

### 4.3 Le piège du jeu de données trop propre

Une erreur fréquente : photographier les objets dans des conditions
idéales et uniformes. Le modèle atteint alors 99 % de précision sur le jeu
de validation — et échoue en démonstration.

La raison est qu'il a appris les conditions du jeu de données, pas les
formes. Ce phénomène s'appelle le **surapprentissage aux conditions
d'acquisition**.

La règle : **les images d'entraînement doivent ressembler aux images de
production**. Idéalement, elles sont prises **par la caméra du robot,
depuis le robot, dans l'arène**.

C'est plus contraignant mais bien plus efficace. Un script de collecte
depuis l'interface web rendrait cela facile — appuyer sur un bouton,
l'image est capturée et rangée.

### 4.4 La classe « autre »

C'est la classe la plus difficile à constituer, car elle doit représenter
« tout ce qui n'est pas les quatre formes ».

```
        Objets à inclure dans « autre » :
            - des objets du quotidien posés au sol
            - des morceaux de l'arène, des câbles
            - le sol nu, vu de près
            - des ombres, des taches
            - les poubelles elles-mêmes, vues de près
```

Le dernier cas est important : si le robot s'arrête trop près d'une
poubelle, il ne doit pas croire y voir un cube.

Une classe « autre » trop pauvre produit un modèle qui **force** une
réponse : il classera un câble comme cylindre, car c'est la classe la plus
proche parmi celles qu'il connaît.

### 4.5 La répartition

```
        Entraînement  : 70 %
        Validation    : 20 %
        Test          : 10 %
```

Le jeu de **validation** sert à surveiller l'entraînement et à choisir le
meilleur point d'arrêt. Le jeu de **test** ne doit être utilisé qu'une
seule fois, à la fin, pour estimer la performance réelle.

Utiliser le jeu de test pour ajuster le modèle revient à le transformer en
jeu de validation, et l'estimation devient optimiste.

### 4.6 La séparation par session

Un piège subtil : si on prend cinquante photos de suite du même cube sous
des angles proches, et qu'on répartit ces cinquante images aléatoirement
entre entraînement et validation, alors des images **presque identiques**
se retrouvent des deux côtés.

Le modèle paraît excellent en validation alors qu'il n'a rien généralisé.

La solution est de séparer **par session de prise de vue**, pas image par
image. Les images d'une même session vont toutes du même côté.

---

## 5. L'augmentation de données

### 5.1 Le principe

Créer artificiellement de nouvelles images en transformant celles qu'on
a. Cela multiplie la taille effective du jeu de données sans nouvelle
prise de vue.

```
        1 image  →  rotation, symétrie, luminosité, bruit, flou
                 →  8 à 10 variantes
```

### 5.2 Les transformations utiles ici

| Transformation | Utile ? | Raison |
|---|---|---|
| Symétrie horizontale | oui | l'objet peut être vu des deux côtés |
| Rotation ±15° | oui | le robot n'est jamais parfaitement aligné |
| Luminosité ±30 % | oui | l'éclairage varie |
| Contraste ±20 % | oui | idem |
| Flou léger | oui | vibrations, mise au point imparfaite |
| Bruit gaussien | oui | capteur en faible lumière |
| Zoom ±20 % | oui | la distance varie |
| Translation ±10 % | oui | le centrage varie |

### 5.3 Les transformations à éviter

**La symétrie verticale.** Elle retournerait l'image, ce qui n'arrive
jamais — le robot est toujours à l'endroit. Cela apprendrait au modèle une
invariance inutile, au détriment de sa capacité à lire l'ombrage.

**La rotation de 90° ou plus.** Même raison.

**Les transformations de couleur extrêmes.** Si on décide de distinguer
les formes par la couleur, les altérer serait contre-productif.

### 5.4 Le point important sur l'ombrage

Puisque l'ombrage est notre indice principal pour distinguer sphère,
cylindre et cube, il faut **le préserver**.

Une augmentation de luminosité modérée le conserve. Une égalisation
d'histogramme agressive le détruit.

C'est un cas où l'augmentation par défaut d'une bibliothèque peut nuire :
il faut choisir les transformations en fonction de ce que le modèle doit
apprendre.

---

## 6. L'entraînement

### 6.1 Où entraîner

**Pas sur le Raspberry Pi.** L'entraînement demande des centaines de fois
plus de calcul que l'inférence.

```
        Pi 5              : plusieurs jours, voire impossible
        Ordinateur portable : quelques heures
        Google Colab (GPU gratuit) : 20 à 40 minutes
```

Google Colab est l'option la plus accessible : un navigateur, un compte
Google, et un GPU gratuit pour quelques heures par jour.

### 6.2 L'apprentissage par transfert

On ne part jamais de zéro. On prend un modèle déjà entraîné sur des
millions d'images — donc qui sait déjà reconnaître des contours, des
textures, des formes générales — et on ne réentraîne que ses dernières
couches sur nos cinq classes.

```
        Depuis zéro          : ~100 000 images nécessaires
        Par transfert        : ~250 images suffisent pour démarrer
```

C'est ce qui rend le projet possible avec un jeu de données modeste.

### 6.3 La commande

```python
from ultralytics import YOLO

# Charger un modèle pré-entraîné
modele = YOLO('yolov8n.pt')          # n = nano, le plus léger

# Entraîner sur notre jeu de données
modele.train(
    data    = 'dataset/data.yaml',
    epochs  = 100,
    imgsz   = 320,                    # résolution réduite pour le Pi
    batch   = 16,
    patience = 20,                    # arrêt anticipé
)
```

### 6.4 Le choix de la résolution

```
        imgsz = 640  → précision maximale, inférence lente
        imgsz = 320  → bon compromis pour le Pi
        imgsz = 224  → très rapide, précision réduite
```

Il faut entraîner à la **même résolution** que celle utilisée en
inférence. Entraîner à 640 puis inférer à 320 dégrade fortement les
performances.

### 6.5 L'arrêt anticipé

```python
patience = 20
```

L'entraînement s'arrête si la performance en validation ne s'améliore plus
pendant vingt époques. Cela évite le **surapprentissage** : au bout d'un
moment, le modèle apprend le bruit du jeu d'entraînement au lieu des
formes.

Le signe caractéristique :

```
        Erreur d'entraînement : continue de baisser
        Erreur de validation  : commence à remonter
                              → c'est là qu'il faut arrêter
```

### 6.6 Lire les résultats

Trois indicateurs à surveiller.

**La précision** — parmi les objets prédits « cube », quelle proportion
en était vraiment ?

**Le rappel** — parmi les cubes réels, quelle proportion a été trouvée ?

**La matrice de confusion** — le plus instructif ici. Elle montre **quelles
classes sont confondues**.

```
                        Prédit
                cube  pavé  sphère  cyl  autre
        cube     42     8      0      0     0
Réel    pavé     11    38      0      1     0     ← confusion cube/pavé
        sphère    0     0     45      5     0     ← confusion sphère/cyl
        cyl       0     2      7     41     0
        autre     1     0      1      2    46
```

Cette matrice confirmerait exactement les ambiguïtés géométriques
annoncées en section 3. Si on la voit apparaître, ce n'est pas un défaut
d'entraînement : c'est une limite de l'information disponible.

---

## 7. L'inférence sur le Raspberry Pi

### 7.1 Les formats de modèle

| Format | Extension | Vitesse sur Pi | Simplicité |
|---|---|---|---|
| PyTorch | `.pt` | lente | très simple |
| ONNX | `.onnx` | 2 à 3× plus rapide | simple |
| NCNN | `.param`/`.bin` | 3 à 4× plus rapide | plus complexe |
| TFLite | `.tflite` | 2 à 3× plus rapide | moyen |

```python
# Export vers ONNX après l'entraînement
modele.export(format='onnx', imgsz=320)
```

Le passage de `.pt` à ONNX est presque gratuit — une ligne — et donne un
gain immédiat. C'est le premier réflexe d'optimisation.

### 7.2 La capture

```python
import cv2

class Camera:
    def __init__(self, index=0, largeur=640, hauteur=480):
        self.capture = cv2.VideoCapture(index)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH,  largeur)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)

    def prendre_image(self, nb_rejets=5):
        """
        Capture une image.

        Les premières images du tampon peuvent être anciennes —
        capturées avant l'arrêt du robot, donc floues. On en
        jette quelques-unes pour obtenir une image fraîche.
        """
        for _ in range(nb_rejets):
            self.capture.read()

        ok, image = self.capture.read()
        return image if ok else None
```

Le rejet des premières images est un détail pratique important. OpenCV
maintient un tampon interne ; sans ce rejet, on récupère une image prise
pendant le déplacement, donc floue.

### 7.3 L'inférence

```python
from ultralytics import YOLO

CLASSES = ['cube', 'pave', 'sphere', 'cylindre', 'autre']
SEUIL_CONFIANCE = 0.60

class Detecteur:
    def __init__(self, chemin_modele='models/yolo/formes.onnx'):
        self.modele = YOLO(chemin_modele, task='detect')

    def identifier(self, image):
        """
        Retourne (classe, confiance, boite) de l'objet le plus
        confiant, ou (None, 0, None) si rien de fiable.

        boite = (x_centre, y_centre, largeur, hauteur) en pixels
        """
        resultats = self.modele(image, imgsz=320, verbose=False)

        meilleure = None
        meilleure_conf = 0.0

        for r in resultats:
            for boite in r.boxes:
                conf = float(boite.conf[0])
                if conf < SEUIL_CONFIANCE:
                    continue
                if conf > meilleure_conf:
                    meilleure_conf = conf
                    classe_idx = int(boite.cls[0])
                    xywh = boite.xywh[0].tolist()
                    meilleure = (CLASSES[classe_idx], conf, xywh)

        if meilleure is None:
            return None, 0.0, None
        return meilleure
```

### 7.4 Le temps d'inférence

```
        Pi 5, ONNX, 320×320  : 250 à 400 ms
        Pi 4, ONNX, 320×320  : 800 ms à 1,5 s
```

Sur Pi 4 — celui des participants — une seconde par objet. Avec cinq
objets, cinq secondes au total sur une mission de plusieurs minutes.
Parfaitement acceptable.

### 7.5 Le premier appel est lent

Le premier appel au modèle inclut son chargement en mémoire et
l'initialisation des bibliothèques — plusieurs secondes.

Il faut donc **précharger** au démarrage du serveur, pas au premier
usage :

```python
# Au démarrage
detecteur = Detecteur()

# Inférence à blanc pour forcer l'initialisation
image_factice = np.zeros((320, 320, 3), dtype=np.uint8)
detecteur.identifier(image_factice)
```

Sans cela, la première identification de la mission prendrait cinq
secondes au lieu d'une, ce qui fausserait tous les timeouts.

---

## 8. La calibration de la caméra

### 8.1 Le besoin

La boîte englobante est en **pixels**. Pour corriger la position du
robot, il faut des **centimètres**.

### 8.2 Le champ de vision

Toute caméra a un champ de vision — *field of view*, FOV — qui est l'angle
total qu'elle couvre.

```
                    ╱│╲
                  ╱  │  ╲
                ╱    │    ╲       FOV horizontal
              ╱      │      ╲
            ╱────────┼────────╲
                  caméra
```

Une webcam USB courante a un FOV horizontal de 55° à 70°. La valeur exacte
figure parfois dans la fiche technique, mais il vaut mieux la **mesurer**.

### 8.3 Mesurer le FOV

```
1. Placer la caméra à une distance connue D d'un mur
2. Marquer les deux points extrêmes visibles dans l'image
3. Mesurer la largeur L entre ces deux marques

        FOV = 2 × atan( L / (2 × D) )
```

Exemple numérique :

```
        D = 50 cm
        L = 62 cm  (largeur visible sur le mur)

        FOV = 2 × atan(62 / 100)
            = 2 × atan(0,62)
            = 2 × 31,8°
            = 63,6°
```

### 8.4 Du pixel à l'angle

```
        écart_pixels = x_objet − (largeur_image / 2)

        angle = (écart_pixels / largeur_image) × FOV
```

Cette formule est une **approximation linéaire**. Le vrai rapport est
tangentiel :

```
        angle_exact = atan( 2 × écart_pixels × tan(FOV/2) / largeur_image )
```

Pour de petits écarts — le cas quand l'objet est presque centré — les deux
formules coïncident. L'approximation linéaire suffit largement.

### 8.5 Du pixel au centimètre

En combinant avec la distance mesurée par le TF-Luna :

```
        décalage_cm = distance_cm × tan(angle)
```

Exemple complet :

```
        Image de 640 pixels de large, FOV = 64°
        Objet détecté au pixel x = 400
        TF-Luna mesure 15 cm

        écart_pixels = 400 − 320 = 80
        angle = (80 / 640) × 64° = 8°
        décalage = 15 × tan(8°) = 15 × 0,1405 = 2,1 cm

        → l'objet est 2,1 cm à droite du centre du robot
```

### 8.6 La correction

```python
def corriger_centrage(boite, distance_cm, largeur_image, fov_deg):
    """
    Calcule et applique la correction latérale nécessaire
    pour centrer l'objet devant la pince.
    """
    x_centre_objet = boite[0]
    ecart_px = x_centre_objet - largeur_image / 2

    angle_deg = (ecart_px / largeur_image) * fov_deg
    decalage_cm = distance_cm * math.tan(math.radians(angle_deg))

    if abs(decalage_cm) < TOLERANCE_CENTRAGE_CM:
        return True                       # déjà bien centré

    # Corriger par une rotation puis une avance
    # (le robot ne peut pas se déplacer latéralement)
    if angle_deg > 0:
        esp32_link.tourner_droite(abs(angle_deg))
    else:
        esp32_link.tourner_gauche(abs(angle_deg))

    return False       # à revérifier après la rotation
```

### 8.7 La limite du robot différentiel

Notre robot ne peut pas se déplacer **latéralement** : il ne sait
qu'avancer, reculer et pivoter.

Corriger un décalage de 2 cm demande donc de pivoter, avancer, puis
repivoter — trois mouvements, avec leur propre imprécision.

Une approche plus simple et souvent suffisante : **pivoter pour viser
l'objet**, puis avancer droit dessus. On ne corrige pas le décalage, on
change de direction.

```
        Avant                      Après rotation
        
        ●  ◎                       ●
        │  ↑ décalé                 ╲
        │                            ╲◎  visé de face
```

C'est moins précis en position finale, mais bien plus simple et plus
rapide. C'est le choix que je recommanderais pour une première version.

---

## 9. Le seuil de confiance

### 9.1 Le compromis

Chaque prédiction est accompagnée d'une confiance entre 0 et 1. Le seuil
détermine ce qu'on accepte.

```
        Seuil bas (0,3)   → beaucoup de détections, beaucoup d'erreurs
        Seuil haut (0,8)  → peu de détections, mais fiables
```

### 9.2 Quel est le coût de chaque erreur

C'est la bonne question pour choisir le seuil.

**Un faux positif** — croire voir un cube là où il n'y en a pas. Le robot
tente une saisie inutile, ou dépose dans la mauvaise poubelle. Coût :
quelques dizaines de secondes, et une erreur visible.

**Un faux négatif** — ne pas reconnaître un cube réel. Le robot ignore
l'objet et passe au suivant. Coût : un objet non trié.

Dans notre cas, un **faux positif est plus coûteux** qu'un faux négatif :
déposer un objet dans la mauvaise poubelle est plus visible qu'oublier un
objet.

Cela plaide pour un seuil **plutôt élevé** — 0,6 à 0,7.

### 9.3 La deuxième chance

Un seuil élevé combiné à une seconde tentative offre le meilleur des deux
mondes :

```python
def identifier_avec_seconde_chance():
    """
    Tente une identification. Si la confiance est insuffisante,
    prend une seconde image après un léger repositionnement.
    """
    classe, conf, boite = detecteur.identifier(camera.prendre_image())

    if conf >= SEUIL_CONFIANCE:
        return classe, conf, boite

    # Repositionnement léger et nouvelle tentative
    etat.journaliser("Confiance {:.2f} — nouvelle tentative".format(conf))
    esp32_link.reculer(3)
    esp32_link.avancer(3)

    return detecteur.identifier(camera.prendre_image())
```

Le recul puis l'avance change légèrement l'angle et l'éclairage — souvent
assez pour lever une ambiguïté.

---

## 10. Les stratégies de repli

### 10.1 Le principe

La vision est la brique la plus incertaine du système. Elle dépend de
l'éclairage, de la qualité du jeu de données, de la géométrie des objets.
Il faut donc prévoir ce qui se passe quand elle échoue.

### 10.2 Le tableau des replis

| Situation | Réponse |
|---|---|
| Aucune détection au-dessus du seuil | seconde tentative, puis ignorer l'objet |
| Classe « autre » détectée | ignorer, passer au suivant |
| Deux classes à confiance proche | prise de vue multiple avec vote |
| Caméra non détectée au démarrage | avertir, mode sans vision |
| Inférence trop lente | réduire `imgsz`, ou passer en classification |

### 10.3 Le mode sans vision

Il vaut la peine de prévoir un mode dégradé où la vision est absente. Le
robot navigue alors vers chaque objet et le dépose dans une poubelle par
défaut — ou signale simplement qu'il l'a trouvé.

Cela permet de **démontrer la cartographie et la navigation** même si le
modèle n'est pas prêt. C'est une assurance utile pour une démonstration à
date fixe.

```python
MODE_VISION = True         # dans config.py

if MODE_VISION and detecteur is not None:
    classe, conf, boite = detecteur.identifier(image)
else:
    classe = 'inconnu'
    etat.journaliser("Mode sans vision — objet non identifié")
```

### 10.4 Le journal des décisions

Chaque identification devrait être journalisée avec sa confiance, et
idéalement l'image sauvegardée.

```python
etat.journaliser("Objet identifié : {} (confiance {:.2f})".format(
    classe, conf))

if SAUVEGARDER_IMAGES:
    horodatage = time.strftime('%H%M%S')
    cv2.imwrite('data/images/{}_{}_{:.2f}.jpg'.format(
        horodatage, classe, conf), image)
```

Ces images ont deux usages. Elles permettent de **comprendre les erreurs**
après une démonstration. Et elles **enrichissent le jeu de données** : les
images ratées sont précisément celles dont le modèle a besoin pour
progresser.

C'est un cycle vertueux : chaque échec devient une donnée d'entraînement.

---

## Récapitulatif des formules

| Objet | Formule |
|---|---|
| FOV mesuré | `FOV = 2·atan(L / 2D)` |
| Pixel → angle, approché | `angle = (écart_px / largeur_px) × FOV` |
| Pixel → angle, exact | `angle = atan(2·écart_px·tan(FOV/2) / largeur_px)` |
| Angle → décalage | `décalage = distance × tan(angle)` |
| Taille réelle estimée | `(largeur_boîte / largeur_image) × 2·distance·tan(FOV/2)` |

---

## Ce qu'il faut retenir

**Le lidar dit où, la caméra dit quoi.** Aucun des deux ne remplace
l'autre.

**Détection plutôt que classification**, parce que la boîte englobante
sert au centrage — et que le centrage par balayage au servo coûte bien
plus cher que trois cents millisecondes d'inférence.

**Nos quatre formes sont géométriquement ambiguës.** Cube et pavé vus de
face sont identiques ; cylindre de côté ressemble à un pavé ; cylindre dans
l'axe ressemble à une sphère. Seul l'**ombrage** les distingue — donc
l'éclairage doit être directionnel, jamais plat.

**Le jeu de données doit ressembler à la production.** Images prises par la
caméra du robot, dans l'arène, sous des éclairages variés. Un jeu trop
propre donne un modèle qui échoue en démonstration.

**Séparer entraînement et validation par session**, pas image par image —
sinon des images quasi identiques se retrouvent des deux côtés et
l'évaluation devient fausse.

**Un faux positif coûte plus qu'un faux négatif.** D'où un seuil de
confiance élevé, compensé par une seconde tentative.

**Prévoir un mode sans vision.** Il permet de démontrer la cartographie et
la navigation même si le modèle n'est pas prêt.

**Sauvegarder les images d'inférence.** Les échecs d'aujourd'hui sont les
données d'entraînement de demain.

Le dernier fichier, `cours_09_configuration.md`, traite du système de
paramètres ajustables, de l'assemblage complet de la mission, et de la
liste de vérification avant démonstration.
