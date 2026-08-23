#Objectif global :  orienter le robot vers l'objet le plus proche de la caméra
# Trouver les objets dans l'image
# Déterminer l'objet le plus proche de la caméra
# Déterminer l'orientation de l'objet par rapport à l'axe de la caméra
# envoyer cette orientation à l'ESP32 pour que le robot puisse s'orienter vers l'objet
# la fonction de correction de dérive retourne l'angle de correction à appliquer à la direction du robot pour qu'il s'oriente vers l'objet le plus proche de la caméra
# Il faudra ajouter cette correction à l'angle de la camera lors de la détection de l'objet


import cv2 as cv
import numpy as np

# Paramètres de la caméra
width_img = 640
height_img = 480

# Paramètres intrinsec de la camera
fx, fy = 567, 567
cx, cy = 320, 240


camera_matrix = np.array([ [567,   0,  320],
                          [ 0,   567, 240],
                          [ 0,    0,   1 ]])

dist_coeffs = np.array([[-0.40748728,  0.28983748, -0.00744492,  0.00181452, -0.19041128]])

# hauteur en pixels de l'arène dans l'image
hauteur = 260  

# Seuil de binarisation après la segmentation
seuil_gris = 15

def determinSeuil(gray):
    #moy=0
    min=255
    max=0   
    #taille=gray.shape[0]*gray.shape[1]
    for j in range(gray.shape[0]):
       for i in  range(gray.shape[1]):
            if gray[j,i] >max:
                max=gray[j,i]
            if min>gray[j,i]:
                min=gray[j,i]
            #moy+=gray[j,i]
    mediane=(min+max)//2
    return mediane



def seuillage(gray,seuil_gris):
    img=gray.copy()
    for j in range(gray.shape[0]):
       for i in  range(gray.shape[1]):
            if gray[j,i] >=seuil_gris:
                img[j,i]=255
            else:
               img[j,i]=0
    return img



def segmentation_color(frame):
    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)

    h_min1 = 35
    h_max1 = 179  
    

    s_min1 = 0
    s_max1 = 167

    v_min1 = 0
    v_max1 = 88

    lower1 = np.array([h_min1 , s_min1 , v_min1])
    upper1 = np.array([h_max1 , s_max1 , v_max1])
    maskColor1 = cv.inRange(hsv, lower1, upper1)

    result = cv.bitwise_and(frame, frame, mask = maskColor1)

    cv.imshow('maskColor1', maskColor1)
    
    cv.imshow('Result', result)
    return result

def segmentation_arena(frame, hauteur): #hauteur en pixels de l'arène dans l'image
    frame_segmented = frame.copy()
    frame_segmented[:frame_segmented.shape[0]-hauteur, :] = 0  # Mettre à zéro la partie supérieure à l'arène
    return frame_segmented


def find_closest_object(contours):
    closest_object = None
    max_area = 0

    for contour in contours:
        rect = cv.minAreaRect(contour)
        _, (w, h), _ = rect

        # Calculate distance from the camera center
        area = w * h

        if area > max_area:
            max_area = area
            closest_object = contour

    return closest_object


def angle_from_optical_axis_cv(closest, camera_matrix, dist_coeffs=np.zeros(5)):
    rect = cv.minAreaRect(closest)
    (px, py), _, _ = rect

    points = np.array([[[px, py]]], dtype=np.float32)
    undistorted = cv.undistortPoints(points, camera_matrix, dist_coeffs)
    x_norm, y_norm = undistorted[0, 0]
    
    angle_x = np.degrees(np.arctan(x_norm))
    angle_y = np.degrees(np.arctan(y_norm))
    angle_total = np.degrees(np.arctan(np.sqrt(x_norm**2 + y_norm**2)))
    if x_norm < 0:
        angle_total = -angle_total  # Si l'objet est à gauche de l'axe optique, l'angle total est négatif
    else:
        angle_total = angle_total  # Si l'objet est à droite de l'axe optique, l'angle total est positif
    
    return angle_x, angle_y, angle_total

def find_object(frame):
    frame_segmented = segmentation_arena(frame, hauteur)

    results=segmentation_color(frame_segmented)
    # Conversion en niveaux de gris
    gray = cv.cvtColor(results,cv.COLOR_BGR2GRAY)

    #Appliquer un flou gaussien pour rendre l'image moins floue
    blur = cv.GaussianBlur(gray,(7,7),cv.BORDER_DEFAULT)

    #Appliquer un seuillage pour que les contours de l'objet soient plus facilement distinguables par le canny
    #seuil_gris = determinSeuil(blur)
    blur_seuille = seuillage(blur , seuil_gris)

    #Edge cascade
    canny = cv.Canny(blur_seuille,50,125)

    #Determination des contours
    contours, hierarchy = cv.findContours(
        canny,
        cv.RETR_EXTERNAL,
        cv.CHAIN_APPROX_SIMPLE
    )
    # verification si des contours ont été trouvés
    if contours is not None and contours != () :        
        #Déterminer l'objet le plus proche de la caméra
        closest_object = find_closest_object(contours)
        orientation_object = angle_from_optical_axis_cv(closest_object, camera_matrix, dist_coeffs)[2]  # Utiliser l'angle radial total
        print(f"Orientation de l'objet le plus proche par rapport à l'axe de la caméra : {orientation_object:.2f}°")
        return orientation_object
    return None

