# Ce sera principalement en trois phases :
# Calibration préalable : déterminer les distances optimales pour chaque objet à atteindre, en fonction de la position du robot et de l'objet de manière physique. Cela permettra de créer une table de correspondance entre les distances et les angles optimaux pour chaque objet.
# Simulation : modéliser le robot actuel à travers son modèle cinématique directe
# Déploiement : utiliser les angles optimaux obtenus grâce à la simulation pour des distances précises de chaque objet à atteindre.

#Fonctions : 
# main()
# select_action() // agent
# reward_function()  // Environnement :  action, q_table
# update_q_table()  // Agent :  action, reward, q_table

# Amélioration de la simulation

import numpy as np
import matplotlib.pyplot as plt
import random as rd



#Fonction de mise à jour des valeurs estimées des actions a pour chaque bandit
def update_Qa(tab_Qa, act_chosen, R_act_chosen):

  # mettre à jour le nombre de sélection de l'action choisi depuis le début de l'épisode
  tab_Qa[act_chosen,1] += 1
  tab_Qa[act_chosen,0] = (tab_Qa[act_chosen,0] * (tab_Qa[act_chosen,1] - 1) + R_act_chosen )/tab_Qa[act_chosen,1]

#Fonction de mise à jour des valeurs de la table des Rt ( t : le pas )
def update_Rewardmean(tab_Rmean, R_act_chosen, step):
  tab_Rmean[step] = R_act_chosen

def update_distance(tab_distance, distance_pince_objet, step):
  tab_distance[step] = distance_pince_objet

def execute_action(act_chosen, angle_actu, actions):
  # Simuler l'exécution de l'action choisie (par exemple, ajuster l'angle du robot)
  angle_next = actions[act_chosen]  #angle_actu + actions[act_chosen] 
  return angle_next

def forward_k(angle_actu):
    angle_radians = np.radians(angle_actu)
    l1 = 0.078 
    l2 = 0.066
    l3 = 0.121
    disth_pince_base = l3*np.cos(180 - angle_radians + np.arccos(((l1**2 + l3**2) - l2**2)/(2*l1*l3)))
    distv_pince_base = l3*np.sin(180 - angle_radians + np.arccos(((l1**2 + l3**2) - l2**2)/(2*l1*l3)))
    return disth_pince_base, distv_pince_base
  

#Fonction de récompense pour l'action At
def reward(distance_objet, angle_actu, angle_next):
    tolerance = 0.001
    disth_prev,_ = forward_k(angle_actu)
    disth_next,_ = forward_k(angle_next)
    dist = distance_objet - disth_next
    dist_prev = distance_objet - disth_prev
    bonus = (abs(dist_prev) - dist)*5
    r = -abs(dist) + bonus
    done = abs(dist) <= tolerance
    if done:
       r += 20
    return r, dist, done

# Fonction de sélection d'action selon la stratégie e-greedy
# [-2, -1, 0, 1, 2] : index_actions = [0, 1, 2, 3, 4]
def e_greedy(tab_Qa, index_actions, eps):
  r = rd.uniform(0,1)
  if r <= eps :
    index_chosen = rd.choice(index_actions)
  else :
    index_chosen = np.argmax(tab_Qa[:, 0])

  return index_chosen

def plot_performance(tab_Rmean, tab_distance, window=None, title_suffix=""):
    """Affiche Reward et Distance avec courbe brute (bruitée) + moyenne mobile (tendance)."""
    
    n = len(tab_Rmean)
    if window is None:
        window = max(5, min(100, n // 20))  # fenêtre adaptative

    def moving_average(data, w):
        return np.convolve(data, np.ones(w) / w, mode='valid')

    Rmean_smooth = moving_average(tab_Rmean, window)
    distance_smooth = moving_average(tab_distance, window)
    x_smooth = np.arange(window - 1, n)

    fig, axs = plt.subplots(2, 1, figsize=(9, 7), sharex=True)

    axs[0].plot(tab_Rmean, alpha=0.25, color='gray', label='Reward brut')
    axs[0].plot(x_smooth, Rmean_smooth, color='blue', linewidth=2, label=f'Moyenne mobile (w={window})')
    axs[0].set_ylabel('Reward')
    axs[0].set_title(f'Reward over time {title_suffix}')
    axs[0].legend()
    axs[0].grid(alpha=0.3)

    axs[1].plot(tab_distance, alpha=0.25, color='gray', label='Distance brute')
    axs[1].plot(x_smooth, distance_smooth, color='red', linewidth=2, label=f'Moyenne mobile (w={window})')
    axs[1].set_ylabel('Distance')
    axs[1].set_xlabel('Steps')
    axs[1].set_title(f'Distance to target over time {title_suffix}')
    axs[1].legend()
    axs[1].grid(alpha=0.3)

    plt.tight_layout()
    plt.show()


def main_absolute(ecart_action, distance_robot_objet, n_steps= 2000, eps=0.1):
    # Initialisation des paramètres
    #position_actu = 0 
    angle_actu = 90 # angle actuel du robot (angle)

    # nombre d'actions possibles 
    n_actions =(180 - 90)//ecart_action

    # tableau des valeurs estimées des actions et du nombre de fois que chaque action a été choisie
    tab_Qa = np.zeros((n_actions, 2)) 

    # tableau des récompenses moyennes pour chaque pas
    tab_Rmean = np.zeros(n_steps) 

    # tableau des distances entre le robot et l'objet pour chaque pas
    tab_distance = np.zeros(n_steps)

    # Définir les actions possibles en fonction du pas angulaire
    actions  = np.arange(90, 181, ecart_action) 

    #Index des actions possibles
    index_actions = np.arange(n_actions) 
    n = n_steps//10

    for step in range(n_steps):
        act_chosen = e_greedy(tab_Qa, index_actions, eps)
        #print("Action choisie : ", actions[act_chosen])
        angle_next = execute_action(act_chosen, angle_actu, actions) # exécuter l'action choisie (simuler le mouvement du robot)
        #print("Angle suivant :", angle_next)
        R_act_chosen, distance_pince_objet, done = reward(distance_robot_objet, angle_actu, angle_next) # calculer la récompense pour l'action choisie
        #print("Distance pince objet : ",distance_pince_objet)
        update_Qa(tab_Qa, act_chosen, R_act_chosen)
        update_Rewardmean(tab_Rmean, R_act_chosen, step)
        update_distance(tab_distance,distance_pince_objet, step) # mettre à jour la distance entre le robot et l'objet
        angle_actu = angle_next
        #if done: 
        #    break
        if step % n == 0 and step != 0:
          eps -= 0.1
          print("Epsilon : ",eps)
    print("Distance robot objet : ",distance_robot_objet*100 + 5.1,"-- Angle : ",actions[np.argmax(tab_Qa[: ,0])])
    plot_performance(tab_Rmean, tab_distance, title_suffix="(main_absolute)")  # adapter le suffixe selon la fonction

ecart_action = 2
distance_robot_objet = 0.115 # cylindre 178
pose_vertical_objet = 0.02
n_steps = 2000 
eps = 1
main_absolute(ecart_action, distance_robot_objet , n_steps, eps)

