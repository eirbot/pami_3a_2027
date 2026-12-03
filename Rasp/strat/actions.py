"""Actions de haut niveau appelées par les stratégies : déplacements en ligne droite avec symétrie
d'équipe (l'ESP s'arrête seul devant un obstacle LiDAR), actions de jeu. Le matériel vient de hardware.py
(None en simulation : chaque action le tolère)."""
import time

import hardware
import shared
from core import frames

MANUEL_RELANCES_S = 20.0  # GoTo hors match bloqué par un obstacle : abandon après ce délai


class RobotActions:
    def __init__(self):
        self.base_pos = None  # première pose set_pos (côté BLEUE), pour GoBase

    @property
    def is_yellow(self):
        return shared.state["team"] == "JAUNE"

    def _check_abort(self, manual=False):
        """Interrompt la stratégie (exception) si le match est arrêté."""
        if not manual and not shared.state["match_running"]:
            raise Exception("Stop")

    def _apply_sym(self, x, y, theta=None):
        """Coordonnées écrites côté BLEUE -> coordonnées réelles de l'équipe courante (core/frames.py)."""
        return frames.mirror_for_team(x, y, theta, team=shared.state["team"])
    
    def set_pos(self, x, y, theta):
        """
        Définit la position du robot (Triche / Recalage).
        Remet à zéro l'odométrie de l'ESP32 et la localisation.
        """
        # On mémorise la première position comme étant la "Base" pour le retour fin de match
        if self.base_pos is None:
            self.base_pos = (x, y, theta)
            print(f"[ACTION] Base enregistrée : ({x}, {y}, {theta}°)")

        # 1. Calcul de la position réelle (Symétrie équipe)
        real_x, real_y, real_theta = self._apply_sym(x, y, theta)
        
        print(f"[ACTION] SET_POS -> ({real_x}, {real_y}, {real_theta}°)")

        # 2. Envoi à l'ESP32 (Reset Odométrie) + remise à zéro de la localisation
        if hardware.esp:
            hardware.esp.set_pos(real_x, real_y, real_theta)
        else:
            shared.set_known_pose(real_x, real_y, real_theta)
            print("[SIMU] SET_POS virtuel (Pas de com)")


    def goto(self, x, y, theta, manual=False, real=False, retry=True, vitesse=1.0):
        """Déplacement en ligne droite (rotation, avance, rotation) : un GoTo de l'ESP.

        retry : relance tant que l'ESP l'annule (obstacle) ; sinon renvoie False au premier refus.
        Hors match (manual), abandon après MANUEL_RELANCES_S de refus (avant : relancé sans fin).
        vitesse : facteur ]0, 1] sur vitesses et accélérations (lent : sans glissement).
        """
        self._check_abort(manual=manual)

        if not real:
            real_x, real_y, real_theta = self._apply_sym(x, y, theta)
        else:
            real_x, real_y, real_theta = x, y, theta

        if not hardware.esp:
            print("[SIMU] GOTO virtuel (Pas de com)")
            return True
        shared.evenement("goto", x=round(real_x), y=round(real_y), theta=round(real_theta, 1))
        success = hardware.esp.goto(real_x, real_y, real_theta, manual=manual, vitesse=vitesse)
        premier_refus = time.time()
        while not success and retry:
            if manual and shared.state.get("fsm_state") == "STOPPED":
                break
            if manual and time.time() - premier_refus > MANUEL_RELANCES_S:
                print(f"[ACTION] GOTO abandonné : bloqué depuis plus de {MANUEL_RELANCES_S:.0f} s")
                break
            if not manual and not shared.state.get("match_running", False):
                break
            print(f"[ACTION] 🔄 GOTO annulé par l'ESP (Obstacle), recalcul et relance vers ({real_x}, {real_y}, {real_theta}°)")
            self._check_abort(manual=manual)
            time.sleep(0.5)
            success = hardware.esp.goto(real_x, real_y, real_theta, manual=manual, vitesse=vitesse)
        if not success:
            shared.evenement("goto_annule", x=round(real_x), y=round(real_y))
        return success

    def set_speed(self, vx, vtheta):
        """Consigne de vitesse pour contrôle joystick."""
        if hardware.esp:
            hardware.esp.set_speed(vx, vtheta)
        else:
            print(f"[SIMU] SET_SPEED ({vx}, {vtheta}) virtuel")

    def stop(self):
        print("[ACTION] STOP")
        if hardware.esp:
            hardware.esp.stop_robot()
        else:
            print("[SIMU] STOP virtuel (Pas de com)")

    def set_lidar_state(self, val):
        """Définit l'état du LiDAR sur l'ESP32 (0: Libre, 1: Stop, 2: Front, 3: Back)"""
        if hardware.esp:
            hardware.esp.set_lidar_state(val)
        else:
            print(f"[SIMU] SET LIDAR STATE {val} virtuel")

    # --- Actions de jeu ----------------------------------------------------------------
    # Actions de 2025 (Kapla, thermomètre) vidées : les noms restent (stratégies
    # existantes), le contenu est à redéfinir pour 2027.

    def _a_definir(self, nom):
        self._check_abort()
        print(f"[ACTION] {nom} : action à définir (2027)")

    def approcheKapla(self) -> bool:
        """Approche visuelle d'un élément de jeu. Retourne True si l'alignement a réussi."""
        self._a_definir("approcheKapla")
        return False

    def thermometre(self):
        self._a_definir("thermometre")

    def attendre(self, secondes: float):
        """Attend un nombre de secondes (interruptible par abort)."""
        self._check_abort()
        print(f"[ACTION] Attente de {secondes}s...")
        fin = time.time() + secondes
        while time.time() < fin:
            self._check_abort()
            time.sleep(0.05)

    def prendreKapla(self):
        self._a_definir("prendreKapla")

    def poseKapla(self):
        self._a_definir("poseKapla")

    def pousse_kapla(self):
        self._a_definir("pousse_kapla")

    def GoBase(self):
        print("⚡ RETOUR BASE")
        if self.base_pos:
            bx, by, bt = self.base_pos
            # On revient aux coordonnées de départ avec un angle inversé (180°)
            target_theta = (bt + 0)
            # Normalisation entre -180 et 180 (optionnel mais propre)
            while target_theta > 180: target_theta -= 360
            while target_theta <= -180: target_theta += 360
            
            self.goto(bx + 650, by + 100, target_theta)
            self.goto(bx, by + 100, target_theta)
        else:
            # Fallback historique si set_pos n'a pas été appelé
            self.goto(250, 0, 180)
        time.sleep(1)

    def wait_until_and_return(self, target_second):
        self._check_abort()
        print(f"[ACTION] Attente de la seconde {target_second} pour retour base...")
        while shared.state["match_running"]:
            elapsed = time.time() - shared.state["start_time"]
            if elapsed >= target_second:
                break
            time.sleep(0.5)
        self.GoBase()

    def cmd_actionneurs(self, command_string=None, act1=None, act2=None, act3=None, act4=None):
        """
        Accès au module Actionneur dédié.
        """
        self._check_abort()
        if hardware.actionneurs:
            if command_string is not None:
                hardware.actionneurs.send_raw(command_string)
            else:
                hardware.actionneurs.send_cmd(act1, act2, act3, act4)
        else:
            print("[SIMU] Pas d'interface Actionneur connectée (Mode sans matériel).")