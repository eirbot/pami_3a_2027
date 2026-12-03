import os
import time
from collections import deque

from core.config_store import ConfigError, ConfigStore
from core.match_state import MatchError, MatchState
from core.localisation import Localisation

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
# ROBOT_CONFIG : autre fichier de config (tests, simulation)
CONFIG_PATH = os.environ.get("ROBOT_CONFIG", os.path.join(BASE_DIR, "config.json"))

strategies_list = {}

# Config du robot : source unique de vérité (validée, enregistrée par core/config_store.py).
# `cfg` est le dict de config_store, modifié en place : il reste toujours à jour.
config_store = ConfigStore(CONFIG_PATH)
cfg = config_store.data

robot = None          # RobotActions unique (créé par main_robot.py) : commandes hors stratégie
sys_info = {}         # santé du robot (taches.py, 1 Hz) : CPU, tension, check-list

# Le matériel (ESP) est démarré par hardware.start(), appelé par main_robot.py.

# LiDAR partagé
lidar_bin = None
lidar_points = []     # points du dernier tour (repère table, hors table retirés) : boîte noire
lidar_points_t = 0.0  # instant de ce tour (0 = jamais)

def die_with_parent():
    """preexec_fn pour les Popen : le fils reçoit SIGTERM si le thread qui l'a lancé meurt
    (stop.sh tue main_robot.py par SIGTERM, sans passer par ses blocs finally)."""
    try:
        import ctypes, signal
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)  # PR_SET_PDEATHSIG
    except Exception:
        pass
lidar_process = None

# Etat Global Partagé. Les champs du match (fsm_state, match_running, tirette, timer_str,
# team, strat_id, test_mode...) sont écrits UNIQUEMENT par `match` (core/match_state.py) :
# le reste du code les lit ici, et appelle les méthodes de `match` pour les modifier.
state = {
    "config": cfg,
    "lidar_mode": cfg.get("lidar_mode", "MATCH"),
    "signal": None,  # dernier signal d'état du match (couleur d'équipe, alerte...), cf. signal()
}

# Les effets matériels (signal d'état, moteurs, actionneurs) sont branchés par main_robot.py
match = MatchState(state, config_store)

# Pose du robot (repère table), recopiée de la localisation à chaque trame odométrie
robot_pos = {'x': 1500, 'y': 1000, 'theta': 0}

# Événements de stratégie (goto, action, tag...) : boîte noire
evenements = deque(maxlen=1000)


def evenement(kind, **data):
    """Note un événement de stratégie (boîte noire, utils/telemetry_logger.py)."""
    evenements.append((time.time(), kind, data))


# Localisation par odométrie : l'ESP garde son propre repère, la Rasp tient la transformation
# odo -> table posée par set_pos (cf. core/localisation.py)
loc = Localisation(lambda: config_store.data.get("localisation", {}))


# Instant du dernier set_pos (None = pose jamais donnée : l'odométrie part de (0, 0, 0), un coin)
pose_connue_t = None


def pose_fiable(sigma_max_mm=150.0):
    """Pose (x, y, theta) si on peut s'y fier (set_pos fait, incertitude raisonnable), sinon None.
    Sert à ce qui raisonne dans le repère table (filtre LiDAR hors table)."""
    pose = loc.pose()
    if pose is None or pose_connue_t is None:
        return None
    return pose if loc.sigma()[0] <= sigma_max_mm else None


def set_known_pose(x, y, theta, odo_pose=None):
    """Pose connue (set_pos) : remet la localisation à zéro et met à jour robot_pos."""
    global pose_connue_t
    t = time.time()
    pose_connue_t = t
    loc.reset((x, y, theta), odo_pose, t=t)
    robot_pos.update({'x': x, 'y': y, 'theta': theta})

def signal(cmd):
    """Signal d'état du match ("COLOR:0,0,255", "ANIM:BLINK:255,100,0,350"...), envoyé par
    core/match_state.py. Plus de bandeau LED : gardé dans state["signal"] pour l'écran OLED."""
    state["signal"] = cmd

def update_config(new_cfg):
    """Modification de config (bouton, stratégie) : validée, enregistrée,
    puis effets appliqués. Renvoie (clés modifiées, message d'erreur ou None)."""
    try:
        changed = match.apply_config(new_cfg)
    except (MatchError, ConfigError) as e:
        print(f"[CONFIG] Modification refusée {new_cfg} : {e}")
        return {}, str(e)
    if not changed:
        return {}, None
    new_cfg = {}
    for key, value in changed.items():  # clés pointées -> dict imbriqué pour la suite
        cur = new_cfg
        parts = key.split(".")
        for k in parts[:-1]:
            cur = cur.setdefault(k, {})
        cur[parts[-1]] = value
    state["config"] = cfg

    # Mode LiDAR (équipe, stratégie, mode test : gérés par match.apply_config)
    if "lidar_mode" in new_cfg:
        state["lidar_mode"] = new_cfg["lidar_mode"]

    return changed, None
