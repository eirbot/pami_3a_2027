"""Matériel du robot : créé UNE fois par start(), au démarrage (main_robot.py, simulateur, tests).

Ailleurs, on lit les attributs du module au moment de s'en servir :
    import hardware
    if hardware.esp: hardware.esp.goto(...)
None = matériel absent (simulation, module indisponible) : le code doit le tolérer.

Importer ce module ne démarre rien (avant : ouvrir les ports série des ESP en important
strat.actions / shared).
"""

esp = None          # ESPMotors : l'ESP (/dev/esp), partie roues (interface_deplacement/esp_motors.py)
actionneurs = None  # ESPActionneurs : partie actionneurs du même ESP (interface_actionneur/esp_actionneur.py)

_started = False
_cfg = {}           # config du robot (même dict que shared.cfg, toujours à jour)


def start(cfg):
    """Ouvre l'ESP. Sans effet au 2e appel."""
    global esp, actionneurs, _started, _cfg
    if _started:
        return
    _started = True
    _cfg = cfg

    # Un seul ESP (/dev/esp) pour les moteurs et les actionneurs. Tant que les firmwares et les
    # protocoles ne sont pas fusionnés, seul ESPMotors ouvre le port : deux lecteurs sur le même
    # port se voleraient les trames (et G / A / D / E n'ont pas le même sens des deux côtés).
    # L'objet existe (les stratégies l'appellent) mais start() n'est pas appelé : port fermé,
    # ses commandes sont ignorées.
    try:
        from interface_actionneur.esp_actionneur import ESPActionneurs
        actionneurs = ESPActionneurs()
        print("ℹ️ Actionneurs inactifs : fusion moteurs + actionneurs sur /dev/esp à faire")
    except Exception as e:
        print(f"⚠️ Attention : module actionneurs indisponible ({e}) -> mode simulation")
        actionneurs = None

    try:
        from interface_deplacement.esp_motors import ESPMotors
        esp = ESPMotors()
        esp.start()
    except ImportError as e:
        print(f"⚠️ Attention : module de déplacement indisponible ({e}) -> mode simulation")
        esp = None
