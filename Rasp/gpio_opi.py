"""Entrées GPIO de l'Orange Pi Zero 2W (boutons, BAU, tirette) via libgpiod.

Les broches se donnent par leur nom Allwinner, celui du schéma de brochage Orange Pi
("PH9", "PI6"...), dans config.json (gpio.pins). Nom vide (null) = pas câblé : l'entrée
renvoie toujours son niveau de repos (1 avec tirage haut, 0 avec tirage bas), comme si
personne n'appuyait. Sans libgpiod (PC, simulation), toutes les entrées sont dans ce cas.

Sur la carte : sudo apt install python3-libgpiod (fait par init.sh).
"""

try:
    import gpiod
    from gpiod.line import Bias, Direction, Value
except ImportError:
    gpiod = None

HAUT, BAS = "haut", "bas"  # tirage interne : HAUT = repos à 1 (bouton vers GND), BAS = repos à 0


def ligne(nom):
    """"PH9" -> (banque "H", numéro de ligne 7 * 32 + 9 = 233)."""
    nom = str(nom).strip().upper()
    if len(nom) < 3 or nom[0] != "P" or not nom[1].isalpha() or not nom[2:].isdigit():
        raise ValueError(f"broche {nom!r} : nom Allwinner attendu, ex. 'PH9'")
    return nom[1], (ord(nom[1]) - ord("A")) * 32 + int(nom[2:])


def _puce(banque):
    """Banque L : puce des broches « R » (32 lignes) ; les autres : puce principale (288 lignes)."""
    import glob
    for chemin in sorted(glob.glob("/dev/gpiochip*")):
        with gpiod.Chip(chemin) as c:
            n = c.get_info().num_lines
        if (banque == "L") == (n <= 32):
            return chemin
    raise OSError(f"aucune puce GPIO pour la banque P{banque}")


class Entree:
    def __init__(self, nom, tirage=HAUT, consommateur="robot"):
        self.nom = nom or None
        self.repos = 1 if tirage == HAUT else 0
        self._req = None
        if self.nom is None or gpiod is None:
            return
        banque, num = ligne(self.nom)
        if banque == "L":
            num -= (ord("L") - ord("A")) * 32
        self._num = num
        self._req = gpiod.request_lines(_puce(banque), consumer=consommateur, config={
            num: gpiod.LineSettings(direction=Direction.INPUT,
                                    bias=Bias.PULL_UP if tirage == HAUT else Bias.PULL_DOWN)})

    @property
    def cablee(self):
        return self._req is not None

    def lire(self):
        """1 = niveau haut, 0 = niveau bas (niveau de repos si pas câblée)."""
        if self._req is None:
            return self.repos
        return 1 if self._req.get_value(self._num) == Value.ACTIVE else 0

    def fermer(self):
        if self._req is not None:
            self._req.release()
            self._req = None
