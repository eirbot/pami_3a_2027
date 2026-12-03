"""Entrées GPIO de l'Orange Pi (Rasp/gpio_opi.py) : noms de broches et entrées pas câblées."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "Rasp"))
from gpio_opi import BAS, HAUT, Entree, ligne  # noqa: E402


class TestGpioOpi(unittest.TestCase):
    def test_nom_vers_ligne(self):
        self.assertEqual(ligne("PH9"), ("H", 233))
        self.assertEqual(ligne(" pi6 "), ("I", 262))
        self.assertEqual(ligne("PL2"), ("L", 354))

    def test_nom_invalide(self):
        for nom in ("15", "H9", "PH", "PHX"):
            with self.assertRaises(ValueError):
                ligne(nom)

    def test_pas_cablee_reste_au_repos(self):
        haut, bas = Entree(None, HAUT), Entree(None, BAS)
        self.assertFalse(haut.cablee)
        self.assertEqual((haut.lire(), bas.lire()), (1, 0))
        haut.fermer()


if __name__ == "__main__":
    unittest.main()
