# buttons_thread.py
import time
import threading
import sys
import os
import random
import shared
import hardware
from gpio_opi import BAS, HAUT, Entree

# === ENTRÉES (broches dans config.json : gpio.pins, nom Allwinner ex. "PH9", null = pas câblée) ===
PIN_TEAM   = "TEAM"
PIN_STRAT  = "STRAT"
# START : utilisé par launcher.py (lance / arrête le robot)
PIN_INIT   = "INIT"
PIN_BAU    = "BAU"
PIN_TIRETTE= "TIRETTE"

# Tirette Logic Configuration
# User says "inverted" -> Assuming Active Low (Switch to GND) with Pull-Up.
# Removed (Switch Open) = 1
# Inserted (Switch Closed) = 0
TIRETTE_REMOVED_VAL = 1
TIRETTE_INSERTED_VAL = 0

class ButtonsThread:
    def __init__(self):
        self.running = True
        self.last_states = {
            PIN_TEAM: 1,
            PIN_STRAT: 1,
            # PIN_REBOOT: 1,
            PIN_INIT: 1,
            PIN_BAU: 1,
            PIN_TIRETTE: 1 
        }
        # Debounce counters (simple software debounce)
        self.counters = { k: 0 for k in self.last_states }
        self.DEBOUNCE_THRESH = 3 # ticks (at 20Hz approx)

    def setup(self):
        pins = shared.cfg.get("gpio", {}).get("pins", {})
        # Boutons et tirette vers GND (tirage haut, appui = 0) ; BAU vers 3,3 V (tirage bas, appui = 1)
        tirages = {PIN_TEAM: HAUT, PIN_STRAT: HAUT, PIN_INIT: HAUT, PIN_BAU: BAS, PIN_TIRETTE: HAUT}
        self.entrees = {}
        for nom, tirage in tirages.items():
            try:
                self.entrees[nom] = Entree(pins.get(nom), tirage)
            except Exception as e:
                print(f"[BUTTONS] {nom} ({pins.get(nom)}) inutilisable : {e}")
                self.entrees[nom] = Entree(None, tirage)
        cablees = [n for n, e in self.entrees.items() if e.cablee]
        print(f"[BUTTONS] Entrées câblées : {cablees or 'aucune (gpio.pins vides ou libgpiod absente)'}")

    def loop(self):
        self.setup()
        print("[BUTTONS] Thread démarré (Mode corrected).")
        
        # États de départ lus sur les entrées (niveau de repos pour celles pas câblées)
        self.last_states = {p: e.lire() for p, e in self.entrees.items()}

        # --- ÉTAT INITIAL DE LA TIRETTE ---
        # Présente au démarrage : il faudra la retirer avant de pouvoir armer (core/match_state.py)
        tirette_inserted = self.last_states[PIN_TIRETTE] == TIRETTE_INSERTED_VAL
        print(f"[BUTTONS] Tirette {'PRÉSENTE (à retirer)' if tirette_inserted else 'ABSENTE (prêt à armer)'} au démarrage.")
        shared.match.ready(tirette_inserted)

        while self.running:
            # Check Inputs (Active Low Buttons)
            self.check_button(PIN_TEAM, self.action_team, active_low=True)
            self.check_button(PIN_STRAT, self.action_strat, active_low=True)
            # PIN_REBOOT est géré par launcher.py
            self.check_button(PIN_INIT, self.action_init, active_low=True)
            
            # Special Handling for Switches (Active High)
            self.check_switch_active_high(PIN_BAU, "BAU")
            self.check_switch_active_high(PIN_TIRETTE, "TIRETTE")

            time.sleep(0.05) 

        for e in self.entrees.values():
            e.fermer()

    def check_button(self, pin, callback, active_low=True):
        """ Detects Press. 
            If active_low=True:  Falling Edge (1->0).
            If active_low=False: Rising Edge (0->1).
        """
        val = self.entrees[pin].lire()
        
        if val != self.last_states[pin]:
            # print(f"[DEBUG] Pin {pin} raw change -> {val}") # Debug pour voir si le bouton réagit
            self.counters[pin] += 1
            if self.counters[pin] >= self.DEBOUNCE_THRESH:
                self.last_states[pin] = val
                self.counters[pin] = 0
                
                # Trigger Condition
                trigger = (val == 0) if active_low else (val == 1)
                
                if trigger:
                    print(f"[BUTTONS] Button {pin} Triggered!")
                    callback()
        else:
            self.counters[pin] = 0

    def check_switch_active_high(self, pin, name):
        """ Handles State Changes for Active High switches (0=Open, 1=Closed/3.3V) """
        val = self.entrees[pin].lire()
        
        if val != self.last_states[pin]:
            self.counters[pin] += 1
            if self.counters[pin] >= self.DEBOUNCE_THRESH:
                self.last_states[pin] = val
                self.counters[pin] = 0
                
                if name == "BAU":
                    # BAU enfoncé (fermé sur 3,3 V) -> 1
                    if val == 1:
                        print("[BUTTONS] ARRÊT D'URGENCE (BAU) !")
                        shared.match.emergency_stop()
                    else:
                        print("[BUTTONS] BAU relâché.")

                elif name == "TIRETTE":
                    inserted = (val == TIRETTE_INSERTED_VAL)
                    before = shared.state.get("tirette")
                    shared.match.tirette_changed(inserted, bau_pressed=self.last_states[PIN_BAU] == 1)
                    print(f"[BUTTONS] Tirette {'insérée' if inserted else 'retirée'} : "
                          f"{before} -> {shared.state.get('tirette')} (match : {shared.match.phase})")

        else:
            self.counters[pin] = 0

    # --- ACTIONS ---
    def action_team(self):
        try:
            shared.match.toggle_team()
            print(f"[BUTTONS] Équipe -> {shared.state['team']}")
        except shared.MatchError as e:
            print(f"[BUTTONS] Changement d'équipe refusé : {e}")

    def action_strat(self):
        # Cycle through strategies
        current_id = shared.state.get('strat_id', '')
        
        if not shared.strategies_list:
             print("[BUTTONS] Liste stratégies vide, impossible de changer.")
        
        available = list(shared.strategies_list.keys())
        if not available:
             print(f"[BUTTONS] Aucune stratégie disponible. (Liste: {shared.strategies_list})")
             return
             
        try:
            curr_idx = available.index(current_id)
            next_idx = (curr_idx + 1) % len(available)
        except ValueError:
            next_idx = 0
            
        new_id = available[next_idx]
        _, err = shared.update_config({"static_strat": new_id})
        print(f"[BUTTONS] Stratégie -> {new_id}" + (f" refusée : {err}" if err else ""))

    def action_init(self):
        print("[BUTTONS] INIT des Actionneurs !")
        if hardware.actionneurs:
            # On lance l'init dans un thread pour ne pas bloquer la boucle des boutons
            threading.Thread(target=hardware.actionneurs.pose_match, daemon=True).start()
        else:
            print("[BUTTONS] ⚠️ Actionneurs non connectés, impossible d'init.")
        

def run_buttons_loop():
    bt = ButtonsThread()
    bt.loop()
