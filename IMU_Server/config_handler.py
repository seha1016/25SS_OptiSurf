import json
from tkinter import messagebox

def load_config(default_config: dict, config_path: str) -> dict:
    """Liest simulator.json oder legt sie mit Defaults an."""
    cfg = default_config.copy()
    try:
        if config_path.exists():
            with open(config_path, "r", encoding="utf-8") as f:
                on_disk = json.load(f)
            cfg.update({k: on_disk.get(k, v) for k, v in default_config.items()})
        else:
            config_path.parent.mkdir(parents=True, exist_ok=True)
            with open(config_path, "w", encoding="utf-8") as f:
                json.dump(cfg, f, indent=2)
    except Exception as e:
        print(f"[Config] Warnung, verwende Defaults: {e}")
    return cfg

def save_config(cfg: dict, config_path: str):
    """Speichert die Konfiguration in simulator.json."""
    try:
        with open(config_path, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
    except Exception as e:
        messagebox.showerror("Fehler", f"Konfiguration konnte nicht gespeichert werden:\n{e}")

def apply_config_to_globals(cfg: dict, default_config: dict):
    """Übergibt Konfigwerte für die globalen Variablen, die in der Kinematik verwendet werden."""
    MpMa  = float(cfg.get("MpMa",  default_config["MpMa"]))
    MaA   = float(cfg.get("MaA",   default_config["MaA"]))
    MpP   = float(cfg.get("MpP",   default_config["MpP"]))
    L_init= float(cfg.get("L_init",default_config["L_init"]))
    return MpMa, MaA, MpP, L_init