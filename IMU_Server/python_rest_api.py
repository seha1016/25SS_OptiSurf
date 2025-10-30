import threading, uuid, os, json, time
from pathlib import Path
from typing import Optional, Dict, Callable
from fastapi import FastAPI
from pydantic import BaseModel
import uvicorn
import numpy as np
import ast

API_HOST = "127.0.0.1"
API_PORT = 8765

# --- Unity-Playback-State (für VR-Reset-Sperre) ---
unity_playing = False

# --------- Hooks (werden von der GUI gesetzt) ---------
_log_hook: Callable[[str], None] = lambda msg: None
_get_folder_hook: Callable[[], Optional[str]] = lambda: None
_set_unity_selection_hook: Callable[[str], None] = lambda basename: None

def set_hooks(log_func: Callable[[str], None],
              get_folder_func: Callable[[], Optional[str]],
              set_unity_selection_func: Callable[[str], None]):
    global _log_hook, _get_folder_hook, _set_unity_selection_hook
    _log_hook = log_func or (lambda msg: None)
    _get_folder_hook = get_folder_func or (lambda: None)
    _set_unity_selection_hook = set_unity_selection_func or (lambda basename: None)

def _log(msg: str):
    _log_hook(msg)
    print(msg)

# --------- Job-Speicher ---------
_jobs: Dict[str, dict] = {}         # job_id -> {state, progress, message, name, data}
_name2job: Dict[str, str] = {}      # basename -> job_id

# aktuell ausgewähltes Video (normalisiert, ohne Suffixe)
_current_selection_norm = None

def _norm_stem(name: str) -> str:
    return Path(name).stem.casefold()

def _basename_for_match(f: Path) -> str:
    """liefert den Vergleichsbasisnamen:
       - für foo.imu.npz -> 'foo'
       - sonst -> stem()
    """
    name = f.name
    if name.lower().endswith(".imu.npz"):
        return name[:-8].casefold()
    return f.stem.casefold()

def _imu_folder() -> Optional[Path]:
    f = _get_folder_hook()
    return Path(f) if f and os.path.isdir(f) else None

def _find_matching_file(basename: str) -> Optional[Path]:
    folder = _imu_folder()
    if not folder:
        return None
    target = _norm_stem(basename)
    for f in folder.iterdir():
        if f.is_file() and f.name.lower().endswith(".imu.npz"):
            if _basename_for_match(f) == target:
                return f
    return None

def _load_numpy(path: Path):
    # Akzeptiere nur das Standardformat
    if path.suffix.lower() not in (".npz",) or not path.name.endswith(".imu.npz"):
        raise RuntimeError("Datei nicht kompatibel. Erstellen mit Editor notwendig!")

    try:
        # Alles NÖTIGE INSIDE 'with' lesen – danach ist die NPZ zu!
        with np.load(path, allow_pickle=False) as z:
            if "data" not in z or "meta" not in z:
                raise RuntimeError("Fehlende Arrays in NPZ (data/meta).")
            data = z["data"]

            # --- Meta als String sauber extrahieren ---
            meta_arr = z["meta"]
            if isinstance(meta_arr, np.ndarray):
                if meta_arr.shape == ():
                    meta_str = str(meta_arr.item())  # 0-d Array → Python-String
                elif meta_arr.ndim == 1 and meta_arr.size == 1:
                    meta_str = str(meta_arr[0])
                else:
                    raise RuntimeError("Metadaten-Array hat unerwartete Form.")
            else:
                meta_str = str(meta_arr)

    except Exception as e:
        raise RuntimeError(f"NPZ-Load fehlgeschlagen: {e}")

    # --- Validierung außerhalb des 'with' (wir haben ja Strings/Arrays im RAM) ---
    if data.ndim != 2 or data.shape[1] != 11:
        raise RuntimeError("Falsche Datenform. Erwartet (N,11).")

    # meta als JSON prüfen (robust gegen Altbestände)
    try:
        try:
            meta = json.loads(meta_str)  # bevorzugt: echtes JSON (json.dumps)
        except json.JSONDecodeError:
            # Fallback: falls früher mal ein Python-Dict-String gespeichert wurde
            meta_py = ast.literal_eval(meta_str)
            if not isinstance(meta_py, dict):
                raise RuntimeError("Metadaten sind kein Dict.")
            meta = meta_py

        if "rate_hz" not in meta:
            raise RuntimeError("Metadaten unvollständig (rate_hz fehlt).")
    except Exception as e:
        raise RuntimeError(f"Metadaten beschädigt: {e}")

    return data

def _start_load_job(basename: str) -> str:
    key = _norm_stem(basename)
    existing = _name2job.get(key)
    if existing and _jobs.get(existing, {}).get("state") in ("pending","loading","ready"):
        return existing

    job_id = uuid.uuid4().hex[:8]
    _name2job[key] = job_id
    _jobs[job_id] = {"state":"pending","progress":0.0,"message":"","name":basename,"data":None}

    def worker():
        try:
            _jobs[job_id]["state"]="loading"; _jobs[job_id]["progress"]=0.01
            f = _find_matching_file(basename)
            if not f:
                _jobs[job_id]["state"]="error"; _jobs[job_id]["message"]="Keine passende Datei gefunden"
                _log(f"❌ LOAD[{job_id}] Kein Match für: {basename}")
                return
            _log(f"🔎 LOAD[{job_id}] Datei gefunden: {f.name}")
            time.sleep(0.05)
            data = _load_numpy(f)
            _jobs[job_id]["data"]=data
            _jobs[job_id]["progress"]=1.0
            _jobs[job_id]["state"]="ready"; _jobs[job_id]["message"]=f"Geladen: {f.name}"
            _log(f"✅ LOAD[{job_id}] IMU-Daten geladen ({f.name})")
        except Exception as e:
            _jobs[job_id]["state"]="error"; _jobs[job_id]["message"]=str(e)
            _log(f"⚠️ LOAD[{job_id}] Fehler: {e}")

    threading.Thread(target=worker, daemon=True).start()
    return job_id

def is_unity_playing() -> bool:
    return unity_playing

def clear_all_jobs():
    """Alle Ladejobs & Zuordnungen verwerfen (Cache leeren)."""
    _jobs.clear()
    _name2job.clear()
    _log("♻️ Cache geleert (Jobs & Zuordnungen).")

def get_latest_ready_data():
    """Gibt das zuletzt 'ready' geladene NPZ-Datenarray zurück (oder None)."""
    # Wir nehmen das jüngste READY-Jobobjekt
    ready = [jid for jid, j in _jobs.items() if j.get("state") == "ready" and j.get("data") is not None]
    if not ready:
        return None
    # zuletzt angelegten Job bevorzugen (IDs sind kurz, daher Datum nicht drin → wir nehmen einfach die letzte Iterationsreihenfolge)
    for jid in reversed(list(_jobs.keys())):
        j = _jobs[jid]
        if j.get("state") == "ready" and j.get("data") is not None:
            return j["data"]
    return None

def get_latest_ready_name() -> Optional[str]:
    """Name/Basename des zuletzt 'ready' geladenen Jobs (oder None)."""
    for jid in reversed(list(_jobs.keys())):
        j = _jobs[jid]
        if j.get("state") == "ready" and j.get("data") is not None:
            return j.get("name")
    return None

def get_latest_ready_data_for_current_selection():
    """Gibt das zuletzt READY geladene Datenarray zurück, aber nur wenn es zur aktuellen Auswahl passt."""
    global _current_selection_norm
    if not _current_selection_norm:
        return None
    # Jüngsten READY-Job mit passendem Namen finden
    for jid in reversed(list(_jobs.keys())):
        j = _jobs[jid]
        if j.get("state") == "ready" and j.get("data") is not None:
            name_norm = _norm_stem(j.get("name", ""))
            if name_norm == _current_selection_norm:
                return j["data"]
    return None

def get_latest_ready_name_for_current_selection():
    global _current_selection_norm
    if not _current_selection_norm:
        return None
    for jid in reversed(list(_jobs.keys())):
        j = _jobs[jid]
        if j.get("state") == "ready" and j.get("data") is not None:
            name_norm = _norm_stem(j.get("name", ""))
            if name_norm == _current_selection_norm:
                return j.get("name")
    return None

# --------- FastAPI ---------
app = FastAPI(title="Surfboard Control-Plane")

class SelectionIn(BaseModel):
    video: str

class LoadIn(BaseModel):
    name: str

class PlayStateIn(BaseModel):
    playing: bool

@app.get("/check")
def check(name: str):
    f = _find_matching_file(name)
    exists = f is not None
    if exists: _log(f"🧭 CHECK: Match gefunden → {f.name}")
    else:      _log(f"🧭 CHECK: Kein Match für Basename '{name}'")
    return {
        "exists": exists,
        "matched_file": f.name if f else None,
        # camelCase-Spiegel für Unity-Serialisierung
        "ok": exists,
        "matchedFile": f.name if f else None
    }

@app.post("/load")
def load(inp: LoadIn):
    key = _norm_stem(inp.name)
    existing = _name2job.get(key)
    if existing and _jobs.get(existing, {}).get("state") in ("pending","loading","ready"):
        # Kein neues Logging – Job existiert schon
        return {"job_id": existing}

    _log(f"⏳ LOAD-Start für '{inp.name}'")
    job_id = _start_load_job(inp.name)
    return {"job_id": job_id}

@app.get("/status/{job_id}")
def status(job_id: str):
    job = _jobs.get(job_id)
    if not job: return {"state":"error","message":"Unbekannte job_id"}
    return {
        "state": job["state"],
        "progress": job["progress"],
        "message": job["message"],
        "name": job["name"]
    }

@app.post("/unity/selection")
def unity_selection(sel: SelectionIn):
    global _current_selection_norm
    try:
        base = Path(sel.video).stem
    except:
        base = sel.video
    _set_unity_selection_hook(base)
    _log(f"🎬 Unity-Auswahl: {sel.video}  → Basename: {base}")
    _current_selection_norm = _norm_stem(base)
    return {"ok": True, "basename": base}

@app.post("/unity/state")
def unity_state(inp: PlayStateIn):
    global unity_playing
    unity_playing = bool(inp.playing)
    _log(f"🎛️ Unity-Status: {'PLAYING' if unity_playing else 'PAUSED/STOPPED'}")
    return {"ok": True, "playing": unity_playing}

@app.post("/cache/clear")
def cache_clear():
    _jobs.clear()
    _name2job.clear()
    _log("♻️ Cache geleert (per /cache/clear).")
    return {"ok": True}

def start_rest_api_in_thread():
    def run():
        uvicorn.run(app, host=API_HOST, port=API_PORT, log_level="warning")
    t = threading.Thread(target=run, daemon=True)
    t.start()
