# Custom hook: nur TkAgg einbinden (verhindert Scans aller Backends)
from PyInstaller.utils.hooks import collect_data_files

# Wir brauchen genau diese Backends/Module:
hiddenimports = [
    "matplotlib.backends.backend_tkagg",
    "matplotlib.backends.backend_agg",
    "matplotlib.backends._backend_tk",  # internes Tk-Backend
]

# mpl-data (Fonts, Styles, etc.)
datas = collect_data_files("matplotlib", includes=["mpl-data/**"])
