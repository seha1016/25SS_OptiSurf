class _GuiMultiLogProxy:
    def __init__(self):
        self.vr = None
        self.handy = None
        self._active = None  # "vr" | "handy"

    # Bind-Methoden, in den Page-ctrs aufrufen
    def bind_vr(self, widget):
        self.vr = widget

    def bind_handy(self, widget):
        self.handy = widget

    # --- Aktiven Kanal setzen (wird beim Seitenwechsel gesetzt)
    def set_active(self, mode: str):
        self._active = mode if mode in ("vr", "handy") else None

    # --- Gezielte Inserts (um Modus strikt zu trennen)
    def insert_vr(self, index, text):
        self._safe_write(self.vr, index, text)

    def insert_handy(self, index, text):
        self._safe_write(self.handy, index, text)

    # --- Kontextabhängiger Insert (nutzt aktuellen aktiven Modus)
    def insert(self, index, text):
        if self._active == "vr":
            self._safe_write(self.vr, index, text)
        elif self._active == "handy":
            self._safe_write(self.handy, index, text)
        # Falls kein aktiver Modus gesetzt: nirgendwohin schreiben (stille Trennung)

    # --- Scroll-into-view im aktiven Modus
    def see(self, index):
        if self._active == "vr":
            self._safe_see(self.vr, index)
        elif self._active == "handy":
            self._safe_see(self.handy, index)

    # --- Log löschen (nur aktives)
    def clear_active(self):
        if self._active == "vr":
            self._safe_clear(self.vr)
        elif self._active == "handy":
            self._safe_clear(self.handy)

    # Optional gezielt:
    def clear_vr(self):
        self._safe_clear(self.vr)

    def clear_handy(self):
        self._safe_clear(self.handy)

    # --- interne Helfer (thread-safe via .after)
    def _safe_write(self, widget, index, text):
        if widget is None:
            return
        try:
            widget.after(0, lambda: (widget.insert(index, text), widget.see("end")))
        except Exception:
            try:
                widget.insert(index, text); widget.see("end")
            except Exception:
                pass

    def _safe_see(self, widget, index):
        if widget is None:
            return
        try:
            widget.after(0, lambda: widget.see(index))
        except Exception:
            try:
                widget.see(index)
            except Exception:
                pass

    def _safe_clear(self, widget):
        if widget is None:
            return
        try:
            widget.after(0, lambda: widget.delete("1.0", "end"))
        except Exception:
            try:
                widget.delete("1.0", "end")
            except Exception:
                pass
