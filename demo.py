"""Demo visual con tkinter (solo stdlib): pirámide + círculos + péndulo + cuerda.

Controles:
  clic izquierdo: soltar una pelota en el cursor.
  R: reiniciar.  Espacio: pausa.  Q o Esc: salir.
"""
import time
try:
    import tkinter as tk
except ImportError:  # tkinter es stdlib pero en Debian/Ubuntu va aparte
    raise SystemExit(
        "Falta tkinter (viene con Python pero tu distro lo empaqueta aparte).\n"
        "  sudo apt install python3-tk     # Debian/Ubuntu\n"
        "o usa la demo sin dependencias:  python3 demo_html.py  # genera demo.html"
    )
from fisica import Vec2, Mundo, Articulacion, Cuerda
from fisica.cuerpos import crear_circulo
from escena_demo import construir_escena

ESCALA = 42.0  # px por metro
OX, OY = 60.0, 640.0  # origen mundo->pantalla


def a_px(p: Vec2):
    return OX + p.x * ESCALA, OY - p.y * ESCALA


class Demo:
    def __init__(self):
        self.mundo = Mundo(h=1.0 / 60.0, iteraciones=12)
        self._escena()
        self.root = tk.Tk()
        self.root.title("Motor de física 2D — pirámide estable")
        self.cv = tk.Canvas(self.root, width=900, height=680, bg="#101418")
        self.cv.pack()
        self.pausa = False
        self.cv.bind("<Button-1>", self._clic)
        self.root.bind("r", lambda _e: self._escena())
        self.root.bind("R", lambda _e: self._escena())
        self.root.bind("<space>", lambda _e: self._toggle())
        self.root.bind("q", lambda _e: self.root.destroy())
        self.root.bind("<Escape>", lambda _e: self.root.destroy())
        self.t_ant = time.perf_counter()

    def _escena(self):
        construir_escena(self.mundo)

    def _toggle(self):
        self.pausa = not self.pausa

    def _clic(self, ev):
        x = (ev.x - OX) / ESCALA
        y = (OY - ev.y) / ESCALA
        b = crear_circulo(Vec2(x, y), 0.35, masa=1.0, friccion=0.4,
                          restitucion=0.3)
        b.vel = Vec2(2.0, 0.0)
        self.mundo.agregar(b)

    def _dibujar_cuerpo(self, c):
        if c.forma == "circulo":
            cx, cy = a_px(c.pos)
            r = c.radio * ESCALA
            color = "#5aa9ff"
            if c.dormido:
                color = "#2b4d75"
            self.cv.create_oval(cx - r, cy - r, cx + r, cy + r,
                                fill=color, outline="#dfe9f5")
            ex, ey = a_px(c.pos + Vec2(c.radio, 0).rotado(c.ang))
            self.cv.create_line(cx, cy, ex, ey, fill="#0b0e12", width=2)
        else:
            vs = [a_px(v) for v in c.vertices_mundo()]
            plano = [p for v in vs for p in v]
            if c.estatico:
                color = "#6b7280"
            elif c.dormido:
                color = "#7a5c2e"
            else:
                color = "#f59e42"
            self.cv.create_polygon(plano, fill=color, outline="#1c1206")

    def _frame(self):
        ahora = time.perf_counter()
        dt = min(ahora - self.t_ant, 0.1)
        self.t_ant = ahora
        if not self.pausa:
            self.mundo.update(dt)
        self.cv.delete("all")
        # restricciones
        for r in self.mundo.restricciones:
            if isinstance(r, Cuerda):
                pa = r.a.pos + r.la.rotado(r.a.ang)
                pb = r.b.pos + r.lb.rotado(r.b.ang)
                self.cv.create_line(*a_px(pa), *a_px(pb), fill="#9ae6b4",
                                    width=2, dash=(4, 3))
            elif isinstance(r, Articulacion):
                pa = r.a.pos + r.la.rotado(r.a.ang)
                self.cv.create_oval(*a_px(pa), *a_px(pa), fill="#ff5555")
                x, y = a_px(pa)
                self.cv.create_oval(x - 4, y - 4, x + 4, y + 4,
                                    fill="#ff5555", outline="#fff")
        for c in self.mundo.cuerpos:
            self._dibujar_cuerpo(c)
        dyn = [c for c in self.mundo.cuerpos if not c.estatico]
        dorm = sum(1 for c in dyn if c.dormido)
        txt = (f"E={self.mundo.energia_total():.4f}  "
               f"dormidos={dorm}/{len(dyn)}  "
               f"cuerpos={len(dyn)}  " + ("PAUSA" if self.pausa else ""))
        self.cv.create_text(10, 10, anchor="nw", text=txt, fill="#e5e7eb",
                            font=("monospace", 11))
        self.cv.create_text(10, 30, anchor="nw",
                            text="clic: pelota   R: reiniciar   espacio: pausa",
                            fill="#9ca3af", font=("monospace", 10))
        self.root.after(16, self._frame)

    def run(self):
        self._frame()
        self.root.mainloop()


if __name__ == "__main__":
    Demo().run()
