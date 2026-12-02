"""Fase amplia con quadtree: evita comparar todo con todo.

Cada cuerpo se inserta en TODAS las hojas cuyo territorio solape su AABB
(no solo según su centro): así ningún par en contacto puede perderse por
quedar en ramas hermanas distintas. La consulta deduce pares únicos.
"""
from __future__ import annotations
from .matematicas import Vec2
from .cuerpos import Cuerpo
from .colisiones import aabb_solapan


class Quadtree:
    def __init__(self, x0: float, y0: float, x1: float, y1: float, *,
                 capacidad: int = 4, profundidad: int = 0,
                 max_profundidad: int = 6, tam_minimo: float = 2.0):
        self.x0, self.y0, self.x1, self.y1 = x0, y0, x1, y1
        self.capacidad = capacidad
        self.profundidad = profundidad
        self.max_profundidad = max_profundidad
        self.tam_minimo = tam_minimo
        self.cuerpos: list[Cuerpo] = []
        self.hijos: list["Quadtree"] | None = None

    # --- geometría ---
    def solapa(self, c: Cuerpo) -> bool:
        return not (c.aabb_max.x < self.x0 or c.aabb_min.x > self.x1 or
                    c.aabb_max.y < self.y0 or c.aabb_min.y > self.y1)

    def _subdividir(self):
        mx = (self.x0 + self.x1) * 0.5
        my = (self.y0 + self.y1) * 0.5
        kw = dict(capacidad=self.capacidad, profundidad=self.profundidad + 1,
                  max_profundidad=self.max_profundidad,
                  tam_minimo=self.tam_minimo)
        self.hijos = [
            Quadtree(self.x0, self.y0, mx, my, **kw),
            Quadtree(mx, self.y0, self.x1, my, **kw),
            Quadtree(self.x0, my, mx, self.y1, **kw),
            Quadtree(mx, my, self.x1, self.y1, **kw),
        ]
        viejos = self.cuerpos
        self.cuerpos = []
        for c in viejos:
            for h in self.hijos:
                h.insertar(c)

    def insertar(self, c: Cuerpo) -> bool:
        if not self.solapa(c):
            return False
        if self.hijos is not None:
            for h in self.hijos:
                h.insertar(c)
            return True
        self.cuerpos.append(c)
        ancho = min(self.x1 - self.x0, self.y1 - self.y0)
        if (len(self.cuerpos) > self.capacidad and
                self.profundidad < self.max_profundidad and
                ancho > self.tam_minimo):
            self._subdividir()
        return True

    def consultar(self, c: Cuerpo, vistas: set[int], tabla: dict[int, Cuerpo]):
        """Acumula ids de cuerpos cuyas AABB solapan con la de c."""
        if not self.solapa(c):
            return
        for otro in self.cuerpos:
            if otro.id != c.id and aabb_solapan(c, otro):
                vistas.add(otro.id)
        if self.hijos is not None:
            for h in self.hijos:
                h.consultar(c, vistas, tabla)


def pares_candidatos(cuerpos: list[Cuerpo], centro: Vec2,
                     mitad: float) -> list[tuple[Cuerpo, Cuerpo]]:
    """Reconstruye el quadtree cada paso y devuelve pares únicos con AABB solapado."""
    arbol = Quadtree(centro.x - mitad, centro.y - mitad,
                     centro.x + mitad, centro.y + mitad)
    for c in cuerpos:
        c.actualizar_aabb()
        arbol.insertar(c)
    tabla = {c.id: c for c in cuerpos}
    pares = []
    for c in cuerpos:
        vistas: set[int] = set()
        arbol.consultar(c, vistas, tabla)
        for oid in vistas:
            if oid > c.id:  # cada par una sola vez
                pares.append((c, tabla[oid]))
    return pares
