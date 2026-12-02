"""Cuerpos rígidos y formas. Integración semi-implícita con paso fijo."""
from __future__ import annotations
import math
from .matematicas import Vec2


class Cuerpo:
    _prox_id = 0

    def __init__(self, forma: str, *, pos: Vec2 | None = None, ang: float = 0.0,
                 masa: float = 1.0, estatico: bool = False,
                 restitucion: float = 0.0, friccion: float = 0.5,
                 radio: float = 0.0, w: float = 0.0, h: float = 0.0,
                 vertices: list[Vec2] | None = None):
        self.id = Cuerpo._prox_id
        Cuerpo._prox_id += 1
        self.forma = forma  # 'circulo' | 'caja' | 'poligono'
        self.pos = pos.copiar() if pos else Vec2()
        self.ang = float(ang)
        self.vel = Vec2()
        self.vel_ang = 0.0
        self.fuerza = Vec2()
        self.restitucion = float(restitucion)
        self.friccion = float(friccion)
        self.estatico = estatico
        self.dormido = False
        self.tiempo_quieto = 0
        # geometría local
        self.radio = float(radio)
        self.w = float(w)
        self.h = float(h)
        self.vertices_locales: list[Vec2] = []
        if forma == "caja":
            hw, hh = w / 2.0, h / 2.0
            self.vertices_locales = [Vec2(-hw, -hh), Vec2(hw, -hh),
                                    Vec2(hw, hh), Vec2(-hw, hh)]
        elif forma == "poligono":
            self.vertices_locales = [v.copiar() for v in (vertices or [])]
        # masa / inercia
        if estatico or masa <= 0:
            self.masa = float("inf")
            self.inv_masa = 0.0
            self.inercia = float("inf")
            self.inv_inercia = 0.0
        else:
            self.masa = float(masa)
            self.inv_masa = 1.0 / masa
            self.inercia = self._calc_inercia(masa)
            self.inv_inercia = 1.0 / self.inercia if self.inercia > 1e-12 else 0.0
        self.aabb_min = Vec2()
        self.aabb_max = Vec2()
        self.actualizar_aabb()

    def _calc_inercia(self, m: float) -> float:
        if self.forma == "circulo":
            return 0.5 * m * self.radio * self.radio
        # caja o polígono: aproximación por caja envolvente (exacta para caja)
        vs = self.vertices_mundo() if self.vertices_locales else []
        if not vs:
            return m
        minx = min(v.x for v in vs); maxx = max(v.x for v in vs)
        miny = min(v.y for v in vs); maxy = max(v.y for v in vs)
        return m * ((maxx - minx) ** 2 + (maxy - miny) ** 2) / 12.0

    # --- cinemática ---
    def vertices_mundo(self) -> list[Vec2]:
        return [self.pos + v.rotado(self.ang) for v in self.vertices_locales]

    def punto_mundo(self, local: Vec2) -> Vec2:
        return self.pos + local.rotado(self.ang)

    def velocidad_en(self, r_mundo: Vec2) -> Vec2:
        """v + w x r, con r = punto - pos."""
        r = r_mundo - self.pos
        return self.vel + Vec2(-self.vel_ang * r.y, self.vel_ang * r.x)

    def aplicar_impulso(self, impulso: Vec2, punto: Vec2):
        if self.estatico or self.dormido:
            return
        self.vel += impulso * self.inv_masa
        r = punto - self.pos
        self.vel_ang += r.cruz(impulso) * self.inv_inercia

    def integrar_fuerzas(self, gravedad: Vec2, dt: float):
        """Semi-implícita: primero velocidad. (1/2 de Verlet simplificado)."""
        if self.estatico or self.dormido:
            return
        # v += (f/m + g) * dt ; amortiguación suave anti-ruido
        self.vel += (self.fuerza * self.inv_masa + gravedad) * dt
        self.vel *= (1.0 - 0.01 * dt)
        self.vel_ang *= (1.0 - 0.05 * dt)
        self.fuerza = Vec2()

    def integrar_posiciones(self, dt: float):
        if self.estatico or self.dormido:
            return
        self.pos += self.vel * dt
        self.ang += self.vel_ang * dt

    def actualizar_aabb(self, margen: float = 0.05):
        if self.forma == "circulo":
            r = self.radio + margen
            self.aabb_min = Vec2(self.pos.x - r, self.pos.y - r)
            self.aabb_max = Vec2(self.pos.x + r, self.pos.y + r)
        else:
            vs = self.vertices_mundo()
            xs = [v.x for v in vs]; ys = [v.y for v in vs]
            self.aabb_min = Vec2(min(xs) - margen, min(ys) - margen)
            self.aabb_max = Vec2(max(xs) + margen, max(ys) + margen)

    def energia_cinetica(self) -> float:
        if self.estatico:
            return 0.0
        return 0.5 * self.masa * self.vel.long2() + 0.5 * self.inercia * self.vel_ang ** 2

    def despertar(self):
        self.dormido = False
        self.tiempo_quieto = 0

    def __repr__(self):  # pragma: no cover
        return f"Cuerpo(id={self.id}, forma={self.forma}, pos={self.pos})"


def crear_circulo(pos: Vec2, radio: float, masa: float = 1.0, **kw) -> Cuerpo:
    return Cuerpo("circulo", pos=pos, masa=masa, radio=radio, **kw)


def crear_caja(pos: Vec2, w: float, h: float, masa: float = 1.0, **kw) -> Cuerpo:
    return Cuerpo("caja", pos=pos, masa=masa, w=w, h=h, **kw)


def crear_poligono(pos: Vec2, vertices: list[Vec2], masa: float = 1.0, **kw) -> Cuerpo:
    return Cuerpo("poligono", pos=pos, masa=masa, vertices=vertices, **kw)
