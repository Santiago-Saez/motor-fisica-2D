"""Restricciones: articulaciones (rígidas) y cuerdas (unilaterales)."""
from __future__ import annotations
from .matematicas import Vec2
from .cuerpos import Cuerpo


class Articulacion:
    """Une dos puntos de anclaje (pin joint). Mantiene pB - pA = 0.

    Matriz de masa puntual 2x2 (incluye rotación) + sesgo de Baumgarte.
    """

    def __init__(self, a: Cuerpo, b: Cuerpo, ancla_a: Vec2, ancla_b: Vec2,
                 rigidez: float = 0.2):
        self.a = a
        self.b = b
        self.la = ancla_a - a.pos
        self.lb = ancla_b - b.pos
        self.beta = float(rigidez)

    def _anclas(self):
        pa = self.a.pos + self.la.rotado(self.a.ang)
        pb = self.b.pos + self.lb.rotado(self.b.ang)
        # Una restricción con error/movimiento apreciable despierta a los
        # implicados; en equilibrio deja dormir.
        if (self.a.dormido or self.b.dormido):
            err = (pb - pa).long()
            rv = (self.b.velocidad_en(pb) - self.a.velocidad_en(pa)).long()
            if err > 0.01 or rv > 0.05:
                self.a.despertar()
                self.b.despertar()
        return pa, pb, pa - self.a.pos, pb - self.b.pos

    def resolver(self, dt: float):
        pa, pb, ra, rb = self._anclas()
        if (self.a.dormido or self.a.estatico) and \
           (self.b.dormido or self.b.estatico):
            return  # equilibrio dormido: no tocar
        ima, iia = self.a.inv_masa, self.a.inv_inercia
        imb, iib = self.b.inv_masa, self.b.inv_inercia
        if ima + imb + iia + iib <= 0:
            return
        k11 = ima + imb + iia * ra.y * ra.y + iib * rb.y * rb.y
        k12 = -iia * ra.x * ra.y - iib * rb.x * rb.y
        k22 = ima + imb + iia * ra.x * ra.x + iib * rb.x * rb.x
        det = k11 * k22 - k12 * k12
        if abs(det) < 1e-12:
            return
        vr = self.b.velocidad_en(pb) - self.a.velocidad_en(pa)
        sesgo = (pb - pa) * (self.beta / dt)
        rhs = -(vr + sesgo)
        lx = (k22 * rhs.x - k12 * rhs.y) / det
        ly = (-k12 * rhs.x + k11 * rhs.y) / det
        lam = Vec2(lx, ly)
        if not (self.a.estatico or self.a.dormido):
            self.a.vel -= lam * ima
            self.a.vel_ang -= iia * ra.cruz(lam)
        if not (self.b.estatico or self.b.dormido):
            self.b.vel += lam * imb
            self.b.vel_ang += iib * rb.cruz(lam)
        # corrección posicional lineal repartida por masa (estable)
        c = pb - pa
        w = ima + imb
        if w > 0 and c.long2() > 1e-12:
            if not self.a.estatico:
                self.a.pos += c * (ima / w) * 0.5
            if not self.b.estatico:
                self.b.pos -= c * (imb / w) * 0.5


class Cuerda:
    """Cuerda inextensible: solo tira (unilateral). Si dist <= L no hace nada."""

    def __init__(self, a: Cuerpo, b: Cuerpo, ancla_a: Vec2, ancla_b: Vec2,
                 longitud: float | None = None):
        self.a = a
        self.b = b
        self.la = ancla_a - a.pos
        self.lb = ancla_b - b.pos
        pa = a.pos + self.la.rotado(a.ang)
        pb = b.pos + self.lb.rotado(b.ang)
        self.L = float(longitud) if longitud is not None else (pb - pa).long()

    def resolver(self, dt: float):
        pa = self.a.pos + self.la.rotado(self.a.ang)
        pb = self.b.pos + self.lb.rotado(self.b.ang)
        d = pb - pa
        dist = d.long()
        if dist <= self.L:
            return  # floja: no impone nada
        if (self.a.dormido or self.a.estatico) and \
           (self.b.dormido or self.b.estatico):
            return
        if self.a.dormido or self.b.dormido:
            self.a.despertar()
            self.b.despertar()
        n = d / dist  # de A hacia B
        ra, rb = pa - self.a.pos, pb - self.b.pos
        vn = (self.b.velocidad_en(pb) - self.a.velocidad_en(pa)).punto(n)
        exceso = dist - self.L
        kn = self.a.inv_masa + self.b.inv_masa
        kn += self.a.inv_inercia * (ra.cruz(n) ** 2)
        kn += self.b.inv_inercia * (rb.cruz(n) ** 2)
        if kn <= 1e-12:
            return
        # Solo frenar la separación (vn > 0). Si se acercan, la cuerda floja no actúa.
        if vn > 0:
            lam = vn / kn
            if not (self.a.estatico or self.a.dormido):
                self.a.vel += n * (lam * self.a.inv_masa)
                self.a.vel_ang += self.a.inv_inercia * ra.cruz(n * lam)
            if not (self.b.estatico or self.b.dormido):
                self.b.vel -= n * (lam * self.b.inv_masa)
                self.b.vel_ang -= self.b.inv_inercia * rb.cruz(n * lam)
        # corrección posicional del exceso (repartida por masa inversa)
        w = self.a.inv_masa + self.b.inv_masa
        if w > 0:
            factor = (exceso / w) * 0.5
            if not self.a.estatico:
                self.a.pos += n * (factor * self.a.inv_masa)
            if not self.b.estatico:
                self.b.pos -= n * (factor * self.b.inv_masa)
