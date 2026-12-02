"""Matemáticas mínimas: vector 2D sin dependencias."""
from __future__ import annotations
import math


class Vec2:
    __slots__ = ("x", "y")

    def __init__(self, x: float = 0.0, y: float = 0.0):
        self.x = float(x)
        self.y = float(y)

    # --- aritmética ---
    def __add__(self, o: "Vec2") -> "Vec2":
        return Vec2(self.x + o.x, self.y + o.y)

    def __sub__(self, o: "Vec2") -> "Vec2":
        return Vec2(self.x - o.x, self.y - o.y)

    def __mul__(self, s: float) -> "Vec2":
        return Vec2(self.x * s, self.y * s)

    __rmul__ = __mul__

    def __truediv__(self, s: float) -> "Vec2":
        return Vec2(self.x / s, self.y / s)

    def __neg__(self) -> "Vec2":
        return Vec2(-self.x, -self.y)

    def __repr__(self) -> str:  # pragma: no cover
        return f"Vec2({self.x:.3f}, {self.y:.3f})"

    # --- operaciones ---
    def copiar(self) -> "Vec2":
        return Vec2(self.x, self.y)

    def punto(self, o: "Vec2") -> float:
        return self.x * o.x + self.y * o.y

    def cruz(self, o: "Vec2") -> float:
        """Producto cruzado escalar z = a x b."""
        return self.x * o.y - self.y * o.x

    def long2(self) -> float:
        return self.x * self.x + self.y * self.y

    def long(self) -> float:
        return math.sqrt(self.long2())

    def normalizado(self) -> "Vec2":
        l = self.long()
        if l < 1e-12:
            return Vec2(0.0, 0.0)
        return Vec2(self.x / l, self.y / l)

    def perp(self) -> "Vec2":
        """Perpendicular (-y, x). Útil para w x r."""
        return Vec2(-self.y, self.x)

    def rotado(self, ang: float) -> "Vec2":
        c, s = math.cos(ang), math.sin(ang)
        return Vec2(self.x * c - self.y * s, self.x * s + self.y * c)


def cruz_escalar_vec(w: float, r: Vec2) -> Vec2:
    """w (escalar) x r (vector) = (-w*r.y, w*r.x). Velocidad tangencial."""
    return Vec2(-w * r.y, w * r.x)
