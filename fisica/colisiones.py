"""Detección de colisiones (fase estrecha).

- círculo-círculo: distancia entre centros.
- círculo-polígono / caja: punto más cercano.
- caja-caja / polígono-polígono: SAT + recorte (clipping) para 1-2 puntos.
- AABB: prueba rápida de solape (usada por el quadtree y como early-out).
"""
from __future__ import annotations
import math
from .matematicas import Vec2
from .cuerpos import Cuerpo


class Contacto:
    __slots__ = ("punto", "penetracion", "pn", "pt", "sesgo")

    def __init__(self, punto: Vec2, penetracion: float):
        self.punto = punto
        self.penetracion = penetracion
        self.pn = 0.0  # impulso normal acumulado (warm starting simplificado)
        self.pt = 0.0  # impulso tangencial acumulado
        self.sesgo = 0.0  # velocidad objetivo por restitución (fija por paso)


class Manifold:
    __slots__ = ("a", "b", "normal", "contactos", "friccion", "restitucion")

    def __init__(self, a: Cuerpo, b: Cuerpo, normal: Vec2):
        self.a = a
        self.b = b
        self.normal = normal  # de A hacia B, unitaria
        self.contactos: list[Contacto] = []
        self.friccion = math.sqrt(a.friccion * b.friccion)
        self.restitucion = max(a.restitucion, b.restitucion)


def aabb_solapan(a: Cuerpo, b: Cuerpo) -> bool:
    return not (a.aabb_max.x < b.aabb_min.x or a.aabb_min.x > b.aabb_max.x or
                a.aabb_max.y < b.aabb_min.y or a.aabb_min.y > b.aabb_max.y)


def colisionar(a: Cuerpo, b: Cuerpo) -> Manifold | None:
    if a.estatico and b.estatico:
        return None
    if not aabb_solapan(a, b):
        return None
    fa, fb = a.forma, b.forma
    if fa == "circulo" and fb == "circulo":
        m = _circulo_circulo(a, b)
    elif fa == "circulo" and fb in ("caja", "poligono"):
        m = _circulo_poli(a, b)
    elif fa in ("caja", "poligono") and fb == "circulo":
        m = _circulo_poli(b, a)
        if m is not None:
            # invertir: normal debía ir de A->B
            m.a, m.b = a, b
            m.normal = -m.normal
    else:
        m = _poli_poli(a, b)
    if m is None or not m.contactos:
        return None
    # orden canónico (id menor primero) para que el warm starting sea estable
    if m.a.id > m.b.id:
        m.a, m.b = m.b, m.a
        m.normal = -m.normal
    _dedup(m)
    return m if m.contactos else None


def _dedup(m: Manifold, eps: float = 0.002):
    """Fusiona puntos duplicados (el recorte puede devolver el mismo 2 veces;
    contarlos doble inyecta el doble de impulso y hace temblar la pila)."""
    unicos: list[Contacto] = []
    for c in m.contactos:
        for u in unicos:
            if (c.punto - u.punto).long2() < eps * eps:
                u.penetracion = max(u.penetracion, c.penetracion)
                break
        else:
            unicos.append(c)
    m.contactos = unicos


# ---------------------------------------------------------------- círculos
def _circulo_circulo(a: Cuerpo, b: Cuerpo) -> Manifold | None:
    d = b.pos - a.pos
    dist2 = d.long2()
    r = a.radio + b.radio
    if dist2 >= r * r:
        return None
    dist = math.sqrt(dist2)
    n = (d / dist) if dist > 1e-9 else Vec2(1.0, 0.0)
    m = Manifold(a, b, n)
    punto = a.pos + n * (a.radio - 0.5 * (r - dist))
    m.contactos.append(Contacto(punto, r - dist))
    return m


# ------------------------------------------------------- círculo vs polígono
def _circulo_poli(circ: Cuerpo, poli: Cuerpo) -> Manifold | None:
    """Normal resultante va de circ -> poli (el llamante la invierte si toca)."""
    vs = poli.vertices_mundo()
    centro = circ.pos
    # punto más cercano del polígono al centro
    mejor: Vec2 | None = None
    mejor_d2 = float("inf")
    dentro = True
    cara_min_sep = -float("inf")
    cara_normal = Vec2(1, 0)
    n = len(vs)
    for i in range(n):
        v1, v2 = vs[i], vs[(i + 1) % n]
        e = v2 - v1
        out = Vec2(e.y, -e.x).normalizado()  # outward (vértices CCW)
        sep = out.punto(centro - v1)
        if sep > 0:
            dentro = False
        if sep > cara_min_sep:
            cara_min_sep = sep
            cara_normal = out
        # punto más cercano del segmento
        t = max(0.0, min(1.0, (centro - v1).punto(e) / max(e.long2(), 1e-12)))
        p = v1 + e * t
        d2 = (centro - p).long2()
        if d2 < mejor_d2:
            mejor_d2 = d2
            mejor = p
    assert mejor is not None
    if dentro:
        # el centro está dentro: expulsar por la cara menos profunda
        n_pc = -cara_normal  # de circ hacia... centro->fuera es -out? no:
        # out apunta fuera; el círculo debe salir hacia fuera => normal poli->circ = -out?
        # Nuestro convenio aquí: normal de circ->poli = hacia dentro = -out... no.
        # Definimos normal circ->poli: del centro hacia el polígono ≈ -cara_normal? No:
        # cara_normal sale del polígono; el polígono está alrededor del centro,
        # salir es seguir cara_normal. circ->poli es la dirección contraria.
        n_cp = -cara_normal
        pen = circ.radio - cara_min_sep  # cara_min_sep < 0 dentro
        m = Manifold(circ, poli, n_cp)
        m.contactos.append(Contacto(centro + n_cp * circ.radio * 0.5, pen))
        return m
    d = centro - mejor
    dist = d.long()
    if dist >= circ.radio:
        return None
    n_cp = (-d / dist) if dist > 1e-9 else (-cara_normal)
    m = Manifold(circ, poli, n_cp)
    m.contactos.append(Contacto(mejor, circ.radio - dist))
    return m


# ------------------------------------------------------------- SAT + clipping
def _normales(vs: list[Vec2]) -> list[Vec2]:
    out = []
    n = len(vs)
    for i in range(n):
        e = vs[(i + 1) % n] - vs[i]
        out.append(Vec2(e.y, -e.x).normalizado())
    return out


def _proyectar(vs: list[Vec2], eje: Vec2) -> tuple[float, float]:
    mn = mx = vs[0].punto(eje)
    for v in vs[1:]:
        d = v.punto(eje)
        if d < mn:
            mn = d
        elif d > mx:
            mx = d
    return mn, mx


def _poli_poli(a: Cuerpo, b: Cuerpo) -> Manifold | None:
    va, vb = a.vertices_mundo(), b.vertices_mundo()
    ejes_a = _normales(va)
    ejes_b = _normales(vb)
    ca, cb = _centroide(va), _centroide(vb)
    d_ab = cb - ca

    mejor_solape = float("inf")
    mejor_eje = Vec2(1, 0)
    ref_es_a = True

    for i, eje in enumerate(ejes_a):
        mna, mxa = _proyectar(va, eje)
        mnb, mxb = _proyectar(vb, eje)
        solape = min(mxa, mxb) - max(mna, mnb)
        if solape < 0:
            return None
        if solape < mejor_solape:
            mejor_solape = solape
            mejor_eje = eje
            ref_es_a = True
    for eje in ejes_b:
        mna, mxa = _proyectar(va, eje)
        mnb, mxb = _proyectar(vb, eje)
        solape = min(mxa, mxb) - max(mna, mnb)
        if solape < 0:
            return None
        if solape < mejor_solape:
            mejor_solape = solape
            mejor_eje = eje
            ref_es_a = False

    # orientar de A hacia B
    if mejor_eje.punto(d_ab) < 0:
        mejor_eje = -mejor_eje

    m = Manifold(a, b, mejor_eje)
    pts = _contactos_recorte(va, vb, mejor_eje, ref_es_a)
    if not pts:
        # respaldo: punto medio entre centroides
        pts = [((ca + cb) * 0.5, mejor_solape)]
    for p, pen in pts:
        m.contactos.append(Contacto(p, max(pen, 0.0)))
    return m


def _centroide(vs: list[Vec2]) -> Vec2:
    s = Vec2()
    for v in vs:
        s += v
    return s / len(vs)


def _mejor_cara(vs: list[Vec2], direccion: Vec2) -> int:
    """Índice de la arista cuya normal outward maximiza dot con dirección."""
    norms = _normales(vs)
    return max(range(len(vs)), key=lambda i: norms[i].punto(direccion))


def _recortar(puntos: list[Vec2], normal: Vec2, offset: float) -> list[Vec2]:
    """Sutherland–Hodgman: conserva puntos con normal·p <= offset."""
    res: list[Vec2] = []
    if not puntos:
        return res
    prev = puntos[-1]
    d_prev = prev.punto(normal) - offset
    for cur in puntos:
        d_cur = cur.punto(normal) - offset
        if d_cur <= 0:
            if d_prev > 0:
                t = d_prev / (d_prev - d_cur)
                res.append(prev + (cur - prev) * t)
            res.append(cur)
        elif d_prev <= 0:
            t = d_prev / (d_prev - d_cur)
            res.append(prev + (cur - prev) * t)
        prev, d_prev = cur, d_cur
    return res


def _contactos_recorte(va: list[Vec2], vb: list[Vec2], n: Vec2,
                       ref_es_a: bool) -> list[tuple[Vec2, float]]:
    if ref_es_a:
        vref, vinc = va, vb
        dir_ref = n      # cara de A que mira hacia B: su normal ≈ +n
    else:
        vref, vinc = vb, va
        dir_ref = -n     # cara de B que mira hacia A: su normal ≈ -n
    na = len(vref)
    i_ref = _mejor_cara(vref, dir_ref)
    r1, r2 = vref[i_ref], vref[(i_ref + 1) % na]
    # normal de referencia (debe apuntar hacia el otro cuerpo)
    e_ref = r2 - r1
    n_ref = Vec2(e_ref.y, -e_ref.x).normalizado()
    if n_ref.punto(dir_ref) < 0:
        r1, r2 = r2, r1
        n_ref = -n_ref
    # cara incidente: la más anti-paralela en el otro cuerpo
    i_inc = _mejor_cara(vinc, -n_ref)
    nb = len(vinc)
    i1, i2 = vinc[i_inc], vinc[(i_inc + 1) % nb]
    seg = _recortar([i1, i2], (r2 - r1).normalizado(), (r2 - r1).normalizado().punto(r2))
    seg = _recortar(seg, -(r2 - r1).normalizado(), (-(r2 - r1).normalizado()).punto(r1))
    out: list[tuple[Vec2, float]] = []
    base = n_ref.punto(r1)
    for p in seg:
        sep = n_ref.punto(p) - base
        if sep <= 0.001:
            out.append((p, -sep))
    # El recorte de un segmento como polígono degenerado puede duplicar el
    # punto de intersección: hay que fusionar ANTES de quedarse con 2,
    # o out[:2] podría ser [X, X] y perder el segundo contacto real.
    # (Ese contacto asimétrico 2-vs-1 expulsaba la caja superior.)
    unicos: list[tuple[Vec2, float]] = []
    for p, pen in out:
        if all((p - q).long2() > 1e-10 for q, _ in unicos):
            unicos.append((p, pen))
    return unicos[:2]
