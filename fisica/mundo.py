"""Mundo: integración semi-implícita con paso fijo + impulsos secuenciales."""
from __future__ import annotations
from .matematicas import Vec2
from .cuerpos import Cuerpo
from .colisiones import Manifold, colisionar
from .quadtree import pares_candidatos


class Mundo:
    def __init__(self, gravedad: Vec2 | None = None, *,
                 h: float = 1.0 / 60.0,
                 iteraciones: int = 12,
                 correccion: float = 0.2,   # Baumgarte beta (solo 20 % por paso)
                 holgura: float = 0.005,    # slop: penetración permitida sin corregir
                 umbral_rebote: float = 1.0,  # restitución solo si vn < -umbral
                 permitir_dormir: bool = True):
        self.gravedad = gravedad.copiar() if gravedad else Vec2(0.0, -9.8)
        self.h = float(h)
        self.iteraciones = int(iteraciones)
        self.beta = float(correccion)
        self.slop = float(holgura)
        self.umbral_rebote = float(umbral_rebote)
        self.permitir_dormir = permitir_dormir
        self.cuerpos: list[Cuerpo] = []
        self.restricciones: list = []
        self.acumulador = 0.0
        self.pasos = 0
        self.contactos_ultimos = 0
        # warm starting: impulsos del paso anterior por par (idA, idB) canónico
        # [(x, y, pn, pt), ...]. Reutilizarlos evita reconstruir el equilibrio
        # de la pila desde cero en cada paso (causa clásica de tembleque).
        self.cache: dict[tuple[int, int], list[tuple[float, float, float, float]]] = {}

    def agregar(self, c: Cuerpo) -> Cuerpo:
        self.cuerpos.append(c)
        return c

    def agregar_restriccion(self, r) -> object:
        self.restricciones.append(r)
        return r

    # --- paso fijo ---
    def update(self, dt_real: float):
        """Avanza con acumulador y paso fijo h (evita inestabilidad con dt variable)."""
        self.acumulador += min(dt_real, 0.1)
        while self.acumulador >= self.h:
            self.paso()
            self.acumulador -= self.h

    def paso(self):
        h = self.h
        # 1) fuerzas -> velocidad (semi-implícita: v antes que x)
        for c in self.cuerpos:
            c.integrar_fuerzas(self.gravedad, h)

        # 2) fase amplia (quadtree) + estrecha -> manifolds
        manifolds = self._detectar()

        # despertar: solo ante intrusiones reales, no por el micro-ruido
        # del vecino (el umbral de velocidad ingenuo hacía imposible dormir:
        # la propia gravedad del paso ya supera 1 mm/s antes de resolver).
        for m in manifolds:
            for cto in m.contactos:
                if cto.penetracion > 0.01:
                    m.a.despertar()
                    m.b.despertar()
            for c, otro in ((m.a, m.b), (m.b, m.a)):
                if c.dormido and not otro.dormido and not otro.estatico:
                    if otro.vel.long2() > 0.25:  # 0.5 m/s: evento violento
                        c.despertar()

        # 3) resolutor de velocidades (impulsos secuenciales)
        for m in manifolds:
            self._calcular_sesgos(m)
        for m in manifolds:
            self._aplicar_warm(m)
        for _ in range(self.iteraciones):
            for m in manifolds:
                self._resolver_manifold(m)
            for r in self.restricciones:
                r.resolver(h)

        # 4) posiciones
        for c in self.cuerpos:
            c.integrar_posiciones(h)

        # 5) corrección posicional (Baumgarte con slop: no corrige micro-penetración)
        for m in manifolds:
            self._corregir_posicion(m)

        # 6) guardar impulsos para el warm starting del próximo paso
        self._guardar_warm(manifolds)

        # 7) sueño (imprescindible para que la pila se quede quieta)
        if self.permitir_dormir:
            self._actualizar_sueno(manifolds)

        self.pasos += 1

    # --- detección ---
    def _limites(self) -> tuple[Vec2, float]:
        if not self.cuerpos:
            return Vec2(0, 0), 30.0
        minx = min(c.aabb_min.x for c in self.cuerpos)
        miny = min(c.aabb_min.y for c in self.cuerpos)
        maxx = max(c.aabb_max.x for c in self.cuerpos)
        maxy = max(c.aabb_max.y for c in self.cuerpos)
        cx = (minx + maxx) * 0.5
        cy = (miny + maxy) * 0.5
        mitad = max(maxx - minx, maxy - miny) * 0.5 + 2.0
        return Vec2(cx, cy), max(mitad, 5.0)

    def _detectar(self) -> list[Manifold]:
        centro, mitad = self._limites()
        pares = pares_candidatos(self.cuerpos, centro, mitad)
        manifolds: list[Manifold] = []
        for a, b in pares:
            if a.dormido and b.dormido:
                continue
            m = colisionar(a, b)
            if m is not None and m.contactos:
                manifolds.append(m)
        self.contactos_ultimos = sum(len(m.contactos) for m in manifolds)
        return manifolds

    # --- resolutor ---
    def _resolver_manifold(self, m: Manifold):
        a, b, n = m.a, m.b, m.normal
        t = Vec2(-n.y, n.x)
        for cto in m.contactos:
            if (a.dormido or a.estatico) and (b.dormido or b.estatico):
                continue
            ra = cto.punto - a.pos
            rb = cto.punto - b.pos
            # --- normal con restitución (sesgo fijo del paso) ---
            vn = (b.velocidad_en(cto.punto) - a.velocidad_en(cto.punto)).punto(n)
            kn = a.inv_masa + b.inv_masa
            kn += a.inv_inercia * (ra.cruz(n) ** 2)
            kn += b.inv_inercia * (rb.cruz(n) ** 2)
            if kn > 1e-12:
                dPn = (cto.sesgo - vn) / kn
                pn0 = cto.pn
                cto.pn = max(0.0, pn0 + dPn)
                imp = n * (cto.pn - pn0)
                a.aplicar_impulso(-imp, cto.punto)
                b.aplicar_impulso(imp, cto.punto)
            # --- fricción de Coulomb (FIX tembleque: clamp por Pn actual) ---
            vt = (b.velocidad_en(cto.punto) - a.velocidad_en(cto.punto)).punto(t)
            kt = a.inv_masa + b.inv_masa
            kt += a.inv_inercia * (ra.cruz(t) ** 2)
            kt += b.inv_inercia * (rb.cruz(t) ** 2)
            if kt > 1e-12:
                dPt = -vt / kt
                max_fric = m.friccion * cto.pn
                pt0 = cto.pt
                cto.pt = max(-max_fric, min(max_fric, pt0 + dPt))
                imp_t = t * (cto.pt - pt0)
                a.aplicar_impulso(-imp_t, cto.punto)
                b.aplicar_impulso(imp_t, cto.punto)

    def _calcular_sesgos(self, m: Manifold):
        """Restitución: velocidad objetivo FIJA para todo el paso.

        Debe calcularse una vez con la velocidad pre-resolutor: si se
        recalcula en cada iteración, la 2ª iteración ve vn >= 0, pone
        sesgo = 0 y DESHACE el impulso de rebote (el rebote muere en el
        mismo paso y todo parece e=0). Error clásico.
        """
        for cto in m.contactos:
            vn0 = (m.b.velocidad_en(cto.punto) -
                   m.a.velocidad_en(cto.punto)).punto(m.normal)
            cto.sesgo = -m.restitucion * vn0 if vn0 < -self.umbral_rebote else 0.0

    def _aplicar_warm(self, m: Manifold):
        """Aplica los impulsos del paso anterior como estimación inicial."""
        # Si algún implicado duerme, no tocar nada: el impulso sería
        # asimétrico (el dormido no lo puede devolver en el resolutor) y su
        # velocidad crecería sin integrarse. El contacto está casi en
        # equilibrio de todos modos y el resolutor converge desde cero.
        if m.a.dormido or m.b.dormido:
            return
        prev = self.cache.get((m.a.id, m.b.id))
        if not prev:
            return
        usados = [False] * len(prev)
        t = Vec2(-m.normal.y, m.normal.x)
        for cto in m.contactos:
            mejor, mejor_d2 = -1, 0.05 ** 2
            for i, (px, py, _pn, _pt) in enumerate(prev):
                if usados[i]:
                    continue
                dx, dy = cto.punto.x - px, cto.punto.y - py
                d2 = dx * dx + dy * dy
                if d2 < mejor_d2:
                    mejor, mejor_d2 = i, d2
            if mejor < 0:
                continue
            usados[mejor] = True
            _, _, pn, pt = prev[mejor]
            cto.pn, cto.pt = pn, pt
            imp = m.normal * pn + t * pt
            # Solo cuerpos despiertos (el resolutor tampoco toca dormidos).
            for cuerpo, signo in ((m.a, -1.0), (m.b, 1.0)):
                if cuerpo.estatico or cuerpo.dormido:
                    continue
                cuerpo.vel += imp * (cuerpo.inv_masa * signo)
                r = cto.punto - cuerpo.pos
                cuerpo.vel_ang += r.cruz(imp) * (cuerpo.inv_inercia * signo)

    def _guardar_warm(self, manifolds: list[Manifold]):
        self.cache = {}
        for m in manifolds:
            if not m.contactos:
                continue
            self.cache[(m.a.id, m.b.id)] = [
                (c.punto.x, c.punto.y, c.pn, c.pt) for c in m.contactos
            ]

    def _corregir_posicion(self, m: Manifold):
        a, b, n = m.a, m.b, m.normal
        # solo reparte entre cuerpos dinámicos DESPIERTOS: mover un cuerpo
        # dormido sería deriva posicional silenciosa (nunca despierta por
        # velocidad y la pila "gatea" milímetros sin motivo).
        desp = [c for c in (a, b) if not c.estatico and not c.dormido]
        if not desp:
            return
        w = sum(c.inv_masa for c in desp)
        for cto in m.contactos:
            # slop: ignora penetraciones diminutas (FIX tembleque #2)
            c = max(0.0, cto.penetracion - self.slop)
            if c <= 0:
                continue
            corr = n * (c / w) * self.beta
            if a in desp:
                a.pos -= corr * a.inv_masa
            if b in desp:
                b.pos += corr * b.inv_masa

    def _actualizar_sueno(self, manifolds: list[Manifold]):
        # Un cuerpo suma quietud solo si él Y todos sus vecinos están quietos
        # AHORA (velocidad actual, no contadores): así la isla entera cuenta
        # al unísono y duerme junta. Si un vecino aún se asienta, este espera
        # (congela el contador) en vez de dormir solo y despertar al paso
        # siguiente. Sin esto, nadie duerme nunca.
        def quieto(c: Cuerpo) -> bool:
            return c.estatico or c.dormido or \
                (c.vel.long2() < 4e-4 and c.vel_ang * c.vel_ang < 1e-2)

        compas: dict[int, set[int]] = {}
        por_id = {c.id: c for c in self.cuerpos}
        for m in manifolds:
            compas.setdefault(m.a.id, set()).add(m.b.id)
            compas.setdefault(m.b.id, set()).add(m.a.id)
        for c in self.cuerpos:
            if c.estatico or c.dormido:
                continue
            if not quieto(c):
                c.tiempo_quieto = 0
                continue
            if any(not quieto(por_id[oid]) for oid in compas.get(c.id, ())):
                continue  # esperar a la isla (ni suma ni resetea)
            c.tiempo_quieto += 1
            if c.tiempo_quieto > 60:  # 1 s quieto -> dormir
                c.dormido = True
                c.vel = Vec2()
                c.vel_ang = 0.0

    # --- utilidades ---
    def energia_total(self) -> float:
        return sum(c.energia_cinetica() for c in self.cuerpos)

    def velocidad_max(self) -> float:
        m = 0.0
        for c in self.cuerpos:
            if c.estatico:
                continue
            m = max(m, c.vel.long(), abs(c.vel_ang))
        return m
