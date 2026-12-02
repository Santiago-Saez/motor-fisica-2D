"""Escena de prueba: pirámide de cajas que debe quedarse quieta.

Fase 1 (0-5 s): asentamiento físico (las cajas caen 1 cm por los huecos).
Fase 2 (5-10 s): la pirámide debe permanecer INMÓVIL: deriva ~0, E ~ 0,
giros ~0 y todos los cuerpos dormidos.
"""
from fisica import Vec2, Mundo
from fisica.cuerpos import crear_caja


def construir_piramide(filas: int = 5) -> Mundo:
    mundo = Mundo(h=1.0 / 60.0, iteraciones=12)
    suelo = crear_caja(Vec2(0, -0.5), w=40.0, h=1.0, estatico=True,
                       friccion=0.8, restitucion=0.0)
    mundo.agregar(suelo)
    lado, hueco = 1.0, 0.01
    for fila in range(filas):
        n = filas - fila
        y = 0.5 + fila * (lado + hueco) + 0.0
        x0 = -(n - 1) * (lado + hueco) / 2.0
        for i in range(n):
            caja = crear_caja(Vec2(x0 + i * (lado + hueco), y),
                              w=lado, h=lado, masa=1.0,
                              friccion=0.6, restitucion=0.0)
            mundo.agregar(caja)
    return mundo


def main():
    mundo = construir_piramide(5)
    dinamicos = [c for c in mundo.cuerpos if not c.estatico]
    for i in range(300):  # 0-5 s: asentamiento
        mundo.paso()
    ref = [(c.pos.x, c.pos.y, c.ang) for c in dinamicos]
    e_ref = mundo.energia_total()
    for i in range(300):  # 5-10 s: quietud
        mundo.paso()
        if i % 120 == 0:
            print(f"t={5 + i/60:4.1f}s  E={mundo.energia_total():.2e}  "
                  f"vmax={mundo.velocidad_max():.2e}  "
                  f"dormidos={sum(1 for c in dinamicos if c.dormido)}/{len(dinamicos)}")
    deriva = max(abs(c.pos.x - x0) + abs(c.pos.y - y0)
                 for c, (x0, y0, _a0) in zip(dinamicos, ref))
    giro = max(abs(c.ang - a0) for c, (_x0, _y0, a0) in zip(dinamicos, ref))
    e_fin = mundo.energia_total()
    vmax = mundo.velocidad_max()
    dorm = sum(1 for c in dinamicos if c.dormido)
    print("-" * 60)
    print(f"Deriva 5-10 s:   {deriva:.2e} m   (umbral 1 mm)")
    print(f"Giro 5-10 s:     {giro:.2e} rad (umbral 0.5 mrad)")
    print(f"Energía final:   {e_fin:.2e} J")
    print(f"Velocidad máx:   {vmax:.2e} m/s")
    print(f"Dormidos:        {dorm}/{len(dinamicos)}")
    ok = deriva < 1e-3 and giro < 5e-4 and e_fin < 1e-6 and dorm == len(dinamicos)
    print("RESULTADO:", "ESTABLE ✓ (la pirámide se queda quieta)" if ok
          else "INESTABLE ✗ (tiembla: revisar resolutor)")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if main() else 1)
