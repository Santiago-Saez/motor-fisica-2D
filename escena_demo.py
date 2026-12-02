"""Construcción de la escena de la demo (compartida entre demo.py y demo_html.py)."""
from fisica import Vec2, Articulacion, Cuerda
from fisica.cuerpos import crear_caja, crear_circulo, crear_poligono


def construir_escena(m):
    m.cuerpos.clear()
    m.restricciones.clear()
    m.cache.clear()
    m.acumulador = 0.0
    suelo = crear_caja(Vec2(0, -0.5), w=60, h=1.0, estatico=True,
                       friccion=0.8)
    m.agregar(suelo)
    # pirámide de cajas
    lado, hueco = 1.0, 0.02
    for fila in range(5):
        n = 5 - fila
        y = 0.5 + fila * (lado + hueco)
        x0 = -(n - 1) * (lado + hueco) / 2.0 - 3.0
        for i in range(n):
            m.agregar(crear_caja(Vec2(x0 + i * (lado + hueco), y),
                                 w=lado, h=lado, masa=1.0,
                                 friccion=0.6))
    # torre de círculos
    for i in range(4):
        m.agregar(crear_circulo(Vec2(4.5, 0.5 + i * 1.05), 0.5,
                                masa=1.0, friccion=0.4, restitucion=0.1))
    # triángulo
    tri = [Vec2(-0.6, -0.4), Vec2(0.6, -0.4), Vec2(0, 0.8)]
    m.agregar(crear_poligono(Vec2(7.5, 0.41), tri, masa=1.0, friccion=0.6))
    # péndulo: pivote estático + barra articulada por un extremo
    piv = crear_caja(Vec2(-6.5, 7.5), w=0.3, h=0.3, estatico=True)
    m.agregar(piv)
    barra = crear_caja(Vec2(-6.5, 5.9), w=0.25, h=3.0, masa=1.0,
                       friccion=0.4)
    m.agregar(barra)
    m.agregar_restriccion(Articulacion(piv, barra, Vec2(-6.5, 7.5),
                                       Vec2(-6.5, 7.4)))
    barra.vel_ang = 0.8
    # bola de demolición colgando de una cuerda
    ancla = crear_caja(Vec2(2.0, 8.0), w=0.3, h=0.3, estatico=True)
    m.agregar(ancla)
    bola = crear_circulo(Vec2(4.0, 6.0), 0.45, masa=4.0, friccion=0.3,
                         restitucion=0.1)
    m.agregar(bola)
    m.agregar_restriccion(Cuerda(ancla, bola, Vec2(2.0, 8.0),
                                 Vec2(4.0, 6.0)))
