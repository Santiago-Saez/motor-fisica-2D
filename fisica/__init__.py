"""Motor de física 2D desde cero (solo stdlib)."""
from .matematicas import Vec2
from .cuerpos import Cuerpo, crear_circulo, crear_caja, crear_poligono
from .mundo import Mundo
from .restricciones import Articulacion, Cuerda

__all__ = ["Vec2", "Cuerpo", "crear_circulo", "crear_caja", "crear_poligono",
           "Mundo", "Articulacion", "Cuerda"]
