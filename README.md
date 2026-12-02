# Motor de física 2D desde cero (solo stdlib)

Motor de cuerpos rígidos en Python puro, sin dependencias: integración
semi-implícita con paso fijo, colisiones círculo-círculo / caja / polígonos
convexos con SAT + recorte, impulsos secuenciales con restitución y fricción
de Coulomb, fase amplia con quadtree, restricciones (articulación pin-joint y
cuerda unilateral) y sistema de sueño por islas.

```
fisica/
  matematicas.py    Vec2 y operaciones (cruzado, rotación…)
  cuerpos.py        Cuerpo (círculo, caja, polígono) + integración
  colisiones.py     fase estrecha: SAT, recorte, manifolds (1-2 contactos)
  quadtree.py       fase amplia: pares candidatos sin comparar todo con todo
  restricciones.py  Articulacion (rígida) y Cuerda (solo tira)
  mundo.py          paso fijo, resolutor de impulsos, warm starting, sueño
prueba_piramide.py  escena de prueba: pirámide de 5 niveles (15 cajas)
escena_demo.py      escena compartida de las demos (pirámide, péndulo, cuerda…)
demo.py             demo visual con tkinter (clic = soltar pelota)
demo_html.py        genera demo.html autocontenido (sin dependencias)
demo.html           demo pregenerada: ábrela en cualquier navegador
```

Uso:

```bash
python3 prueba_piramide.py   # test headless: debe decir ESTABLE ✓
python3 demo_html.py         # genera demo.html (funciona siempre)
python3 demo.py              # demo interactiva con tkinter (ver nota)
```

> **¿No hay `requirements.txt` ni venv?** No hacen falta: el motor es
> 100 % stdlib y no hay nada que instalar con pip.
> Si `demo.py` falla con `No module named 'tkinter'`, no es un venv roto:
> tkinter *es* stdlib, pero Debian/Ubuntu lo empaquetan aparte:
> `sudo apt install python3-tk`. Alternativa sin nada que instalar:
> `python3 demo_html.py` y abrir `demo.html` en el navegador.

## Escena de prueba

Pirámide de 5 niveles sobre suelo estático, fricción 0.6, restitución 0.
Protocolo: 5 s de asentamiento (las cajas caen 1 cm por los huecos: eso es
física, no tembleque) y luego 5 s de quietud. Criterio: deriva < 1 mm,
giro < 0.5 mrad, E ≈ 0 y los 15 cuerpos dormidos. Resultado actual:

```
Deriva 5-10 s:   0.00e+00 m
Giro 5-10 s:     0.00e+00 rad
Energía final:   0.00e+00 J
Dormidos:        15/15
RESULTADO: ESTABLE ✓ (la pirámide se queda quieta)
```

## Por qué temblaba (y qué se arregló)

La pirámide **sí tembló** durante el desarrollo. Hubo 8 defectos reales,
cada uno con su síntoma medible. Van en orden de descubrimiento:

### 1. Cara de referencia invertida en el clipping → explosión
**Síntoma:** E = 68 J a los 2 s, cajas a 10 m.
Al elegir la cara de referencia del SAT se usaba la dirección contraria
(`-n` en vez de `+n`): los contactos se generaban en la cara opuesta a la
colisión y el resolutor inyectaba energía. Al corregirlo, E cayó a 0.02 J.

### 2. Punto duplicado del recorte + `out[:2]` → eyección lateral
**Síntoma:** en una mini-pirámide (1 caja sobre 2), la de arriba salía
disparada a x = 1.6 m girando π, de forma determinista.
El recorte Sutherland–Hodgman aplicado a un *segmento* (polígono
degenerado) duplica el punto de intersección: devuelve `[X, X, P]`. Al
quedarse con `out[:2]` se obtenía `[X, X]`, que el dedup fusionaba en **un**
solo contacto… pero solo en un lado (en el otro el orden daba `[X, P]`,
dos contactos distintos). Asimetría 2-vs-1 → torque neto → la caja superior
era exprimida como una semilla. Fix: fusionar duplicados *antes* de
truncar a 2 (`fisica/colisiones.py`).

### 3. Sesgo de restitución recalculado en cada iteración → sin rebotes
**Síntoma:** pelota con e = 0.7 caía y se quedaba pegada (altura 0).
El sesgo se calculaba con el `vn` de *cada iteración*: la 1ª creaba el
impulso de rebote y la 2ª veía `vn ≥ 0`, ponía sesgo = 0 y lo deshacía.
Fix: calcular el sesgo una vez por paso (`_calcular_sesgos`) con la
velocidad pre-resolutor y reutilizarlo en las 12 iteraciones.

### 4. El quadtree perdía pares → caídas libres de un paso
**Síntoma:** cuerpos con `v = 0.163 = g·h` un paso suelto (sin contactos).
Insertaba cada cuerpo por el *centro* de su AABB y la consulta no cubría
ramas hermanas: dos cajas en contacto en nodos distintos nunca se veían.
Fix: insertar en *todas* las hojas que solapan el AABB y deducir pares
por clave (`fisica/quadtree.py`).

### 5. Sin warm starting → vibración sostenida
**Síntoma:** E ≈ 0.02 J permanente, `vmax ≈ 0.1`, nadie dormía.
Cada paso reconstruía el equilibrio desde `Pn = 0`; como la fricción está
limitada por `μ·Pn`, las primeras iteraciones deslizan y el contacto nunca
converge del todo. Fix: heredar `(Pn, Pt)` del paso anterior emparejando
por cercanía (< 5 cm), con orden canónico de pares (`a.id < b.id`).

### 6. Warm starting aplicado a dormidos → energía fantasma
**Síntoma:** E = 2185 J con todos los cuerpos visualmente quietos.
El impulso heredado se sumaba a la velocidad del dormido, pero el
resolutor (`aplicar_impulso`) y la integración lo saltan: velocidad
creciendo sin moverse. Fix: saltar manifolds con algún dormido.

### 7. Despertar ingenuo por velocidad → nadie dormía jamás
**Síntoma:** `dormidos = 0/15` con E = 10⁻³³.
El umbral (`v² > 10⁻⁶`) se evaluaba *antes* de resolver, cuando la
gravedad del paso ya aporta 0.16 m/s: todo contacto despertaba a todos.
Fix: despertar por **penetración** (> 1 cm = intrusión real) o vecino
muy rápido (> 0.5 m/s), y dormir por **islas** (un cuerpo solo cuenta
quietud si todos sus vecinos están quietos ahora; si no, congela).

### 8. Corrección posicional sobre dormidos → deriva silenciosa
Mover un dormido no genera velocidad (nunca despierta por ella) y la pila
"gatea" milímetros. Fix: repartir la corrección solo entre dinámicos
despiertos.

### Diseño preventivo (estaba bien desde el inicio)
- **Restitución con umbral** (1 m/s): sin él, los contactos de reposo
  rebotan eternamente.
- **Baumgarte parcial (β = 0.2) con slop (5 mm):** corregir el 100 % de
  toda penetración inyecta energía; con slop la micro-penetración de
  equilibrio se tolera.
- **Paso fijo (1/60 s) con acumulador:** `dt` variable destruye pilas.
- **Fricción clamp `|Pt| ≤ μ·Pn`** con `Pn` actual, 2 puntos de contacto
  cara-cara (uno solo balancea), 12 iteraciones.
