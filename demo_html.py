"""Demo sin dependencias: simula en headless, graba y genera demo.html.

Funciona sin tkinter ni navegador especial: el HTML resultante es
autocontenido (canvas + JS) y se abre en cualquier navegador.
"""
import json
from fisica import Vec2, Mundo
from fisica.cuerpos import crear_circulo
from fisica.restricciones import Articulacion, Cuerda
from escena_demo import construir_escena

DURACION = 14.0  # s
FPS = 30
CADA = 2  # pasos de 1/60 por fotograma de 1/30


def r4(x):
    return round(float(x), 4)


def registrar(m: Mundo):
    cuerpos = []
    for c in m.cuerpos:
        if c.forma == "circulo":
            cuerpos.append({"f": "c", "x": r4(c.pos.x), "y": r4(c.pos.y),
                            "a": r4(c.ang), "r": r4(c.radio),
                            "e": c.estatico, "d": c.dormido})
        else:
            cuerpos.append({"f": "p", "x": r4(c.pos.x), "y": r4(c.pos.y),
                            "a": r4(c.ang),
                            "v": [[r4(v.x), r4(v.y)] for v in c.vertices_locales],
                            "e": c.estatico, "d": c.dormido})
    segs = []
    for r in m.restricciones:
        if isinstance(r, (Articulacion, Cuerda)):
            pa = r.a.pos + r.la.rotado(r.a.ang)
            pb = r.b.pos + r.lb.rotado(r.b.ang)
            segs.append([r4(pa.x), r4(pa.y), r4(pb.x), r4(pb.y),
                         "cuerda" if isinstance(r, Cuerda) else "art"])
    dyn = [c for c in m.cuerpos if not c.estatico]
    return {"c": cuerpos, "s": segs,
            "e": r4(m.energia_total()),
            "d": sum(1 for c in dyn if c.dormido), "n": len(dyn)}


def main():
    m = Mundo(h=1.0 / 60.0, iteraciones=12)
    construir_escena(m)
    frames = []
    total = int(DURACION / m.h)
    for i in range(total):
        if i == 360:  # t=6 s: bombardeo para mostrar despertar + re-estabilizar
            b = crear_circulo(Vec2(-3.0, 11.0), 0.5, masa=4.0,
                              friccion=0.4, restitucion=0.2)
            b.vel = Vec2(1.5, 0.0)
            m.agregar(b)
        m.paso()
        if i % CADA == 0:
            frames.append(registrar(m))
    html = PLANTILLA.replace("__FRAMES__", json.dumps(frames))
    with open("demo.html", "w") as f:
        f.write(html)
    print(f"demo.html generado: {len(frames)} fotogramas, "
          f"{len(frames[0]['c'])} cuerpos.")


PLANTILLA = """<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8">
<title>Motor de física 2D — demo</title>
<style>
body{background:#0b0e12;color:#e5e7eb;font-family:monospace;text-align:center}
canvas{background:#101418;border:1px solid #333}
button{margin:6px;padding:6px 14px;font-family:monospace}
</style></head><body>
<h3>Motor de física 2D — pirámide estable (a los 6 s cae una bola)</h3>
<canvas id="cv" width="900" height="680"></canvas><br>
<button id="pp">⏸ pausa</button>
<button id="re">↺ reiniciar</button>
<input id="sc" type="range" min="0" max="1000" value="0" style="width:400px">
<span id="st"></span>
<script>
const FRAMES = __FRAMES__;
const cv = document.getElementById('cv'), ctx = cv.getContext('2d');
const ESC = 42, OX = 60, OY = 640;
const X = x => OX + x * ESC, Y = y => OY - y * ESC;
let i = 0, play = true;
function color(b){
  if (b.e) return '#6b7280';
  if (b.f === 'c') return b.d ? '#2b4d75' : '#5aa9ff';
  return b.d ? '#7a5c2e' : '#f59e42';
}
function dibujar(fr){
  ctx.clearRect(0, 0, cv.width, cv.height);
  for (const s of fr.s){
    ctx.strokeStyle = s[4] === 'cuerda' ? '#9ae6b4' : '#ff5555';
    ctx.setLineDash(s[4] === 'cuerda' ? [4, 3] : []);
    ctx.beginPath(); ctx.moveTo(X(s[0]), Y(s[1]));
    ctx.lineTo(X(s[2]), Y(s[3])); ctx.stroke(); ctx.setLineDash([]);
  }
  for (const b of fr.c){
    ctx.fillStyle = color(b); ctx.strokeStyle = '#eee'; ctx.lineWidth = 1;
    ctx.beginPath();
    if (b.f === 'c'){
      ctx.arc(X(b.x), Y(b.y), b.r * ESC, 0, 7);
      ctx.fill(); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(X(b.x), Y(b.y));
      ctx.lineTo(X(b.x + b.r * Math.cos(b.a)), Y(b.y + b.r * Math.sin(b.a)));
      ctx.strokeStyle = '#0b0e12'; ctx.lineWidth = 2; ctx.stroke();
    } else {
      const ca = Math.cos(b.a), sa = Math.sin(b.a);
      b.v.forEach(([lx, ly], k) => {
        const px = X(b.x + lx * ca - ly * sa), py = Y(b.y + lx * sa + ly * ca);
        k ? ctx.lineTo(px, py) : ctx.moveTo(px, py);
      });
      ctx.closePath(); ctx.fill(); ctx.stroke();
    }
  }
  document.getElementById('st').textContent =
    `t=${(i / 30).toFixed(1)}s  E=${fr.e.toExponential(1)}  dormidos=${fr.d}/${fr.n}`;
  document.getElementById('sc').value = Math.round(i / (FRAMES.length - 1) * 1000);
}
document.getElementById('pp').onclick = e => {
  play = !play; e.target.textContent = play ? '⏸ pausa' : '▶ seguir';
};
document.getElementById('re').onclick = () => { i = 0; };
document.getElementById('sc').oninput = e => {
  i = Math.round(e.target.value / 1000 * (FRAMES.length - 1)); play = false;
  document.getElementById('pp').textContent = '▶ seguir';
  dibujar(FRAMES[i]);
};
setInterval(() => {
  if (!play) return;
  dibujar(FRAMES[i]);
  i = (i + 1) % FRAMES.length;
}, 1000 / 30);
dibujar(FRAMES[0]);
</script></body></html>
"""

if __name__ == "__main__":
    main()
