// Où est le bord du toit par rapport à l'emprise BD TOPO ? Mesure, arête par arête, du débord vu par le LiDAR.
const fs = require('fs');
const { loadEV3 } = require('./load.js');
const { loadHouse } = require('./real.js');
const EV3 = loadEV3('ev3_orig.js');

function edgeOffsets(P, geom, near, zSol) {
  const polys = EV3.toPolygons(geom);
  const out = [];
  const nearPolys = (near || []).map((n) => EV3.toPolygons(n.geom));
  for (const rings of polys) {
    const r = rings[0];
    // sens : on veut la normale extérieure
    let a2 = 0; for (let i = 0; i + 1 < r.length; i++) a2 += r[i][0] * r[i + 1][1] - r[i + 1][0] * r[i][1];
    const ccw = a2 > 0;
    for (let i = 0; i + 1 < r.length; i++) {
      const A = r[i], B = r[i + 1], dx = B[0] - A[0], dy = B[1] - A[1], L = Math.hypot(dx, dy);
      if (L < 3) continue;
      const ux = dx / L, uy = dy / L, nx = ccw ? uy : -uy, ny = ccw ? -ux : ux; // normale extérieure
      // mitoyen : un voisin touche le milieu de l'arête côté extérieur
      const mx = (A[0] + B[0]) / 2 + nx * 0.6, my = (A[1] + B[1]) / 2 + ny * 0.6;
      const mitoyen = nearPolys.some((pp) => EV3.inPolygons(mx, my, pp));
      const bins = new Array(40).fill(0); // s de -1.5 à +2.5 par 10 cm
      for (let k = 0; k < P.count; k++) {
        if (P.cls[k] !== 6 || P.z[k] < zSol + 1.5) continue;
        const qx = P.x[k] - A[0], qy = P.y[k] - A[1];
        const t = (qx * ux + qy * uy) / L; if (t < 0.15 || t > 0.85) continue;
        const s = qx * nx + qy * ny; if (s < -1.5 || s >= 2.5) continue;
        bins[Math.floor((s + 1.5) / 0.1)]++;
      }
      const inner = bins.slice(0, 10).reduce((a, b) => a + b, 0) / 10;
      if (inner < 2) { out.push({ L, mitoyen, off: null }); continue; }
      let e = 15; // bin de s=0
      // on part de l'intérieur et on avance tant que la densité reste > 50 %
      let k = 0; while (k < 40 && bins[k] >= 0.5 * inner) k++;
      // lissage : autoriser un trou d'un bin
      while (k + 1 < 40 && bins[k + 1] >= 0.5 * inner) { k++; while (k < 40 && bins[k] >= 0.5 * inner) k++; }
      out.push({ L, mitoyen, off: -1.5 + k * 0.1, inner });
    }
  }
  return out;
}
module.exports = { edgeOffsets };
if (require.main === module) {
  const files = fs.readdirSync('data').filter((f) => f.endsWith('.json')).sort();
  const agg = {};
  for (const f of files) {
    const h = loadHouse('data/' + f);
    const sol = []; for (let i = 0; i < h.P.count; i++) if (h.P.cls[i] === 2) sol.push(h.P.z[i]);
    const zSol = EV3.median(sol);
    const rec = EV3.recalerEmprise(h.P, h.geom);
    const e0 = edgeOffsets(h.P, h.geom, h.near, zSol).filter((e) => e.off != null && !e.mitoyen);
    const e1 = edgeOffsets(h.P, rec.geom, h.near, zSol).filter((e) => e.off != null && !e.mitoyen);
    const o = h.props.origine_du_batiment || '?';
    const w = (E) => E.reduce((s, e) => s + e.off * e.L, 0) / Math.max(1e-9, E.reduce((s, e) => s + e.L, 0));
    (agg[o] = agg[o] || []).push([w(e0), w(e1)]);
    console.log(f.padEnd(20), o.slice(0, 10).padEnd(10), 'brut', e0.map((e) => e.off.toFixed(1)).join(' ').padEnd(40), '| recalé', e1.map((e) => e.off.toFixed(1)).join(' '), '| moy', w(e0).toFixed(2), w(e1).toFixed(2), 'décalage', Math.hypot(rec.dx, rec.dy).toFixed(2));
  }
  for (const [o, v] of Object.entries(agg)) {
    const m = (i) => (v.reduce((s, x) => s + x[i], 0) / v.length).toFixed(2);
    console.log(o, v.length, 'débord moyen brut', m(0), 'recalé', m(1));
  }
}
