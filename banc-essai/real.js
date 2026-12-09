// Banc sur maisons réelles : appli actuelle (EM, sans MNS), moteur 3D (EV3), estimateur de référence indépendant.
const fs = require('fs');
const { loadEV3, loadEM } = require('./load.js');
const { runEV3, ringOf } = require('./bench.js');

function loadHouse(file) {
  const d = JSON.parse(fs.readFileSync(file, 'utf8'));
  const raw = Buffer.from(d.pts, 'base64');
  const n = d.n;
  const P = { x: new Float64Array(n), y: new Float64Array(n), z: new Float64Array(n), cls: new Uint8Array(n), count: n };
  for (let j = 0; j < n; j++) {
    P.x[j] = d.o[0] + raw.readUInt16LE(j * 7) / 100;
    P.y[j] = d.o[1] + raw.readUInt16LE(j * 7 + 2) / 100;
    P.z[j] = d.o[2] + raw.readUInt16LE(j * 7 + 4) / 100;
    P.cls[j] = raw[j * 7 + 6];
  }
  d.P = P;
  return d;
}

// Référence indépendante : normale locale (ACP, rayon 0,9 m) sur chaque maille de 25 cm de l'emprise,
// surface = Σ maille / cos(pente locale). Les mailles dont le voisinage n'est pas plan (arête, cheminée) prennent la médiane de leurs voisines planes.
function reference(EV3, P, geom) {
  const polys = EV3.toPolygons(geom), bb = EV3.polygonsBounds(polys);
  const idx = [];
  for (let i = 0; i < P.count; i++) if (P.cls[i] === 6 && P.x[i] > bb.minX - 1 && P.x[i] < bb.maxX + 1 && P.y[i] > bb.minY - 1 && P.y[i] < bb.maxY + 1) idx.push(i);
  const G = new Map(), cg = 0.5;
  for (const i of idx) { const k = Math.floor(P.x[i] / cg) + ',' + Math.floor(P.y[i] / cg); if (!G.has(k)) G.set(k, []); G.get(k).push(i); }
  const near = (x, y, r) => { const out = []; for (let gx = Math.floor((x - r) / cg); gx <= Math.floor((x + r) / cg); gx++) for (let gy = Math.floor((y - r) / cg); gy <= Math.floor((y + r) / cg); gy++) for (const i of G.get(gx + ',' + gy) || []) if ((P.x[i] - x) ** 2 + (P.y[i] - y) ** 2 <= r * r) out.push(i); return out; };
  const cs = 0.25; let plan = 0, dev = 0, nPlan = 0, nTot = 0, sansPt = 0;
  const cells = [];
  for (let x = Math.floor(bb.minX / cs) * cs; x < bb.maxX; x += cs) for (let y = Math.floor(bb.minY / cs) * cs; y < bb.maxY; y += cs) {
    const cx = x + cs / 2, cy = y + cs / 2;
    if (!EV3.inPolygons(cx, cy, polys)) continue;
    nTot++;
    const v = near(cx, cy, 0.9);
    if (v.length < 8) { sansPt++; cells.push(null); continue; }
    // plan local : on prend le point le plus proche et ses voisins à la même hauteur que le plan dominant
    const pl = EV3.fitPlane(P, v);
    let r2 = 0; for (const i of v) { const d = pl.n[0] * (P.x[i] - pl.c[0]) + pl.n[1] * (P.y[i] - pl.c[1]) + pl.n[2] * (P.z[i] - pl.c[2]); r2 += d * d; }
    const rms = Math.sqrt(r2 / v.length);
    cells.push(rms < 0.08 ? 1 / Math.max(0.2, pl.n[2]) : -1);
    if (rms < 0.08) nPlan++;
  }
  const ok = cells.filter((c) => c > 0);
  ok.sort((a, b) => a - b);
  const med = ok.length ? ok[ok.length >> 1] : 1;
  const aireMaille = EV3.polygonsArea(polys) / Math.max(1, nTot);
  for (const c of cells) { plan += aireMaille; dev += aireMaille * (c && c > 0 ? c : med); }
  return { dev, plan, coef: dev / plan, planes: nPlan / Math.max(1, nTot), sansPt: sansPt / Math.max(1, nTot) };
}

module.exports = { loadHouse, reference };

if (require.main === module) {
  const ev3File = process.argv[2] || 'ev3_orig.js';
  const outFile = process.argv[3] || 'out_orig.json';
  const EV3 = loadEV3(ev3File), EM = loadEM(process.env.EM || 'em_orig.js');
  const files = fs.readdirSync('data').filter((f) => f.endsWith('.json')).sort();
  const rows = [];
  for (const f of files) {
    const h = loadHouse('data/' + f);
    const ring = ringOf(h.geom), o = ring[0];
    // appli actuelle : WFS MNS en 400 -> pas de relief -> pente estimée BD TOPO
    const pts = ring.slice(0, -1).map(([x, y]) => ({ x: x - o[0], y: y - o[1] }));
    const app = EM.metre({ pts, relief: null, props: h.props }, { debord: 0.4 });
    const e = runEV3(EV3, h.P, h.geom, (h.near || []).map((n) => n.geom));
    const rec = EV3.recalerEmprise(h.P, h.geom);
    const ref = reference(EV3, h.P, rec.geom);
    const row = {
      f, id: h.id, usage: h.props.usage_1, origine: h.props.origine_du_batiment, methode: h.props.methode_d_acquisition_planimetrique,
      emprise: EV3.polygonsArea(EV3.toPolygons(h.geom)),
      app: { dev: app.dev, pente: app.pente, src: app.penteSource, type: app.type },
      ev3: { surf: e.surf, toit: e.toit, debMoy: e.deb && e.deb.moyen, debPart: e.deb && e.deb.partMesuree, horsBat: e.res.surfaceHorsBatiment, nPans: e.nPans, pentes: e.pentes, aire3d: e.aire3d, err: e.err, shift: e.shift, expl: e.res.pointsExpliques / Math.max(1, e.res.pointsToit), sansPan: e.res.surfaceSansPan, lin: e.model && e.model.lineaires },
      ref,
    };
    rows.push(row);
    const p = (a, b) => (a == null ? '  —  ' : ((a / b - 1) * 100).toFixed(1).padStart(6) + '%');
    console.log(f.padEnd(20), (row.usage || '').slice(0, 10).padEnd(10), (row.origine || '').slice(0, 9).padEnd(9), row.emprise.toFixed(0).padStart(4),
      '| réf', ref.dev.toFixed(1).padStart(6), (ref.planes * 100).toFixed(0).padStart(3) + '%',
      '| appli', app.dev.toFixed(1).padStart(6), app.penteSource.padEnd(7), app.pente.toFixed(0).padStart(3) + '°',
      '| EV3', e.surf.toFixed(1).padStart(6), p(e.surf, ref.dev), 'maq/toit', p(e.aire3d, e.toit || 1), String(e.nPans).padStart(2) + 'p', (row.ev3.expl * 100).toFixed(0) + '%', '| toit', (e.toit || 0).toFixed(1).padStart(6), 'déb', e.deb && e.deb.moyen != null ? (e.deb.moyen * 100).toFixed(0) + 'cm' : '—', 'hors', e.res.surfaceHorsBatiment.toFixed(1), e.err || '');
  }
  fs.writeFileSync(outFile, JSON.stringify(rows, null, 1));
}
