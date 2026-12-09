// Banc : moteurs de l'appli (EM, MNS 50 cm) et de la 3D (EV3, points LiDAR) sur des toits de géométrie connue.
const { loadEV3, loadEM } = require('./load.js');
const { generer, CAS } = require('./synth.js');

function ringOf(geom) {
  const polys = geom.type === 'Polygon' ? [geom.coordinates] : geom.coordinates;
  let best = null, ba = -1;
  for (const p of polys) { const r = p[0]; let a = 0; for (let i = 0, j = r.length - 1; i < r.length; j = i++) a += (r[j][0] + r[i][0]) * (r[j][1] - r[i][1]); a = Math.abs(a / 2); if (a > ba) { ba = a; best = r; } }
  return best;
}

function runEV3(EV3, P, geom, voisins) {
  const t0 = Date.now();
  const rec = EV3.recalerEmprise(P, geom);
  // les voisins subissent le même recalage que le bâtiment (décalage BD TOPO local)
  const vs = (voisins || []).map((g) => ({ type: 'MultiPolygon', coordinates: EV3.toPolygons(g).map((p) => p.map((r) => r.map(([x, y]) => [x + rec.dx, y + rec.dy]))) }));
  const res = EV3.analyseRoof(P, rec.geom, { voisins: vs });
  let model = null, err = null;
  try { const cg = res.debord && res.debord.contourMesure ? { type: 'MultiPolygon', coordinates: res.debord.contourMesure } : rec.geom; const m = EV3.modeleToit(res, cg); if (m.faces.length && m.couverture > 0.8 && m.couverture < 1.2) model = m; else err = 'couverture ' + (m.couverture * 100).toFixed(0) + '%'; } catch (e) { err = String(e); }
  let aire3d = null;
  if (model) {
    aire3d = 0;
    for (const f of model.faces) { // aire 3D d'un polygone plan
      let sx = 0, sy = 0, sz = 0; const p = f.pts;
      for (let i = 0; i < p.length; i++) { const a = p[i], b = p[(i + 1) % p.length]; sx += (a[1] - b[1]) * (a[2] + b[2]); sy += (a[2] - b[2]) * (a[0] + b[0]); sz += (a[0] - b[0]) * (a[1] + b[1]); }
      aire3d += Math.hypot(sx, sy, sz) / 2;
    }
  }
  return { surf: res.surfaceReelle, toit: res.surfaceToiture, deb: res.debord, nPans: res.pans.length, pentes: res.pans.map((p) => +p.pente.toFixed(1)), emprise: res.emprise, aire3d, model, err, ms: Date.now() - t0, shift: [rec.dx, rec.dy], res };
}

function runEM(EM, mns, geom, debord) {
  const ring = ringOf(geom);
  const r93 = ring.slice(0, -1).map(([x, y]) => ({ x, y }));
  const R = EM.analyser(mns, r93, 0);
  const o = r93[0];
  const pts = r93.map((q) => ({ x: q.x - o.x, y: q.y - o.y }));
  const m = EM.metre({ pts, relief: R, props: {} }, { debord });
  return { dev: m.dev, coef: R ? R.coef : null, pente: m.pente, type: m.type, emprise: m.emprise };
}

module.exports = { runEV3, runEM, ringOf };

if (require.main === module) {
  const ev3File = process.argv[2] || 'ev3_orig.js';
  const EV3 = loadEV3(ev3File), EM = loadEM(process.env.EM || 'em_orig.js');
  const variantes = [
    { tag: 'murs', opts: {} },
    { tag: 'murs+décalage 1,2 m', opts: { decalage: [1.0, -0.7], seed: 11 } },
    { tag: 'ardoise peu lue 6/m²', opts: { densite: 6, seed: 5 } },
  ];
  const pct = (a, b) => (a == null ? '   —  ' : ((a / b - 1) * 100).toFixed(1).padStart(6) + '%');
  console.log('cas'.padEnd(34), 'variante'.padEnd(20), 'vrai m²'.padStart(8), 'vraiMurs'.padStart(8), '| appli(déb.vrai)', ' appli(40cm)', '| EV3 pans', ' EV3 maquette', ' nP  err');
  for (const cas of CAS) for (const v of variantes) {
    const S = generer(cas, v.opts);
    const ov = (cas.wings[0].ov != null ? cas.wings[0].ov : 0.4);
    const a1 = runEM(EM, S.mns, S.geom, ov), a2 = runEM(EM, S.mns, S.geom, 0.4);
    const e = runEV3(EV3, S.P, S.geom, S.voisinsGeom);
    const dm = e.deb && e.deb.moyen != null ? (e.deb.moyen * 100).toFixed(0) + 'cm' : '—';
    console.log(cas.nom.padEnd(34), v.tag.padEnd(20), S.vrai.toFixed(1).padStart(8), S.vraiMurs.toFixed(1).padStart(8), '|', pct(a2.dev, S.vrai).padStart(12), '|', pct(e.surf, S.vraiMurs).padStart(9), pct(e.aire3d, S.vraiMurs).padStart(12), '| toiture', pct(e.toit, S.vrai).padStart(8), dm.padStart(6), String(e.nPans).padStart(3), e.err || '');
  }
}
