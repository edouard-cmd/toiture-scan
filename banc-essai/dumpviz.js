// Exporte, pour une maison, ce qu'il faut pour la planche visuelle.
const fs = require('fs');
const { loadEV3 } = require('./load.js');
const { loadHouse } = require('./real.js');
const ev3File = process.argv[2];
const outDir = process.argv[3];
const only = process.argv.slice(4);
const EV3 = loadEV3(ev3File);
fs.mkdirSync(outDir, { recursive: true });
const files = fs.readdirSync('data').filter((f) => f.endsWith('.json') && (!only.length || only.some((o) => f.startsWith(o)))).sort();
for (const f of files) {
  const h = loadHouse('data/' + f);
  const rec = EV3.recalerEmprise(h.P, h.geom);
  const vs = (h.near || []).map((n) => ({ type: 'MultiPolygon', coordinates: EV3.toPolygons(n.geom).map((p) => p.map((r) => r.map(([x, y]) => [x + rec.dx, y + rec.dy]))) }));
  const res = EV3.analyseRoof(h.P, rec.geom, { voisins: vs });
  let model = null, err = null;
  try { const cg = res.debord && res.debord.contourMesure ? { type: 'MultiPolygon', coordinates: res.debord.contourMesure } : rec.geom; model = EV3.modeleToit(res, cg); } catch (e) { err = String(e); }
  const pts = [];
  const bb = EV3.polygonsBounds(EV3.toPolygons(h.geom));
  for (let i = 0; i < h.P.count; i++) { if (h.P.x[i] < bb.minX - 3 || h.P.x[i] > bb.maxX + 3 || h.P.y[i] < bb.minY - 3 || h.P.y[i] > bb.maxY + 3) continue; pts.push([+h.P.x[i].toFixed(2), +h.P.y[i].toFixed(2), +h.P.z[i].toFixed(2), h.P.cls[i], res.label[i]]); }
  const out = {
    f, id: h.id, props: h.props, geom: h.geom, recGeom: rec.geom, shift: [rec.dx, rec.dy], near: h.near, ortho: h.ortho, zSol: res.zSol,
    pans: res.pans.map((p) => ({ pente: p.pente, az: p.azimut, sol: p.surfaceSol, reel: p.surfaceReelle, cells: p.cells, n: p.points })),
    vides: res.videsXY, dehors: res.dehorsXY || [], debord: res.debord, toit: res.surfaceToiture, maille: res.maille, surf: res.surfaceReelle, emprise: res.emprise,
    model: model && { faces: model.faces, aretes: model.aretes.map((a) => ({ type: a.type, a: a.a, b: a.b, long: a.long })), lineaires: model.lineaires, couverture: model.couverture, contour: model.contour }, err, pts,
  };
  fs.writeFileSync(`${outDir}/${f}`, JSON.stringify(out));
}
