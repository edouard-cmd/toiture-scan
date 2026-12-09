// Toits synthétiques à géométrie exacte : nuage de points façon LiDAR HD, MNS 50 cm, emprise BD TOPO, vérité terrain.
const pc = require('polygon-clipping');
const D2R = Math.PI / 180;
const X0 = 452000, Y0 = 6921000; // ordre de grandeur Lambert 93 (Calvados)

function rng(seed) { let a = seed >>> 0; return () => { a |= 0; a = (a + 0x6d2b79f5) | 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
function gauss(r) { let u = 0, v = 0; while (u === 0) u = r(); v = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v); }

// Aile : rectangle (cx, cy, ang°, L le long du faîtage, W en travers), type gable | hip | shed | flat | box.
function wing(o) {
  const w = Object.assign({ ang: 0, pitch: 40, he: 5, ov: 0.4, ovr: 0.3, type: 'gable', truth: true, cutU: null }, o);
  const a = w.ang * D2R; w.ux = Math.cos(a); w.uy = Math.sin(a); w.t = Math.tan(w.pitch * D2R);
  return w;
}
function loc(w, x, y) { const dx = x - w.cx, dy = y - w.cy; return [dx * w.ux + dy * w.uy, -dx * w.uy + dy * w.ux]; }
// hauteur de l'aile en (x,y) ou null hors de son toit ; renvoie aussi le facteur 1/cos de la face
function zWing(w, x, y) {
  const [u, v] = loc(w, x, y), L2 = w.L / 2, W2 = w.W / 2;
  if (w.type === 'gable') {
    const uMin = w.cutU ? w.cutU[0] : -L2 - w.ovr, uMax = w.cutU ? w.cutU[1] : L2 + w.ovr;
    if (u < uMin || u > uMax || Math.abs(v) > W2 + w.ov) return null;
    return [w.he + w.t * (W2 - Math.abs(v)), 1 / Math.cos(w.pitch * D2R)];
  }
  if (w.type === 'hip') {
    const tp = Math.tan((w.hipPitch || w.pitch) * D2R);
    if (Math.abs(u) > L2 + w.ov || Math.abs(v) > W2 + w.ov) return null;
    const zs = w.he + w.t * (W2 - Math.abs(v)), ze = w.he + tp * (L2 - Math.abs(u));
    return zs <= ze ? [zs, 1 / Math.cos(w.pitch * D2R)] : [ze, 1 / Math.cos((w.hipPitch || w.pitch) * D2R)];
  }
  if (w.type === 'shed') { // monte vers -v (côté du mur haut)
    if (Math.abs(u) > L2 + w.ovr || v > W2 + w.ov || v < -W2) return null;
    return [w.he + w.t * (W2 - v), 1 / Math.cos(w.pitch * D2R)];
  }
  if (w.type === 'flat' || w.type === 'box') {
    const o = w.type === 'box' ? 0 : w.ov;
    if (Math.abs(u) > L2 + o || Math.abs(v) > W2 + o) return null;
    return [w.he, 1];
  }
  return null;
}
function surface(wings, x, y, truthOnly = false) {
  let best = null;
  for (const w of wings) {
    if (truthOnly && !w.truth) continue;
    const r = zWing(w, x, y);
    if (r && (!best || r[0] > best[0])) best = r;
  }
  return best;
}
function rectRing(w, grow = 0, growR = grow) {
  const L2 = w.L / 2 + growR, W2 = w.W / 2 + grow;
  const c = [[-L2, -W2], [L2, -W2], [L2, W2], [-L2, W2]];
  return c.map(([u, v]) => [w.cx + u * w.ux - v * w.uy, w.cy + u * w.uy + v * w.ux]);
}
function union(rings) {
  const r = pc.union(...rings.map((q) => [[...q, q[0]]]));
  return r; // MultiPolygon coords
}

/**
 * cas = { nom, wings, voisins? (ailes des voisins mitoyens) }
 * opts = { densite, sigma, decalage:[dx,dy], empriseToit (true = emprise BD TOPO au bord du toit), seed }
 */
function generer(cas, opts = {}) {
  const o = Object.assign({ densite: 25, sigma: 0.05, sxy: 0.08, decalage: [0, 0], empriseToit: false, seed: 7, marge: 12 }, opts);
  const r = rng(o.seed);
  const wings = cas.wings.map((w) => wing(Object.assign({}, w, { cx: X0 + w.cx, cy: Y0 + w.cy })));
  const voisins = (cas.voisins || []).map((w) => wing(Object.assign({}, w, { cx: X0 + w.cx, cy: Y0 + w.cy })));
  const tous = wings.concat(voisins);
  const murs = union(wings.filter((w) => w.type !== 'box' && !w.dormer).map((w) => rectRing(w)));
  const toitOut = union(wings.filter((w) => w.type !== 'box' && !w.dormer).map((w) => rectRing(w, w.ov, w.type === 'gable' || w.type === 'shed' ? w.ovr : w.ov)));
  // emprise BD TOPO : murs (ou bord du toit), décalée
  const emp = o.empriseToit ? toitOut : murs;
  const geom = { type: 'MultiPolygon', coordinates: emp.map((p) => p.map((ring) => ring.map(([x, y]) => [x + o.decalage[0], y + o.decalage[1]]))) };
  // boîte
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const w of tous) for (const [x, y] of rectRing(w, w.ov + 0.5)) { minX = Math.min(minX, x); maxX = Math.max(maxX, x); minY = Math.min(minY, y); maxY = Math.max(maxY, y); }
  const box = { minX: minX - o.marge, minY: minY - o.marge, maxX: maxX + o.marge, maxY: maxY + o.marge };
  const n = Math.round((box.maxX - box.minX) * (box.maxY - box.minY) * o.densite);
  const X = new Float64Array(n), Y = new Float64Array(n), Z = new Float64Array(n), C = new Uint8Array(n);
  for (let i = 0; i < n; i++) {
    const x = box.minX + r() * (box.maxX - box.minX), y = box.minY + r() * (box.maxY - box.minY);
    const s = surface(tous, x, y);
    X[i] = x + gauss(r) * o.sxy; Y[i] = y + gauss(r) * o.sxy;
    if (s) { Z[i] = s[0] + gauss(r) * o.sigma; C[i] = 6; } else { Z[i] = gauss(r) * o.sigma * 0.6; C[i] = 2; }
  }
  const P = { x: X, y: Y, z: Z, cls: C, count: n };
  // vérité : surface réelle (avec débords), et dans l'emprise des murs
  const cs = 0.02;
  let vrai = 0, vraiMurs = 0;
  const mursPolys = murs.map((p) => p.map((ring) => ring.map((q) => [q[0], q[1]])));
  const inMP = (x, y, mp) => mp.some((p) => inRing(x, y, p[0]) && !p.slice(1).some((h) => inRing(x, y, h)));
  for (let x = minX; x < maxX; x += cs) for (let y = minY; y < maxY; y += cs) {
    const s = surface(wings, x + cs / 2, y + cs / 2, true);
    if (!s) continue;
    vrai += s[1] * cs * cs;
    if (inMP(x + cs / 2, y + cs / 2, mursPolys)) vraiMurs += s[1] * cs * cs;
  }
  // MNS 50 cm (ligne 0 = Nord), comme le WMS IGN
  const bb = { x0: Math.floor(minX - 3), y0: Math.floor(minY - 3), x1: Math.ceil(maxX + 3), y1: Math.ceil(maxY + 3) };
  const W = Math.round((bb.x1 - bb.x0) / 0.5), Hh = Math.round((bb.y1 - bb.y0) / 0.5);
  const zg = new Float32Array(W * Hh);
  for (let j = 0; j < Hh; j++) for (let i = 0; i < W; i++) {
    const x = bb.x0 + (i + 0.5) * 0.5, y = bb.y1 - (j + 0.5) * 0.5, s = surface(tous, x, y);
    zg[j * W + i] = (s ? s[0] : 0) + gauss(r) * o.sigma + 30;
  }
  const empAire = murs.reduce((a, p) => a + ringArea(p[0]) - p.slice(1).reduce((t, h) => t + ringArea(h), 0), 0);
  const voisinsGeom = voisins.map((w) => { const r = rectRing(w).map(([x, y]) => [x + o.decalage[0], y + o.decalage[1]]); return { type: 'Polygon', coordinates: [[...r, r[0]]] }; });
  return { nom: cas.nom, P, geom, mns: { z: zg, w: W, h: Hh, bb }, vrai, vraiMurs, empMurs: empAire, wings, voisinsGeom };
}
function inRing(x, y, ring) { let ins = false; for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) { const xi = ring[i][0], yi = ring[i][1], xj = ring[j][0], yj = ring[j][1]; if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) ins = !ins; } return ins; }
function ringArea(r) { let a = 0; for (let i = 0, j = r.length - 1; i < r.length; j = i++) a += (r[j][0] + r[i][0]) * (r[j][1] - r[i][1]); return Math.abs(a / 2); }

// --- Catalogue de toits ---
const CAS = [
  { nom: 'deux-pans 12x8 40°', wings: [{ cx: 0, cy: 0, L: 12, W: 8, pitch: 40 }] },
  { nom: 'croupe 12x9 30°', wings: [{ cx: 0, cy: 0, L: 12, W: 9, pitch: 30, type: 'hip' }] },
  { nom: 'pente faible 15° croupe', wings: [{ cx: 0, cy: 0, L: 11, W: 9, pitch: 15, type: 'hip' }] },
  { nom: 'ardoise 55° deux-pans', wings: [{ cx: 0, cy: 0, ang: 23, L: 10, W: 7, pitch: 55 }] },
  { nom: 'L deux-pans', wings: [{ cx: 0, cy: 0, L: 14, W: 8, pitch: 45 }, { cx: 4, cy: 6, ang: 90, L: 8, W: 7, pitch: 45, cutU: [-6.5, 4.3] }] },
  { nom: 'L croupes', wings: [{ cx: 0, cy: 0, ang: 12, L: 13, W: 8, pitch: 35, type: 'hip' }, { cx: 3.0, cy: 7.0, ang: 102, L: 10, W: 7, pitch: 35, type: 'hip' }] },
  { nom: 'T deux-pans', wings: [{ cx: 0, cy: 0, L: 14, W: 8, pitch: 40 }, { cx: 0, cy: 7, ang: 90, L: 8, W: 6, pitch: 40, cutU: [-7.5, 4.3] }] },
  { nom: 'décroché en hauteur', wings: [{ cx: -4, cy: 0, L: 8, W: 8, pitch: 45, he: 5.5 }, { cx: 3.5, cy: 0, L: 7, W: 8, pitch: 45, he: 4.3 }] },
  { nom: 'décroché en plan 0,8 m', wings: [{ cx: -4, cy: 0, L: 8, W: 8, pitch: 45 }, { cx: 3.5, cy: 0.8, L: 7, W: 8, pitch: 45 }] },
  { nom: 'décroché plan + hauteur', wings: [{ cx: -4, cy: 0, L: 8, W: 8.5, pitch: 40, he: 5.5 }, { cx: 3.5, cy: 1.2, L: 7, W: 7, pitch: 40, he: 4.6 }] },
  { nom: 'petit décroché 30 cm', wings: [{ cx: -4, cy: 0, L: 8, W: 8, pitch: 42, he: 5.3 }, { cx: 3.5, cy: 0, L: 7, W: 8, pitch: 42, he: 5.0 }] },
  { nom: 'deux-pans + appentis', wings: [{ cx: 0, cy: 0, L: 12, W: 8, pitch: 45 }, { cx: 0, cy: -5.75, L: 9, W: 3.5, pitch: 18, he: 2.8, type: 'shed', ov: 0.3 }] },
  { nom: 'deux-pans + lucarnes + cheminée', wings: [{ cx: 0, cy: 0, L: 13, W: 8.5, pitch: 48 },
    { cx: -3, cy: -3.2, ang: 90, L: 2.2, W: 1.8, pitch: 45, he: 5.9, ov: 0.15, ovr: 0.1, dormer: true },
    { cx: 3, cy: -3.2, ang: 90, L: 2.2, W: 1.8, pitch: 45, he: 5.9, ov: 0.15, ovr: 0.1, dormer: true },
    { cx: 4.5, cy: 1, L: 0.6, W: 0.8, he: 10.5, type: 'box', truth: false }] },
  { nom: 'deux-pans + extension toit plat', wings: [{ cx: 0, cy: 0, L: 12, W: 8, pitch: 40 }, { cx: 3, cy: -6, L: 5, W: 4, he: 3, type: 'flat', ov: 0.1 }] },
  { nom: 'villa complexe', wings: [{ cx: 0, cy: 0, ang: -8, L: 12, W: 9, pitch: 40, type: 'hip' }, { cx: 6.5, cy: 5, ang: 82, L: 9, W: 6.5, pitch: 40 , cutU: [-7, 4.8] },
    { cx: -7.6, cy: -0.5, ang: -8, L: 3.5, W: 6, pitch: 30, he: 3.2, type: 'hip' }, { cx: -1.5, cy: -4.2, ang: 82, L: 2.2, W: 1.8, pitch: 45, he: 6.2, ov: 0.15, ovr: 0.1, dormer: true }] },
  { nom: 'mitoyen entre deux voisins', wings: [{ cx: 0, cy: 0, L: 7, W: 9, pitch: 45, ovr: 0 }],
    voisins: [{ cx: -6.5, cy: 0, L: 6, W: 9, pitch: 45, he: 6.5, ovr: 0 }, { cx: 6, cy: 0.5, L: 5, W: 10, pitch: 40, he: 4.5, ovr: 0 }] },
];
module.exports = { generer, CAS, X0, Y0 };
