/* Everest Métré — géométrie et lecture des données IGN.
   Données : BAN (adresses), Géoplateforme WMTS (ortho), BD TOPO bâtiment (emprise),
   LiDAR HD MNS 50 cm (relief réel du toit : pente, pans, surface développée). */
window.EM = (function () {
  const D2R = Math.PI / 180, R2D = 180 / Math.PI;
  const SEGMENTATION = false;   // découpage en pans réels : voir releve()

  /* ---------- projection locale (mètres) ---------- */
  function local(ring, o) {
    const k = 111320 * Math.cos(o.lat * D2R);
    return ring.map(c => ({ x: (c[0] - o.lon) * k, y: (c[1] - o.lat) * 110540 }));
  }
  function unlocal(pts, o) {
    const k = 111320 * Math.cos(o.lat * D2R);
    return pts.map(p => [o.lon + p.x / k, o.lat + p.y / 110540]);
  }
  function area(p) {
    let s = 0;
    for (let i = 0, n = p.length; i < n; i++) { const q = p[(i + 1) % n]; s += p[i].x * q.y - q.x * p[i].y; }
    return Math.abs(s) / 2;
  }
  function perim(p) {
    let s = 0;
    for (let i = 0, n = p.length; i < n; i++) { const q = p[(i + 1) % n]; s += Math.hypot(q.x - p[i].x, q.y - p[i].y); }
    return s;
  }
  function centroid(p) {
    let x = 0, y = 0; p.forEach(q => { x += q.x; y += q.y; });
    return { x: x / p.length, y: y / p.length };
  }
  function dedupe(p) {
    const out = [];
    for (const q of p) { const l = out[out.length - 1]; if (!l || Math.hypot(l.x - q.x, l.y - q.y) > 0.15) out.push(q); }
    if (out.length > 2) { const a = out[0], b = out[out.length - 1]; if (Math.hypot(a.x - b.x, a.y - b.y) < 0.15) out.pop(); }
    return out;
  }
  function inPoly(x, y, poly) {
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const xi = poly[i].x, yi = poly[i].y, xj = poly[j].x, yj = poly[j].y;
      if (((yi > y) !== (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) inside = !inside;
    }
    return inside;
  }

  /* ---------- boîte orientée minimale : donne l'axe du faîtage ---------- */
  function obb(p) {
    let best = null;
    for (let i = 0, n = p.length; i < n; i++) {
      const q = p[(i + 1) % n], a = Math.atan2(q.y - p[i].y, q.x - p[i].x);
      const c = Math.cos(-a), s = Math.sin(-a);
      let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
      for (const t of p) {
        const X = t.x * c - t.y * s, Y = t.x * s + t.y * c;
        if (X < x0) x0 = X; if (X > x1) x1 = X; if (Y < y0) y0 = Y; if (Y > y1) y1 = Y;
      }
      const w = x1 - x0, h = y1 - y0, ar = w * h;
      if (!best || ar < best.ar) {
        const mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
        best = { ar, a, w, h, cx: mx * Math.cos(a) - my * Math.sin(a), cy: mx * Math.sin(a) + my * Math.cos(a) };
      }
    }
    let { a, w, h } = best;
    if (h > w) { a += Math.PI / 2; const t = w; w = h; h = t; }        // w = grand axe (faîtage)
    a = ((a % Math.PI) + Math.PI) % Math.PI;
    return { angle: a, L: w, W: h, c: { x: best.cx, y: best.cy } };
  }

  /* ---------- exposition ---------- */
  const ROSE = ['Nord', 'Nord-Est', 'Est', 'Sud-Est', 'Sud', 'Sud-Ouest', 'Ouest', 'Nord-Ouest'];
  function expo(nx, ny) {
    let az = Math.atan2(nx, ny) * R2D; if (az < 0) az += 360;
    return { az: Math.round(az), nom: ROSE[Math.round(az / 45) % 8] };
  }

  /* ================================================================
     LAMBERT 93 — les dalles LiDAR sont en EPSG:2154
     ================================================================ */
  const L93 = { n: 0.7256077650, C: 11754255.426, Xs: 700000.0, Ys: 12655612.0499, e: 0.0818191910428158, l0: 3 * D2R };
  function toL93(lon, lat) {
    const phi = lat * D2R, lam = lon * D2R, e = L93.e, es = e * Math.sin(phi);
    const L = Math.log(Math.tan(Math.PI / 4 + phi / 2) * Math.pow((1 - es) / (1 + es), e / 2));
    const R = L93.C * Math.exp(-L93.n * L), g = L93.n * (lam - L93.l0);
    return { x: L93.Xs + R * Math.sin(g), y: L93.Ys - R * Math.cos(g) };
  }

  /* ================================================================
     LECTURE DU MNS LiDAR HD
     ================================================================ */
  const WFS = 'https://data.geopf.fr/wfs/ows?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature';
  const COUCHES = ['IGNF_MNS-LIDAR-HD:dalle', 'IGNF_MNS_LIDAR-HD:dalle'];
  let _tplUrl = null;                 // gabarit d'URL de dalle, mémorisé
  const _cache = {};                  // grilles déjà lues

  async function trouverDalle(lon, lat) {
    if (_tplUrl) return _tplUrl;
    const d = 0.0004;
    const bbox = '&BBOX=' + (lon - d) + ',' + (lat - d) + ',' + (lon + d) + ',' + (lat + d) + ',EPSG:4326';
    // Index actuel des dalles LiDAR HD : le lien MNS est un GetMap WMS qui finit par « &BBOX ».
    try {
      const r = await fetch(WFS + '&TYPENAMES=' + encodeURIComponent('IGNF_LIDAR-HD_METADONNEE:metadata') + '&COUNT=1&SRSNAME=EPSG:4326&outputFormat=application/json' + bbox);
      if (r.ok) {
        const j = await r.json();
        const f = (j.features || [])[0];
        const u = f && f.properties && f.properties.url_mns;
        if (typeof u === 'string' && /^https?:\/\//.test(u)) {
          _tplUrl = (/BBOX$/i.test(u) ? u + '=0,0,1,1' : u) + (/WIDTH=/i.test(u) ? '' : '&WIDTH=1&HEIGHT=1');
          return _tplUrl;
        }
      }
    } catch (e) { /* anciennes couches ci-dessous */ }
    for (const c of COUCHES) {
      try {
        const r = await fetch(WFS + '&TYPENAMES=' + encodeURIComponent(c) + '&COUNT=1&SRSNAME=EPSG:4326&outputFormat=application/json' + bbox);
        if (!r.ok) continue;
        const j = await r.json();
        const f = (j.features || [])[0];
        if (!f) continue;
        for (const k in f.properties) {
          const v = f.properties[k];
          if (typeof v === 'string' && /^https?:\/\//.test(v) && /BBOX=/i.test(v)) { _tplUrl = v; return v; }
        }
      } catch (e) { /* couche suivante */ }
    }
    return null;
  }

  // remplace bbox / taille / format dans le gabarit renvoyé par le WFS
  function urlEmprise(tpl, bb, w, hgt, fmt) {
    let u = tpl
      .replace(/([?&]BBOX=)[^&]*/i, '$1' + [bb.x0, bb.y0, bb.x1, bb.y1].join(','))
      .replace(/([?&]WIDTH=)[^&]*/i, '$1' + w)
      .replace(/([?&]HEIGHT=)[^&]*/i, '$1' + hgt);
    if (fmt) u = u.replace(/([?&]FORMAT=)[^&]*/i, '$1' + encodeURIComponent(fmt));
    return u;
  }

  /* --- BIL 32 bits : suite brute de float32, aucun décodage --- */
  function parseBIL(buf, w, hgt) {
    if (buf.byteLength < w * hgt * 4) return null;
    const dv = new DataView(buf), z = new Float32Array(w * hgt);
    let ok = 0;
    for (let i = 0; i < w * hgt; i++) {
      const v = dv.getFloat32(i * 4, true);          // little-endian
      z[i] = v; if (v > -500 && v < 5000) ok++;
    }
    if (ok < w * hgt * 0.5) {                        // essai big-endian
      let ok2 = 0;
      for (let i = 0; i < w * hgt; i++) {
        const v = dv.getFloat32(i * 4, false);
        z[i] = v; if (v > -500 && v < 5000) ok2++;
      }
      if (ok2 < w * hgt * 0.5) return null;
    }
    return z;
  }

  /* --- GeoTIFF minimal : Float32, strips, non compressé ou Deflate --- */
  async function parseTIFF(buf) {
    const dv = new DataView(buf);
    const bo = dv.getUint16(0, true);
    const le = bo === 0x4949;
    if (!le && bo !== 0x4D4D) return null;
    const u16 = o => dv.getUint16(o, le), u32 = o => dv.getUint32(o, le);
    if (u16(2) !== 42) return null;
    let off = u32(4);
    const tag = {};
    const n = u16(off); off += 2;
    for (let i = 0; i < n; i++) {
      const p = off + i * 12, t = u16(p), ty = u16(p + 2), cnt = u32(p + 4);
      const sz = { 1: 1, 2: 1, 3: 2, 4: 4, 5: 8, 11: 4, 12: 8 }[ty] || 1;
      const tot = sz * cnt, vp = tot <= 4 ? p + 8 : u32(p + 8);
      const rd = k => ty === 3 ? u16(vp + k * 2) : u32(vp + k * 4);
      tag[t] = cnt === 1 ? rd(0) : Array.from({ length: Math.min(cnt, 4096) }, (_, k) => rd(k));
    }
    const w = tag[256], hgt = tag[257], bits = tag[258], comp = tag[259] || 1, fmt = tag[339] || 1;
    if (!w || !hgt || bits !== 32 || fmt !== 3) return null;
    const so = [].concat(tag[273] || []), sc = [].concat(tag[279] || []);
    const rps = tag[278] || hgt;
    const z = new Float32Array(w * hgt);
    let row = 0;
    for (let s = 0; s < so.length; s++) {
      let bytes = new Uint8Array(buf, so[s], sc[s]);
      if (comp === 8 || comp === 32946) {
        if (typeof DecompressionStream === 'undefined') return null;
        const ds = new DecompressionStream('deflate');
        const ab = await new Response(new Blob([bytes]).stream().pipeThrough(ds)).arrayBuffer();
        bytes = new Uint8Array(ab);
      } else if (comp !== 1) return null;
      const d = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
      const rows = Math.min(rps, hgt - row);
      for (let r = 0; r < rows; r++)
        for (let c = 0; c < w; c++) {
          const k = (r * w + c) * 4;
          if (k + 4 <= d.byteLength) z[(row + r) * w + c] = d.getFloat32(k, le);
        }
      row += rows;
    }
    return { z, w, h: hgt };
  }

  /* --- charge la grille d'altitudes couvrant une emprise Lambert 93 --- */
  async function lireMNS(lon, lat, bb) {
    const key = [bb.x0 | 0, bb.y0 | 0, bb.x1 | 0, bb.y1 | 0].join('_');
    if (_cache[key] !== undefined) return _cache[key];
    const tpl = await trouverDalle(lon, lat);
    if (!tpl) { _cache[key] = null; return null; }
    const px = 0.5;
    const w = Math.min(600, Math.max(16, Math.round((bb.x1 - bb.x0) / px)));
    const hgt = Math.min(600, Math.max(16, Math.round((bb.y1 - bb.y0) / px)));

    const essais = [
      { fmt: 'image/x-bil;bits=32', bil: true },
      { fmt: 'image/geotiff', bil: false },
      { fmt: null, bil: false }
    ];
    for (const t of essais) {
      try {
        const r = await fetch(urlEmprise(tpl, bb, w, hgt, t.fmt));
        if (!r.ok) continue;
        const buf = await r.arrayBuffer();
        if (buf.byteLength < 1024) continue;
        if (t.bil) {
          const z = parseBIL(buf, w, hgt);
          if (z) { const g = { z, w, h: hgt, bb, px: (bb.x1 - bb.x0) / w }; _cache[key] = g; return g; }
        } else {
          const p = await parseTIFF(buf);
          if (p) { const g = { z: p.z, w: p.w, h: p.h, bb, px: (bb.x1 - bb.x0) / p.w }; _cache[key] = g; return g; }
        }
      } catch (e) { /* format suivant */ }
    }
    _cache[key] = null;
    return null;
  }

  /* ================================================================
     ANALYSE DU RELIEF : pente, pans, surface développée
     ================================================================ */
  function analyser(grille, ringL93, debord) {
    const { z, w, h, bb } = grille;
    const px = (bb.x1 - bb.x0) / w, py = (bb.y1 - bb.y0) / h;
    const pas = (px + py) / 2;

    // masque : pixels dans l'emprise, érodée pour écarter les bords toit/sol
    const dedans = new Uint8Array(w * h);
    let nDedans = 0;
    for (let j = 0; j < h; j++) {
      const Y = bb.y1 - (j + 0.5) * py;
      for (let i = 0; i < w; i++) {
        const X = bb.x0 + (i + 0.5) * px;
        if (inPoly(X, Y, ringL93)) { dedans[j * w + i] = 1; nDedans++; }
      }
    }
    if (nDedans < 25) return null;

    const noyau = new Uint8Array(w * h);
    let nNoyau = 0;
    const er = Math.max(1, Math.round(0.8 / pas));
    for (let j = er; j < h - er; j++)
      for (let i = er; i < w - er; i++) {
        if (!dedans[j * w + i]) continue;
        let plein = 1;
        for (let dj = -er; dj <= er && plein; dj++)
          for (let di = -er; di <= er; di++)
            if (!dedans[(j + dj) * w + i + di]) { plein = 0; break; }
        if (plein) { noyau[j * w + i] = 1; nNoyau++; }
      }
    const M = nNoyau >= 25 ? noyau : dedans;
    const nM = nNoyau >= 25 ? nNoyau : nDedans;

    // pente et azimut par pixel
    const pente = new Float32Array(w * h), az = new Float32Array(w * h);
    const val = new Uint8Array(w * h);
    let nVal = 0, sDev = 0, sPlan = 0;
    const pentes = [];
    for (let j = 1; j < h - 1; j++)
      for (let i = 1; i < w - 1; i++) {
        const k = j * w + i;
        if (!M[k]) continue;
        const zc = z[k];
        if (!isFinite(zc) || zc < -400 || zc > 4000) continue;
        // Gradient unilatéral : sur un faîtage ou une noue, un gradient centré
        // enjambe l'arête et lit une pente fausse. On garde le versant le plus marqué.
        const xa = (z[k + 1] - zc) / px, xb = (zc - z[k - 1]) / px;
        const ya = (zc - z[k + w]) / py, yb = (z[k - w] - zc) / py;   // ligne 0 = Nord
        // Décroché, mur, rebord : une marche entre deux pixels voisins n'est pas une pente de toit.
        const marche = Math.tan(65 * D2R);
        if (Math.abs(xa) > marche || Math.abs(xb) > marche || Math.abs(ya) > marche || Math.abs(yb) > marche) continue;
        // Sur un pan, les deux côtés concordent : on prend la moyenne (bruit divisé par deux).
        // Sur une arête (faîtage, noue), ils divergent : on garde le côté le plus marqué.
        const dzx = Math.abs(xa - xb) < 0.35 ? (xa + xb) / 2 : (Math.abs(xa) > Math.abs(xb) ? xa : xb);
        const dzy = Math.abs(ya - yb) < 0.35 ? (ya + yb) / 2 : (Math.abs(ya) > Math.abs(yb) ? ya : yb);
        if (!isFinite(dzx) || !isFinite(dzy)) continue;
        const p = Math.atan(Math.hypot(dzx, dzy));
        if (p > 75 * D2R) continue;                     // mur ou artefact
        pente[k] = p; val[k] = 1; nVal++;
        pentes.push(p * R2D);
        let a = Math.atan2(-dzx, -dzy) * R2D; if (a < 0) a += 360;  // sens de la descente
        az[k] = a;
        sPlan += px * py;
        sDev += px * py / Math.cos(p);
      }
    if (nVal < 20) return null;

    pentes.sort((a, b) => a - b);
    const med = pentes[pentes.length >> 1];
    const q1 = pentes[Math.floor(pentes.length * 0.25)];
    const q3 = pentes[Math.floor(pentes.length * 0.75)];

    // Le long du faîtage et des arêtiers, le gradient s'annule sur un pixel :
    // ces crêtes se lisent à plat et sous-estiment le développé. On les écarte.
    const seuilCrete = Math.max(6 * D2R, med * D2R * 0.55);
    let sDev2 = 0, sPlan2 = 0;
    for (let k = 0; k < w * h; k++) {
      if (!val[k] || pente[k] < seuilCrete) continue;
      sPlan2 += px * py;
      sDev2 += px * py / Math.cos(pente[k]);
    }
    if (sPlan2 > sPlan * 0.5) { sDev = sDev2; sPlan = sPlan2; }

    // regroupement par exposition : 8 secteurs, composantes connexes
    const sect = new Int16Array(w * h).fill(-1);
    for (let k = 0; k < w * h; k++)
      if (val[k] && pente[k] > 8 * D2R) sect[k] = Math.round(az[k] / 45) % 8;

    const lab = new Int32Array(w * h).fill(-1);
    const groupes = [];
    const pile = [];
    for (let k0 = 0; k0 < w * h; k0++) {
      if (sect[k0] < 0 || lab[k0] >= 0) continue;
      const id = groupes.length, s0 = sect[k0];
      let n = 0, sp = 0, sd = 0, spn = 0, sx = 0, sy = 0;
      pile.length = 0; pile.push(k0); lab[k0] = id;
      while (pile.length) {
        const k = pile.pop(), i = k % w, j = (k / w) | 0;
        n++; sp += pente[k];
        sx += Math.sin(az[k] * D2R); sy += Math.cos(az[k] * D2R);
        if (pente[k] >= Math.max(6 * D2R, med * D2R * 0.55)) { sd += px * py / Math.cos(pente[k]); spn += px * py; }
        const vo = [k - 1, k + 1, k - w, k + w];
        for (const v of vo) {
          if (v < 0 || v >= w * h || lab[v] >= 0 || sect[v] < 0) continue;
          const d = Math.abs(sect[v] - s0); if (Math.min(d, 8 - d) > 1) continue;
          lab[v] = id; pile.push(v);
        }
      }
      groupes.push({ id, n, pente: sp / n, dev: sd, plan: n * px * py, coef: spn > 0 ? sd / spn : 1 / Math.cos(sp / n), azx: sx / n, azy: sy / n });
    }
    const seuil = Math.max(6, nVal * 0.06);
    const pans = groupes.filter(g => g.n >= seuil).sort((a, b) => b.n - a.n).slice(0, 8);
    pans.forEach(g => { let a = Math.atan2(g.azx, g.azy) * R2D; if (a < 0) a += 360; g.az = a; });

    return {
      pente: med, penteQ1: q1, penteQ3: q3,
      devRaw: sDev, planRaw: sPlan, coef: sDev / Math.max(1e-6, sPlan),
      pans, nPixels: nVal, pas
    };
  }


  /* ---------- Lambert 93 inverse : ramène les résultats en lon/lat ---------- */
  function fromL93(x, y) {
    const dx = x - L93.Xs, dy = L93.Ys - y;
    const R = Math.hypot(dx, dy);
    const g = Math.atan2(dx, dy);
    const lon = L93.l0 + g / L93.n;
    const L = -Math.log(R / L93.C) / L93.n;
    const e = L93.e;
    let phi = 2 * Math.atan(Math.exp(L)) - Math.PI / 2;
    for (let i = 0; i < 8; i++) {
      const es = e * Math.sin(phi);
      phi = 2 * Math.atan(Math.pow((1 + es) / (1 - es), e / 2) * Math.exp(L)) - Math.PI / 2;
    }
    return [lon * R2D, phi * R2D];
  }

  /* ================================================================
     SEGMENTATION DU TOIT
     On lit la forme réelle du toit dans le relief au lieu de plaquer un
     modèle type. Chaque pan est un plan ajusté sur les points mesurés ;
     chaque arête est classée selon la géométrie des deux pans qui s'y
     rencontrent : faîtage, arêtier, noue, rive, égout.
     ================================================================ */
  /* ---------- ajustement d'un plan z = a·x + b·y + c ---------- */
  function ajusterPlan(pts) {
  if (pts.length < 4) return null;
  // Les coordonnées Lambert 93 valent des centaines de milliers de mètres.
  // Élevées au carré dans le système normal, elles font perdre toute précision
  // au calcul. On travaille donc en écart au centre du nuage.
  let mx = 0, my = 0, mz = 0;
  for (const p of pts) { mx += p.x; my += p.y; mz += p.z; }
  mx /= pts.length; my /= pts.length; mz /= pts.length;
  let n = 0, sx = 0, sy = 0, sz = 0, sxx = 0, sxy = 0, syy = 0, sxz = 0, syz = 0;
  for (const q of pts) {
    const p = { x: q.x - mx, y: q.y - my, z: q.z - mz };
    n++; sx += p.x; sy += p.y; sz += p.z;
    sxx += p.x * p.x; sxy += p.x * p.y; syy += p.y * p.y;
    sxz += p.x * p.z; syz += p.y * p.z;
  }
  // système normal 3x3, résolu par Cramer
  const A = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]];
  const B = [sxz, syz, sz];
  const det = m => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                 - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                 + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const d = det(A);
  if (Math.abs(d) < 1e-9) return null;
  const sub = k => {
    const M = A.map(r => r.slice());
    for (let i = 0; i < 3; i++) M[i][k] = B[i];
    return det(M) / d;
  };
  const a = sub(0), b = sub(1);
  const c = sub(2) + mz - a * mx - b * my;   // retour au repère d'origine
  const pente = Math.atan(Math.hypot(a, b));
  let az = Math.atan2(-a, -b) * R2D; if (az < 0) az += 360;   // sens de la descente
  return { a, b, c, pente, az, n };
}

  /* Décale un polygone vers l'extérieur : chaque côté glisse le long de sa
     normale, et les nouveaux sommets sont les intersections des côtés décalés.
     C'est un vrai offset, contrairement à un agrandissement depuis le centre
     qui déforme les formes allongées. */
  function decaler(poly, d) {
    const n = poly.length;
    if (n < 3) return poly;
    let A = 0;
    for (let i = 0; i < n; i++) { const q = poly[(i + 1) % n]; A += poly[i].x * q.y - q.x * poly[i].y; }
    const sens = A >= 0 ? 1 : -1;
    const cotes = [];
    for (let i = 0; i < n; i++) {
      const a = poly[i], b = poly[(i + 1) % n];
      const ux = b.x - a.x, uy = b.y - a.y, L = Math.hypot(ux, uy);
      if (L < 1e-9) { cotes.push(null); continue; }
      const nx = (uy / L) * sens, ny = (-ux / L) * sens;
      cotes.push({ px: a.x + nx * d, py: a.y + ny * d, ux: ux / L, uy: uy / L });
    }
    const out = [];
    for (let i = 0; i < n; i++) {
      const c1 = cotes[(i - 1 + n) % n], c2 = cotes[i];
      if (!c1 || !c2) { out.push(poly[i]); continue; }
      const det = c1.ux * (-c2.uy) - c1.uy * (-c2.ux);
      if (Math.abs(det) < 1e-6) { out.push({ x: c2.px, y: c2.py }); continue; }
      const rx = c2.px - c1.px, ry = c2.py - c1.py;
      const t = (rx * (-c2.uy) - ry * (-c2.ux)) / det;
      out.push({ x: c1.px + c1.ux * t, y: c1.py + c1.uy * t });
    }
    return out;
  }

  /* ---------- contour d'un masque binaire, en pixels ---------- */
  function contour(masque, w, h, id) {
  const at = (i, j) => (i < 0 || j < 0 || i >= w || j >= h) ? -1 : masque[j * w + i];
  // point de départ : premier pixel du groupe
  let sx = -1, sy = -1;
  for (let j = 0; j < h && sx < 0; j++)
    for (let i = 0; i < w; i++)
      if (at(i, j) === id) { sx = i; sy = j; break; }
  if (sx < 0) return null;

  // suivi de contour de Moore
  const dirs = [[1,0],[1,1],[0,1],[-1,1],[-1,0],[-1,-1],[0,-1],[1,-1]];
  const out = [];
  let cx = sx, cy = sy, dir = 6, garde = 0;
  const max = w * h * 4;
  do {
    out.push({ i: cx, j: cy });
    let trouve = false;
    for (let k = 0; k < 8; k++) {
      const d = (dir + 6 + k) % 8;
      const nx = cx + dirs[d][0], ny = cy + dirs[d][1];
      if (at(nx, ny) === id) { cx = nx; cy = ny; dir = d; trouve = true; break; }
    }
    if (!trouve) break;
    if (++garde > max) break;
  } while (!(cx === sx && cy === sy));
  return out.length >= 4 ? out : null;
}

/* ---------- simplification de Douglas-Peucker ---------- */
  function simplifier(pts, tol) {
  if (pts.length < 3) return pts;
  const dist = (p, a, b) => {
    const dx = b.x - a.x, dy = b.y - a.y, L2 = dx * dx + dy * dy;
    if (!L2) return Math.hypot(p.x - a.x, p.y - a.y);
    let t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / L2;
    t = Math.max(0, Math.min(1, t));
    return Math.hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
  };
  const rec = (deb, fin, garde) => {
    let dmax = 0, idx = -1;
    for (let i = deb + 1; i < fin; i++) {
      const d = dist(pts[i], pts[deb], pts[fin]);
      if (d > dmax) { dmax = d; idx = i; }
    }
    if (dmax > tol && idx > 0) { rec(deb, idx, garde); garde.push(idx); rec(idx, fin, garde); }
  };
  const garde = [0];
  rec(0, pts.length - 1, garde);
  garde.push(pts.length - 1);
  garde.sort((a, b) => a - b);
  const out = [];
  let prec = -1;
  for (const i of garde) { if (i !== prec) { out.push(pts[i]); prec = i; } }
  return out;
}

  function aire(p) {
  let s = 0;
  for (let i = 0, n = p.length; i < n; i++) { const q = p[(i + 1) % n]; s += p[i].x * q.y - q.x * p[i].y; }
  return Math.abs(s) / 2;
}

/* ================================================================
   SEGMENTATION
   ================================================================ */
  function segmenter(grille, ringL93, opts) {
  const { z: zBrut, w, h, bb } = grille;
  const px = (bb.x1 - bb.x0) / w, py = (bb.y1 - bb.y0) / h;
  const pas = (px + py) / 2;
  const X = i => bb.x0 + (i + 0.5) * px;
  const Y = j => bb.y1 - (j + 0.5) * py;

  /* Un MNS réel est bruité : tuiles, antennes, feuillage, bruit de mesure.
     Sur des données parfaites la segmentation marche telle quelle, sur du
     terrain elle se fragmente en dizaines de morceaux et ne trouve plus rien.
     On lisse donc par médiane 3×3 : elle efface le bruit ponctuel sans
     arrondir les arêtes, contrairement à une moyenne. */
  const z = new Float32Array(w * h);
  const buf = [];
  for (let j = 0; j < h; j++)
    for (let i = 0; i < w; i++) {
      const k = j * w + i;
      if (i === 0 || j === 0 || i === w - 1 || j === h - 1) { z[k] = zBrut[k]; continue; }
      buf.length = 0;
      for (let dj = -1; dj <= 1; dj++)
        for (let di = -1; di <= 1; di++) {
          const v = zBrut[(j + dj) * w + i + di];
          if (isFinite(v)) buf.push(v);
        }
      if (!buf.length) { z[k] = zBrut[k]; continue; }
      buf.sort((a, b) => a - b);
      z[k] = buf[buf.length >> 1];
    }

  /* --- masque de l'emprise, érodé pour écarter les bords toit/sol --- */
  const dedans = new Uint8Array(w * h);
  for (let j = 0; j < h; j++)
    for (let i = 0; i < w; i++)
      if (inPoly(X(i), Y(j), ringL93)) dedans[j * w + i] = 1;

  const er = Math.max(1, Math.round(0.7 / pas));
  const noyau = new Uint8Array(w * h);
  let nNoyau = 0;
  for (let j = er; j < h - er; j++)
    for (let i = er; i < w - er; i++) {
      if (!dedans[j * w + i]) continue;
      let plein = 1;
      for (let dj = -er; dj <= er && plein; dj++)
        for (let di = -er; di <= er; di++)
          if (!dedans[(j + dj) * w + i + di]) { plein = 0; break; }
      if (plein) { noyau[j * w + i] = 1; nNoyau++; }
    }
  const M = nNoyau >= 30 ? noyau : dedans;
  if (nNoyau < 30) { for (let k = 0; k < w * h; k++) if (dedans[k]) nNoyau++; }
  if (nNoyau < 20) return null;

  /* --- pente et azimut par pixel (gradient unilatéral : ne franchit pas les arêtes) --- */
  const pente = new Float32Array(w * h), az = new Float32Array(w * h);
  const val = new Uint8Array(w * h);
  let nVal = 0;
  for (let j = 1; j < h - 1; j++)
    for (let i = 1; i < w - 1; i++) {
      const k = j * w + i;
      if (!M[k]) continue;
      const zc = z[k];
      if (!isFinite(zc) || zc < -400 || zc > 4000) continue;
      const xa = (z[k + 1] - zc) / px, xb = (zc - z[k - 1]) / px;
      const ya = (zc - z[k + w]) / py, yb = (z[k - w] - zc) / py;
      const dzx = Math.abs(xa) > Math.abs(xb) ? xa : xb;
      const dzy = Math.abs(ya) > Math.abs(yb) ? ya : yb;
      if (!isFinite(dzx) || !isFinite(dzy)) continue;
      const p = Math.atan(Math.hypot(dzx, dzy));
      if (p > 75 * D2R) continue;
      pente[k] = p; val[k] = 1; nVal++;
      let a = Math.atan2(-dzx, -dzy) * R2D; if (a < 0) a += 360;
      az[k] = a;
    }
  if (nVal < 20) return null;

  /* --- regroupement par exposition, composantes connexes --- */
  const NS = 12;                                   // 12 secteurs de 30°, tolérants au bruit
  const sect = new Int16Array(w * h).fill(-1);
  for (let k = 0; k < w * h; k++)
    if (val[k] && pente[k] > 7 * D2R) sect[k] = Math.round(az[k] / (360 / NS)) % NS;

  const lab = new Int32Array(w * h).fill(-1);
  const grp = [];
  const pile = [];
  for (let k0 = 0; k0 < w * h; k0++) {
    if (sect[k0] < 0 || lab[k0] >= 0) continue;
    const id = grp.length, s0 = sect[k0];
    const pix = [];
    pile.length = 0; pile.push(k0); lab[k0] = id;
    while (pile.length) {
      const k = pile.pop();
      pix.push(k);
      const vo = [k - 1, k + 1, k - w, k + w];
      for (const v of vo) {
        if (v < 0 || v >= w * h || lab[v] >= 0 || sect[v] < 0) continue;
        const d = Math.abs(sect[v] - s0);
        if (Math.min(d, NS - d) > 1) continue;      // ±30° de tolérance
        // Un pan est une surface continue. Une marche franche entre deux points
        // voisins signale un autre bâtiment ou un autre corps de toiture :
        // sans ce test, deux maisons mitoyennes sont lues comme un seul toit.
        if (Math.abs(z[v] - z[k]) > 0.7) continue;
        lab[v] = id; pile.push(v);
      }
    }
    grp.push({ id, pix });
  }

  const seuil = Math.max(8, nVal * 0.030);
  let gardes = grp.filter(g => g.pix.length >= seuil).sort((a, b) => b.pix.length - a.pix.length).slice(0, 12);
  if (!gardes.length) return null;

  /* Le bruit fend parfois un même pan en deux morceaux presque identiques,
     de part et d'autre d'une limite de secteur. On les recolle : deux groupes
     adjacents dont les plans ont même orientation et même pente sont un
     seul pan. Sans ça, un quatre-pans est annoncé à six. */
  (function fusionner() {
    const plan = {};
    gardes.forEach((g, n) => {
      const pts = g.pix.map(k => ({ x: X(k % w), y: Y((k / w) | 0), z: z[k] }));
      plan[n] = ajusterPlan(pts);
    });
    const lab2 = new Int32Array(w * h).fill(-1);
    gardes.forEach((g, n) => g.pix.forEach(k => { lab2[k] = n; }));
    // adjacence
    const adj = {};
    for (let j = 1; j < h - 1; j++)
      for (let i = 1; i < w - 1; i++) {
        const A = lab2[j * w + i]; if (A < 0) continue;
        [[1, 0], [0, 1]].forEach(([di, dj]) => {
          const B = lab2[(j + dj) * w + i + di];
          if (B >= 0 && B !== A) { const c = A < B ? A + ':' + B : B + ':' + A; adj[c] = (adj[c] || 0) + 1; }
        });
      }
    const parent = gardes.map((_, i) => i);
    const rac = i => { while (parent[i] !== i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
    Object.keys(adj).forEach(c => {
      if (adj[c] < 3) return;
      const [a, b] = c.split(':').map(Number);
      const PA = plan[a], PB = plan[b];
      if (!PA || !PB) return;
      const dAz = Math.abs(((PA.az - PB.az + 540) % 360) - 180);
      const dPe = Math.abs(PA.pente - PB.pente) * R2D;
      // même orientation ne suffit pas : deux toits parallèles à des hauteurs
      // différentes restent deux toits
      const dH = Math.abs((PA.c + PA.a * 0 + PA.b * 0) - (PB.c + PB.a * 0 + PB.b * 0));
      if (dAz < 22 && dPe < 9 && dH < 1.2) { const ra = rac(a), rb = rac(b); if (ra !== rb) parent[rb] = ra; }
    });
    const groupes = {};
    gardes.forEach((g, n) => {
      const r = rac(n);
      (groupes[r] = groupes[r] || []).push(...g.pix);
    });
    gardes = Object.keys(groupes).map(r => ({ pix: groupes[r] }))
      .sort((a, b) => b.pix.length - a.pix.length).slice(0, 10);
  })();

  // ré-étiquetage : -1 pour tout ce qui n'est pas un pan retenu
  const pan = new Int32Array(w * h).fill(-1);
  gardes.forEach((g, n) => { g.n = n; g.pix.forEach(k => { pan[k] = n; }); });

  /* Le long d'une arête, les pixels ont une exposition intermédiaire et ne
     rejoignent aucun pan. Sans eux, deux pans voisins ne se touchent jamais
     et l'arête qui les sépare n'existe pas — c'est ce qui faisait disparaître
     arêtiers et noues. On les rattache au pan voisin dominant, de proche en
     proche, jusqu'à ce que les pans soient jointifs. */
  for (let tour = 0; tour < 200; tour++) {
    const ajout = [];
    for (let j = 1; j < h - 1; j++)
      for (let i = 1; i < w - 1; i++) {
        const k = j * w + i;
        // on couvre tout le bâti, y compris les zones rognées par l'érosion
        // et les parties trop plates : sinon des morceaux de toit n'appartiennent
        // à aucun pan et le dessin laisse des trous
        if (pan[k] >= 0 || (!val[k] && !dedans[k])) continue;
        const cnt = {};
        [k - 1, k + 1, k - w, k + w].forEach(v => {
          if (pan[v] >= 0) cnt[pan[v]] = (cnt[pan[v]] || 0) + 1;
        });
        let best = -1, nb = 0;
        for (const n in cnt) if (cnt[n] > nb) { nb = cnt[n]; best = +n; }
        if (best >= 0) ajout.push([k, best]);
      }
    if (!ajout.length) break;
    ajout.forEach(([k, n]) => { pan[k] = n; });
  }
  // les effectifs ont changé : on les recompte
  gardes.forEach(g => { g.pix = []; });
  for (let k = 0; k < w * h; k++) if (pan[k] >= 0) gardes[pan[k]].pix.push(k);

  /* ================================================================
     PARTITION DU TOIT
     Un toit est l'enveloppe supérieure d'un ensemble de plans. Une fois les
     plans détectés, on peut donc découper l'emprise entière : chaque point
     revient au plan qui décrit le mieux le relief mesuré à cet endroit.
     La partition est complète par construction — pas de trou, pas de
     recouvrement — et les arêtes sont les intersections des plans, donc
     exactes plutôt qu'approchées.
     ================================================================ */

  // 1. le plan de chaque groupe retenu
  const plans = gardes.map(g => {
    const pts = g.pix.map(k => ({ x: X(k % w), y: Y((k / w) | 0), z: z[k] }));
    return ajusterPlan(pts);
  });
  if (plans.some(p => !p)) {
    for (let i = 0; i < plans.length; i++) if (!plans[i]) plans[i] = { a: 0, b: 0, c: 0, pente: 0, az: 0 };
  }
  const zPlan = (p, x, y) => p.a * x + p.b * y + p.c;

  // 2. chaque cellule du bâti revient au plan le plus proche du relief mesuré
  const part = new Int32Array(w * h).fill(-1);
  for (let j = 0; j < h; j++)
    for (let i = 0; i < w; i++) {
      const k = j * w + i;
      if (!dedans[k]) continue;
      const zc = z[k];
      if (!isFinite(zc)) continue;
      const x = X(i), y = Y(j);
      let best = -1, d0 = 1e9;
      for (let n = 0; n < plans.length; n++) {
        const d = Math.abs(zc - zPlan(plans[n], x, y));
        if (d < d0) { d0 = d; best = n; }
      }
      part[k] = best;
    }

  // 3. lissage par vote majoritaire : efface les îlots d'un pixel sur les arêtes
  for (let tour = 0; tour < 3; tour++) {
    const copie = part.slice();
    for (let j = 1; j < h - 1; j++)
      for (let i = 1; i < w - 1; i++) {
        const k = j * w + i;
        if (copie[k] < 0) continue;
        const cnt = {};
        for (let dj = -1; dj <= 1; dj++)
          for (let di = -1; di <= 1; di++) {
            const v = copie[(j + dj) * w + i + di];
            if (v >= 0) cnt[v] = (cnt[v] || 0) + 1;
          }
        let bn = -1, nb = 0;
        for (const n in cnt) if (cnt[n] > nb) { nb = cnt[n]; bn = +n; }
        if (bn >= 0 && nb >= 5) part[k] = bn;
      }
  }

  /* Un même plan peut apparaître à plusieurs endroits séparés du bâti — deux
     constructions accolées, un versant coupé par une autre toiture. Les tracer
     d'un seul contour n'en dessine qu'un seul et fait disparaître le reste.
     On sépare donc chaque plan en morceaux d'un seul tenant : chacun devient
     un pan à part entière, avec le même plan mais son propre contour. */
  const morceaux = [];
  {
    const vu = new Int32Array(w * h).fill(-1);
    const pile = [];
    for (let k0 = 0; k0 < w * h; k0++) {
      if (part[k0] < 0 || vu[k0] >= 0) continue;
      const src = part[k0], id = morceaux.length;
      const pix = [];
      pile.length = 0; pile.push(k0); vu[k0] = id;
      while (pile.length) {
        const k = pile.pop();
        pix.push(k);
        const i = k % w, j = (k / w) | 0;
        const suite = v => vu[v] < 0 && part[v] === src && Math.abs(z[v] - z[k]) <= 0.7;
        if (i > 0) { const v = k - 1; if (suite(v)) { vu[v] = id; pile.push(v); } }
        if (i < w - 1) { const v = k + 1; if (suite(v)) { vu[v] = id; pile.push(v); } }
        if (j > 0) { const v = k - w; if (suite(v)) { vu[v] = id; pile.push(v); } }
        if (j < h - 1) { const v = k + w; if (suite(v)) { vu[v] = id; pile.push(v); } }
      }
      if (pix.length >= 12) morceaux.push({ plan: src, pix });
    }
    // on redessine la partition avec un identifiant par morceau
    part.fill(-1);
    morceaux.forEach((m, n) => m.pix.forEach(k => { part[k] = n; }));
  }
  if (!morceaux.length) return null;

  // 4. contours : jointifs, puisqu'ils viennent d'une partition
  const pans = morceaux.map((mo, n) => {
    const pl = plans[mo.plan];
    let npx = mo.pix.length, zmin = 1e9, zmax = -1e9, cx = 0, cy = 0;
    mo.pix.forEach(k => {
      const zz = z[k];
      if (zz < zmin) zmin = zz; if (zz > zmax) zmax = zz;
      cx += X(k % w); cy += Y((k / w) | 0);
    });
    cx /= npx; cy /= npx;
    const cont = contour(part, w, h, n);
    if (!cont) return null;
    let poly = simplifier(cont.map(c => ({ x: X(c.i), y: Y(c.j) })), Math.max(0.85, pas * 1.7));
    if (poly.length > 2 && Math.hypot(poly[0].x - poly[poly.length - 1].x, poly[0].y - poly[poly.length - 1].y) < 0.4) poly.pop();
    if (poly.length < 3) return null;
    poly = decaler(poly, pas / 2);
    let A = 0;
    for (let i = 0, m = poly.length; i < m; i++) { const q = poly[(i + 1) % m]; A += poly[i].x * q.y - q.x * poly[i].y; }
    if (Math.abs(A) / 2 < 4) return null;
    const plan = npx * px * py;
    const cos = Math.max(0.15, Math.cos(pl.pente));
    return {
      n, poly, plan, dev: plan / cos,
      pente: pl.pente * R2D, az: pl.az, a: pl.a, b: pl.b, c: pl.c,
      zmin, zmax, cx, cy, npx
    };
  }).filter(Boolean);

  if (!pans.length) return null;
  const parN = {};
  pans.forEach(p => { parN[p.n] = p; });

  /* 5. arêtes : les frontières de la partition, positionnées sur
     l'intersection analytique des deux plans qui s'y rencontrent */
  const cle = (a, b) => a < b ? a + ':' + b : b + ':' + a;
  const front = {}, libre = {};
  for (let j = 0; j < h - 1; j++)
    for (let i = 0; i < w - 1; i++) {
      const k = j * w + i, A = part[k];
      if (A < 0) continue;
      [[1, 0], [0, 1]].forEach(([di, dj]) => {
        const k2 = (j + dj) * w + (i + di), B = part[k2];
        if (B === A) return;
        const mx = (X(i) + X(i + di)) / 2, my = (Y(j) + Y(j + dj)) / 2;
        if (B >= 0) {
          const c = cle(A, B);
          (front[c] = front[c] || { A, B, pts: [] }).pts.push({ x: mx, y: my, z: (z[k] + z[k2]) / 2 });
        } else {
          (libre[A] = libre[A] || []).push({ x: mx, y: my, z: z[k] });
        }
      });
      if (i > 0 && part[k - 1] < 0) (libre[A] = libre[A] || []).push({ x: X(i) - px / 2, y: Y(j), z: z[k] });
      if (j > 0 && part[k - w] < 0) (libre[A] = libre[A] || []).push({ x: X(i), y: Y(j) + py / 2, z: z[k] });
    }

  function segmentDe(pts) {
    let cx = 0, cy = 0;
    pts.forEach(p => { cx += p.x / pts.length; cy += p.y / pts.length; });
    let sxx = 0, sxy = 0, syy = 0;
    pts.forEach(p => { const dx = p.x - cx, dy = p.y - cy; sxx += dx * dx; sxy += dx * dy; syy += dy * dy; });
    const th = 0.5 * Math.atan2(2 * sxy, sxx - syy);
    const ux = Math.cos(th), uy = Math.sin(th);
    let tmin = 1e9, tmax = -1e9, zmin = 1e9, zmax = -1e9;
    pts.forEach(p => {
      const t = (p.x - cx) * ux + (p.y - cy) * uy;
      if (t < tmin) tmin = t; if (t > tmax) tmax = t;
      if (p.z < zmin) zmin = p.z; if (p.z > zmax) zmax = p.z;
    });
    const Lh = tmax - tmin;
    return {
      a: { x: cx + ux * tmin, y: cy + uy * tmin },
      b: { x: cx + ux * tmax, y: cy + uy * tmax },
      L: Math.hypot(Lh, zmax - zmin), Lh, zmin, zmax, cx, cy, ux, uy
    };
  }

  const aretes = [];
  Object.keys(front).forEach(c => {
    const f = front[c];
    if (f.pts.length < Math.max(3, 1.0 / pas)) return;
    const A = parN[f.A], B = parN[f.B];
    if (!A || !B) return;
    let s = segmentDe(f.pts);
    if (s.Lh < 1.0) return;

    /* L'arête exacte est l'intersection des deux plans :
       (aA−aB)·x + (bA−bB)·y + (cA−cB) = 0.
       On y recale le segment mesuré, ce qui redresse le tracé et donne une
       longueur juste au lieu d'un ajustement sur des pixels bruités. */
    const da = A.a - B.a, db = A.b - B.b, dc = A.c - B.c;
    const nn = Math.hypot(da, db);
    if (nn > 1e-6) {
      const ecart = (da * s.cx + db * s.cy + dc) / nn;      // distance à la droite
      const cx2 = s.cx - (da / nn) * ecart, cy2 = s.cy - (db / nn) * ecart;
      const ux2 = -db / nn, uy2 = da / nn;                  // direction de l'arête
      let tmin = 1e9, tmax = -1e9;
      f.pts.forEach(p => {
        const t = (p.x - cx2) * ux2 + (p.y - cy2) * uy2;
        if (t < tmin) tmin = t; if (t > tmax) tmax = t;
      });
      const a2 = { x: cx2 + ux2 * tmin, y: cy2 + uy2 * tmin };
      const b2 = { x: cx2 + ux2 * tmax, y: cy2 + uy2 * tmax };
      const za = zPlan(A, a2.x, a2.y), zb = zPlan(A, b2.x, b2.y);
      s = { a: a2, b: b2, Lh: tmax - tmin, L: Math.hypot(tmax - tmin, za - zb),
            zmin: Math.min(za, zb), zmax: Math.max(za, zb), cx: cx2, cy: cy2 };
    }

    // crête ou creux : on regarde où vont les deux plans de part et d'autre
    const ux = s.b.x - s.a.x, uy = s.b.y - s.a.y;
    const un = Math.hypot(ux, uy) || 1;
    const nx = -uy / un, ny = ux / un, d = 1.5;
    const cote = P => (((P.cx - s.cx) * nx + (P.cy - s.cy) * ny) >= 0 ? 1 : -1);
    const zArete = (zPlan(A, s.cx, s.cy) + zPlan(B, s.cx, s.cy)) / 2;
    const sA = cote(A), sB = cote(B);
    const zA = zPlan(A, s.cx + nx * d * sA, s.cy + ny * d * sA);
    const zB = zPlan(B, s.cx + nx * d * sB, s.cy + ny * d * sB);
    const pentArete = (s.zmax - s.zmin) / Math.max(1, s.Lh);
    let type;
    if (zA < zArete - 0.12 && zB < zArete - 0.12) type = pentArete < 0.12 ? 'faitage' : 'aretier';
    else if (zA > zArete + 0.12 && zB > zArete + 0.12) type = 'noue';
    else type = pentArete < 0.12 ? 'faitage' : 'aretier';
    aretes.push({ type, a: s.a, b: s.b, L: s.L, Lh: s.Lh, pans: [f.A, f.B] });
  });

  // bords libres : égout en bas de pente, rive sur les côtés
  Object.keys(libre).forEach(nn => {
    const P = parN[nn];
    if (!P) return;
    const dx = Math.sin(P.az * D2R), dy = Math.cos(P.az * D2R);
    const bas = [], g1 = [], g2 = [];
    libre[nn].forEach(p => {
      const vx = p.x - P.cx, vy = p.y - P.cy, n = Math.hypot(vx, vy) || 1;
      const align = (dx * vx + dy * vy) / n;
      if (align > 0.5) bas.push(p);
      else if (align > -0.5) ((-dy * vx + dx * vy) > 0 ? g1 : g2).push(p);
    });
    if (bas.length >= Math.max(3, 1.0 / pas)) {
      const s = segmentDe(bas);
      if (s.Lh >= 1.0) aretes.push({ type: 'egout', a: s.a, b: s.b, L: s.L, Lh: s.Lh, pans: [+nn] });
    }
    [g1, g2].forEach(g => {
      if (g.length < Math.max(3, 1.0 / pas)) return;
      const s = segmentDe(g);
      if (s.Lh >= 1.0) aretes.push({ type: 'rive', a: s.a, b: s.b, L: s.L, Lh: s.Lh, pans: [+nn] });
    });
  });

  const som = t => aretes.filter(a => a.type === t).reduce((s, a) => s + a.L, 0);

  /* Les contours viennent d'une grille : ils sortent en escalier. Or les arêtes,
     elles, sont calculées comme intersections de plans, donc parfaitement
     droites. On recale les sommets des pans sur ces droites : le dessin cesse
     de zigzaguer et redevient un toit. */
  (function redresser() {
    const droites = aretes.map(a => {
      const ux = a.b.x - a.a.x, uy = a.b.y - a.a.y;
      const L = Math.hypot(ux, uy);
      if (L < 0.5) return null;
      return { x: a.a.x, y: a.a.y, ux: ux / L, uy: uy / L, L };
    }).filter(Boolean);
    if (!droites.length) return;
    const tol = Math.max(0.8, pas * 1.6);
    pans.forEach(p => {
      p.poly = p.poly.map(q => {
        let best = null, d0 = tol;
        for (const d of droites) {
          const t = (q.x - d.x) * d.ux + (q.y - d.y) * d.uy;
          if (t < -0.6 || t > d.L + 0.6) continue;        // hors du segment
          const px2 = d.x + d.ux * t, py2 = d.y + d.uy * t;
          const dist = Math.hypot(q.x - px2, q.y - py2);
          if (dist < d0) { d0 = dist; best = { x: px2, y: py2 }; }
        }
        return best || q;
      });
      // les sommets ramenés au même point n'apportent plus rien
      const net = [];
      p.poly.forEach(q => {
        const l = net[net.length - 1];
        if (!l || Math.hypot(l.x - q.x, l.y - q.y) > 0.25) net.push(q);
      });
      if (net.length >= 3) p.poly = net;
    });
  })();

  const planTot = pans.reduce((s, p) => s + p.plan, 0);
  const devTot = pans.reduce((s, p) => s + p.dev, 0);
  const pentes = pans.slice().sort((a, b) => a.pente - b.pente);
  return {
    pans, aretes,
    lineaires: {
      faitage: som('faitage'), aretiers: som('aretier'), noues: som('noue'),
      rives: som('rive'), egout: som('egout')
    },
    planTot, devTot,
    coef: devTot / Math.max(1e-6, planTot),
    pente: pans.reduce((s, p) => s + p.pente * p.plan, 0) / Math.max(1e-6, planTot),
    nPans: pans.length
  };
}


  /* ---------- pente de repli, lue dans les altitudes BD TOPO ---------- */
  function penteOf(props, W) {
    const zs = props.altitude_minimale_sol, h = props.hauteur, zt = props.altitude_maximale_toit;
    let deg = null, source = 'défaut';
    if (zs != null && h != null && zt != null) {
      const rise = zt - (zs + h);
      if (rise > 0.3 && W > 2) { deg = Math.atan(rise / (W / 2)) * R2D; source = 'estimé'; }
    }
    if (deg == null) { deg = 40; }
    deg = Math.max(12, Math.min(60, deg));
    return { deg, source, hEgout: h, zFaitage: zt };
  }

  /* ---------- métré d'un bâtiment ---------- */
  function metre(b, opts) {
    const debord = (opts && opts.debord != null ? opts.debord : 0.4);
    const forme = (opts && opts.forme) || b.forme || 'auto';
    const pts = b.pts;
    const Aemp = area(pts), P = perim(pts);
    const R = b.relief || null;
    const TOIT = (forme === 'auto' && b.penteForce == null) ? (b.toit || null) : null;

    /* ---- toit lu dans le relief : on utilise sa forme réelle ---- */
    if (TOIT && TOIT.pans.length >= 2 && TOIT.pans.every(p => p.polyL && p.polyL.length >= 3)) {
      const A = Aemp + P * debord + Math.PI * debord * debord;
      const kd = A / Math.max(1e-6, TOIT.planTot);        // débord de toit reporté
      const box = obb(pts);
      const pans = TOIT.pans.map((p, i) => {
        const e = expo(Math.sin(p.az * D2R), Math.cos(p.az * D2R));
        const sin = Math.max(0.05, Math.sin(p.pente * D2R));
        return {
          nom: 'Pan ' + e.nom, court: e.nom, expo: e.nom, az: e.az,
          plan: p.plan * kd, dev: p.dev * kd,
          rampant: (p.zmax - p.zmin) / sin,
          pente: Math.round(p.pente * 10) / 10,
          kind: 'pan', poly: p.polyL
        };
      }).sort((x, y) => y.dev - x.dev);

      const L = TOIT.lineaires;
      const fait = TOIT.aretes.filter(a => a.type === 'faitage').sort((x, y) => y.L - x.L)[0];
      const faitageLine = fait ? { a: fait.la, b: fait.lb }
        : { a: pans[0].poly[0], b: pans[0].poly[1] };
      const penteMoy = TOIT.pente;
      return {
        id: b.id, label: b.label, usage: (b.props && b.props.usage_1) || null,
        pts, poly: pts, box, type: 'relevé', complexe: TOIT.nPans > 4,
        fill: Aemp / Math.max(1, box.L * box.W),
        emprise: A, empriseNue: Aemp, dev: TOIT.devTot * kd,
        pente: Math.round(penteMoy * 10) / 10,
        pentePct: Math.tan(penteMoy * D2R) * 100, penteSource: 'LiDAR',
        hEgout: (b.props && b.props.hauteur) || null,
        faitageLine,
        aretes: TOIT.aretes,
        lineaires: {
          faitage: L.faitage, aretiers: L.aretiers, noues: L.noues,
          rives: L.rives, egout: L.egout
        },
        pans, rampant: pans[0] ? pans[0].rampant : 0, debord, nPans: TOIT.nPans
      };
    }

    /* ---- sinon : modèle simplifié, deux-pans ou croupe ---- */
    // l'axe du faîtage : donné par le relief quand il est lu, sinon par la boîte englobante
    let box = obb(pts);
    if (R && R.pans && R.pans.length >= 2) {
      const g = R.pans.slice(0, 2).sort((x, y) => y.n - x.n);
      const a0 = g[0].az, a1 = g[1].az, dd = Math.abs(((a0 - a1 + 540) % 360) - 180);
      if (dd < 55) {                                   // deux pans opposés : le faîtage leur est perpendiculaire
        const moy = a0 + (((a1 - a0 + 540) % 360) - 180) / 2;
        let ang = (90 - moy) * D2R + Math.PI / 2;
        ang = ((ang % Math.PI) + Math.PI) % Math.PI;
        const bx = obbSur(pts, ang);
        if (bx && bx.L >= bx.W * 0.9) box = bx;
      }
    }

    const fill = Aemp / Math.max(1, box.L * box.W);
    let type = forme;
    if (type === 'auto') {
      if (R && R.pans && R.pans.length >= 3) type = 'croupe';
      else if (R && R.pans && R.pans.length === 2) type = 'deux-pans';
      else type = (box.L / box.W < 1.35) ? 'croupe' : 'deux-pans';
    }

    const pente = b.penteForce != null
      ? { deg: b.penteForce, source: 'ajusté' }
      : (R ? { deg: R.pente, source: 'LiDAR' } : penteOf(b.props || {}, box.W));
    const rad = pente.deg * D2R, cos = Math.cos(rad), tan = Math.tan(rad);

    // emprise avec débord de toit
    const A = Aemp + P * debord + Math.PI * debord * debord;
    const L = box.L + 2 * debord, W = box.W + 2 * debord;
    const hl = L / 2, hw = W / 2;
    const rampant = hw / cos;
    // surface développée : coefficient mesuré sur le relief, sinon 1/cos(pente)
    const dev = R ? A * R.coef : A / cos;

    const u = { x: Math.cos(box.angle), y: Math.sin(box.angle) };
    const v = { x: -u.y, y: u.x };
    const T = (px, py) => ({ x: box.c.x + u.x * px + v.x * py, y: box.c.y + u.y * px + v.y * py });
    const scale = A / Math.max(1, L * W);   // ramène les pans à l'emprise réelle

    const pans = [];
    let faitage, aretiers = 0, rives = 0, noues = 0, egout;

    if (type === 'deux-pans') {
      faitage = L; egout = 2 * L; rives = 4 * rampant;
      [1, -1].forEach((sg, i) => {
        const e = expo(v.x * sg, v.y * sg);
        const gp = R && R.pans ? plusProche(R.pans, e.az) : null;
        pans.push({
          nom: 'Pan ' + e.nom, court: e.nom, expo: e.nom, az: e.az,
          plan: (L * hw) * scale, dev: (L * hw) * scale * (R ? R.coef : 1 / cos),
          rampant, pente: gp ? Math.round(gp.pente * R2D * 10) / 10 : pente.deg, kind: 'pan',
          poly: [T(-hl, 0), T(hl, 0), T(hl, hw * sg), T(-hl, hw * sg)]
        });
      });
      faitage = { a: T(-hl, 0), b: T(hl, 0) };
    } else {
      const rl = Math.max(0.5, L - W);
      egout = 2 * L + 2 * W; aretiers = 4 * hw * Math.sqrt(2 + tan * tan);
      const triPlan = (W * hw / 2) * scale;
      const longPlan = (A - 2 * triPlan) / 2;
      [1, -1].forEach(sg => {
        const e = expo(v.x * sg, v.y * sg);
        const gp = R && R.pans ? plusProche(R.pans, e.az) : null;
        pans.push({
          nom: 'Pan ' + e.nom, court: e.nom, expo: e.nom, az: e.az,
          plan: longPlan, dev: longPlan * (R ? R.coef : 1 / cos), rampant,
          pente: gp ? Math.round(gp.pente * R2D * 10) / 10 : pente.deg, kind: 'pan',
          poly: [T(-rl / 2, 0), T(rl / 2, 0), T(hl, hw * sg), T(-hl, hw * sg)]
        });
      });
      [1, -1].forEach(sg => {
        const e = expo(u.x * sg, u.y * sg);
        const gp = R && R.pans ? plusProche(R.pans, e.az) : null;
        pans.push({
          nom: 'Croupe ' + e.nom, court: 'Croupe ' + e.nom, expo: e.nom, az: e.az,
          plan: triPlan, dev: triPlan * (R ? R.coef : 1 / cos), rampant,
          pente: gp ? Math.round(gp.pente * R2D * 10) / 10 : pente.deg, kind: 'croupe',
          poly: [T(hl * sg, -hw), T(hl * sg, hw), T((rl / 2) * sg, 0)]
        });
      });
      faitage = { a: T(-rl / 2, 0), b: T(rl / 2, 0) };
    }

    const complexe = fill < 0.86 || pts.length > 6 || (R && R.pans && R.pans.length > 4);
    if (complexe) noues = 2 * hw * Math.sqrt(2 + tan * tan);

    return {
      id: b.id, label: b.label, usage: (b.props && b.props.usage_1) || null,
      pts, poly: pts, box, type, complexe, fill,
      emprise: A, empriseNue: Aemp, dev, pente: pente.deg,
      pentePct: Math.tan(pente.deg * D2R) * 100, penteSource: pente.source,
      hEgout: (b.props && b.props.hauteur) || null,
      faitageLine: faitage,
      lineaires: {
        faitage: type === 'deux-pans' ? L : Math.max(0.5, L - W),
        aretiers, noues, rives, egout
      },
      pans, rampant, debord
    };
  }

  /* ---------- métré mesuré pan par pan dans le nuage LiDAR (moteur EV3) ----------
     mes : mesure renvoyée par EVM.maquettes (surfaces, pans, débords).
     debord : null = débords mesurés sur le relevé ; sinon valeur imposée (m). */
  function metreLidar(b, mes, debord, maquette) {
    const pts = b.pts;
    const Aemp = area(pts);
    const box = obb(pts);
    const force = debord != null;
    const deb = force ? (mes.kDebord * debord + mes.kCoin * debord * debord) : mes.debordReel;
    const dev = mes.surfacePans + deb;
    const k = mes.surfacePans > 0 ? dev / mes.surfacePans : 1; // débords répartis au prorata des pans
    const pans = mes.pans.map(p => {
      const e = expo(Math.sin(p.az * D2R), Math.cos(p.az * D2R));
      return {
        nom: 'Pan ' + e.nom, court: e.nom, expo: e.nom, az: e.az,
        plan: p.sol * k, dev: p.reel * k, pente: Math.round(p.pente * 10) / 10,
        rampant: p.rampant || 0, kind: 'pan'
      };
    });
    // Deux pans de même orientation (décroché, ressaut) : on les distingue par leur hauteur
    const parNom = {};
    pans.forEach((p, i) => { (parNom[p.nom] = parNom[p.nom] || []).push(i); });
    Object.values(parNom).forEach(ix => {
      if (ix.length < 2) return;
      if (ix.length === 2) {
        const tri = ix.slice().sort((a, b) => (mes.pans[b].h || 0) - (mes.pans[a].h || 0));
        tri.forEach((i, r) => { const suf = r === 0 ? ' (haut)' : ' (bas)'; pans[i].nom += suf; pans[i].court += suf; });
      } else ix.forEach((i, r) => { if (r) { pans[i].nom += ' ' + (r + 1); pans[i].court += ' ' + (r + 1); } });
    });
    const devP = pans.reduce((s, p) => s + p.dev, 0) || 1;
    const pente = pans.reduce((s, p) => s + p.pente * p.dev, 0) / devP;
    const L = maquette && maquette.lineaires;
    return {
      id: b.id, label: b.label, usage: (b.props && b.props.usage_1) || null,
      pts, poly: pts, box, type: 'relevé', complexe: pans.length > 4,
      fill: Aemp / Math.max(1, box.L * box.W),
      emprise: Aemp + (force ? perim(pts) * debord + Math.PI * debord * debord : mes.debordSol),
      empriseNue: Aemp, dev,
      pente: Math.round(pente * 10) / 10, pentePct: Math.tan(pente * D2R) * 100,
      penteSource: 'LiDAR', mesureLidar: true,
      debordMesure: force ? null : mes.debordMoyen, debordForce: force ? debord : null,
      hEgout: mes.hEgout, hFaitage: mes.hFaitage, dateLidar: mes.date || null,
      faitageLine: { a: pts[0], b: pts[1] },
      lineaires: L ? { faitage: L.faitage, aretiers: L.arretier, noues: L.noue, rives: L.rive, egout: L.egout }
        : { faitage: 0, aretiers: 0, noues: 0, rives: 0, egout: 0 },
      pans, rampant: pans[0] ? pans[0].rampant : 0, debord: force ? debord : mes.debordMoyen, nPans: pans.length,
      alertes: mes.alertes || []
    };
  }

  function plusProche(list, azDeg) {
    let best = null, bd = 999;
    list.forEach(g => {
      if (g.az == null) return;
      const d = Math.abs(((g.az - azDeg + 540) % 360) - 180);
      if (d < bd) { bd = d; best = g; }
    });
    return bd < 70 ? best : null;
  }

  // boîte englobante forcée sur un angle donné
  function obbSur(p, a) {
    const c = Math.cos(-a), s = Math.sin(-a);
    let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
    for (const t of p) {
      const X = t.x * c - t.y * s, Y = t.x * s + t.y * c;
      if (X < x0) x0 = X; if (X > x1) x1 = X; if (Y < y0) y0 = Y; if (Y > y1) y1 = Y;
    }
    let w = x1 - x0, hh = y1 - y0, ang = a;
    const mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
    const cx = mx * Math.cos(a) - my * Math.sin(a), cy = mx * Math.sin(a) + my * Math.cos(a);
    if (hh > w) { ang += Math.PI / 2; const t = w; w = hh; hh = t; }
    ang = ((ang % Math.PI) + Math.PI) % Math.PI;
    return { angle: ang, L: w, W: hh, c: { x: cx, y: cy } };
  }

  function total(list) {
    const t = { dev: 0, emprise: 0, faitage: 0, aretiers: 0, noues: 0, rives: 0, egout: 0, pans: [], pente: 0, complexe: false };
    list.forEach(m => {
      t.dev += m.dev; t.emprise += m.emprise;
      t.faitage += m.lineaires.faitage; t.aretiers += m.lineaires.aretiers;
      t.noues += m.lineaires.noues; t.rives += m.lineaires.rives; t.egout += m.lineaires.egout;
      t.complexe = t.complexe || m.complexe;
      m.pans.forEach(p => t.pans.push(Object.assign({}, p, { bat: m.label })));
    });
    t.pente = list.length ? list.reduce((s, m) => s + m.pente * m.dev, 0) / Math.max(1, t.dev) : 0;
    t.pentePct = Math.tan(t.pente * D2R) * 100;
    t.source = list.length && list.every(m => m.penteSource === 'LiDAR') ? 'LiDAR' : (list[0] || {}).penteSource;
    return t;
  }

  /* ---------- réseau ---------- */
  async function adresses(q) {
    const r = await fetch('https://api-adresse.data.gouv.fr/search/?limit=6&autocomplete=1&q=' + encodeURIComponent(q));
    if (!r.ok) throw new Error('ban');
    const j = await r.json();
    return (j.features || []).map(f => ({
      label: f.properties.label, ville: f.properties.city, cp: f.properties.postcode,
      contexte: f.properties.context, type: f.properties.type,
      lon: f.geometry.coordinates[0], lat: f.geometry.coordinates[1]
    }));
  }
  async function inverse(lon, lat) {
    try {
      const r = await fetch('https://api-adresse.data.gouv.fr/reverse/?lon=' + lon + '&lat=' + lat);
      const j = await r.json();
      const f = (j.features || [])[0];
      return f ? { label: f.properties.label, ville: f.properties.city, lon, lat } : { label: lat.toFixed(5) + ', ' + lon.toFixed(5), lon, lat };
    } catch (e) { return { label: lat.toFixed(5) + ', ' + lon.toFixed(5), lon, lat }; }
  }

  /* ---------- relevé du relief pour les bâtiments trouvés ---------- */
  async function releve(bats, origin) {
    try {
      const marge = 3;
      let x0 = 1e12, y0 = 1e12, x1 = -1e12, y1 = -1e12;
      const l93 = [];
      bats.forEach(b => {
        const ring = b.ring.map(c => toL93(c[0], c[1]));
        l93.push(ring);
        ring.forEach(p => {
          if (p.x < x0) x0 = p.x; if (p.x > x1) x1 = p.x;
          if (p.y < y0) y0 = p.y; if (p.y > y1) y1 = p.y;
        });
      });
      if (!isFinite(x0)) return false;
      const bb = { x0: x0 - marge, y0: y0 - marge, x1: x1 + marge, y1: y1 + marge };
      if (bb.x1 - bb.x0 > 300 || bb.y1 - bb.y0 > 300) return false;

      const g = await lireMNS(origin.lon, origin.lat, bb);
      if (!g) return false;
      let n = 0;
      bats.forEach((b, i) => {
        const R = analyser(g, l93[i], 0);
        if (R) { b.relief = R; n++; }
        /* Découpage du toit en pans réels : mis de côté.
           À 50 cm de résolution, un toit de maison ne compte que quelques
           dizaines de points par versant — trop peu pour en tirer un découpage
           fiable. Le modèle géométrique ci-dessous, calé sur la pente et la
           surface mesurées, donne un résultat plus juste et plus lisible.
           Le code reste en place pour une reprise avec des données plus denses. */
        if (!SEGMENTATION) return;
        try {
          const T = segmenter(g, l93[i]);
          if (T && T.nPans >= 2) {
            // les résultats sont en Lambert 93, l'interface travaille en repère local
            T.pans.forEach(p => {
              p.polyL = local(p.poly.map(q => fromL93(q.x, q.y)), origin);
            });
            T.aretes.forEach(a => {
              const c = local([fromL93(a.a.x, a.a.y), fromL93(a.b.x, a.b.y)], origin);
              a.la = c[0]; a.lb = c[1];
            });
            b.toit = T;
          }
        } catch (e) { /* on garde le modèle simplifié */ }
      });
      return n > 0;
    } catch (e) { return false; }
  }

  /* ---------- parcelle cadastrale contenant le point d'adresse ----------
     Le géocodage tombe souvent sur la voie ou au milieu du terrain, pas sur
     la maison. Trier les bâtiments par distance à ce point désigne alors le
     voisin. La parcelle, elle, dit sans ambiguïté quel bâti appartient à
     l'adresse. */
  async function parcelle(lon, lat) {
    try {
      const d = 0.00012;
      const url = 'https://data.geopf.fr/wfs/ows?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature'
        + '&TYPENAMES=' + encodeURIComponent('CADASTRALPARCELS.PARCELLAIRE_EXPRESS:parcelle')
        + '&COUNT=6&SRSNAME=EPSG:4326&outputFormat=application/json'
        + '&BBOX=' + (lon - d) + ',' + (lat - d) + ',' + (lon + d) + ',' + (lat + d) + ',EPSG:4326';
      const r = await fetch(url);
      if (!r.ok) return null;
      const j = await r.json();
      const pt = { x: lon, y: lat };
      for (const f of (j.features || [])) {
        const g = f.geometry; if (!g) continue;
        const rings = g.type === 'MultiPolygon' ? g.coordinates.map(c => c[0]) : [g.coordinates[0]];
        for (const ring of rings) {
          const poly = ring.map(c => ({ x: c[0], y: c[1] }));
          if (inPoly(pt.x, pt.y, poly)) return poly;
        }
      }
      return null;
    } catch (e) { return null; }
  }

  async function batiments(lon, lat, m) {
    const d = (m || 45), dy = d / 110540, dx = d / (111320 * Math.cos(lat * D2R));
    const url = 'https://data.geopf.fr/wfs/ows?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature'
      + '&TYPENAMES=BDTOPO_V3:batiment&COUNT=25&SRSNAME=EPSG:4326&outputFormat=application/json'
      + '&BBOX=' + (lon - dx) + ',' + (lat - dy) + ',' + (lon + dx) + ',' + (lat + dy) + ',EPSG:4326';
    const [r, parc] = await Promise.all([fetch(url), parcelle(lon, lat)]);
    if (!r.ok) throw new Error('wfs');
    const j = await r.json();
    const o = { lon, lat };
    const out = [];
    (j.features || []).forEach(f => {
      const g = f.geometry; if (!g) return;
      const rings = g.type === 'MultiPolygon' ? g.coordinates.map(c => c[0]) : [g.coordinates[0]];
      rings.forEach((ring, k) => {
        const pts = dedupe(local(ring, o));
        if (pts.length < 3) return;
        const a = area(pts); if (a < 8) return;
        // trois indices, du plus fort au plus faible
        const polyR = ring.map(c => ({ x: c[0], y: c[1] }));
        const contient = inPoly(lon, lat, polyR) ? 1 : 0;   // le point d'adresse tombe dedans
        let sur = 0;
        if (parc) {
          let n = 0;
          ring.forEach(c => { if (inPoly(c[0], c[1], parc)) n++; });
          sur = n / ring.length;                              // part du bâti sur la parcelle
        }
        const c = centroid(pts);
        out.push({
          id: f.properties.cleabs + '-' + k, props: f.properties, pts, ring,
          aire: a, c, dist: Math.hypot(c.x, c.y), contient, surParcelle: sur
        });
      });
    });

    // Classement. Le point d'adresse à l'intérieur du bâti tranche tout : c'est
    // le signal le plus sûr, et c'est celui qui manquait. Vient ensuite la
    // parcelle, puis la taille, puis la proximité.
    const habitable = b => /résidentiel|habitation|indifférenci/i.test((b.props && (b.props.usage_1 || b.props.nature)) || '');
    out.forEach(b => {
      b.score = b.contient * 100000
        + b.surParcelle * 1000
        + Math.min(300, b.aire) * (habitable(b) ? 2.2 : 1)
        - b.dist * 4;
    });
    out.sort((a, b) => b.score - a.score);
    out.splice(8);
    out.forEach((b, i) => {
      b.label = i === 0 ? 'Bâtiment principal'
        : (b.aire < 45 ? 'Dépendance ' + i : (b.aire < 90 ? 'Garage ' + i : 'Bâtiment ' + (i + 1)));
    });

    // relief LiDAR : mesure réelle de la pente et des pans
    await releve(out, o);

    return { origin: o, batiments: out, parcelle: parc };
  }

  /* ---------- repli hors-ligne : le siège d'Everest, relevé réel ---------- */
  const REPLI = {
    adresse: { label: '4 Rue des Ducs de Normandie 14630 Frénouville', ville: 'Frénouville', lon: -0.259955, lat: 49.142018 },
    ring: [[-0.25933883, 49.14203304], [-0.2592539, 49.14199125], [-0.2593684, 49.14189276], [-0.25945196, 49.14193459], [-0.25933883, 49.14203304]],
    props: { cleabs: 'REPLI', usage_1: 'Résidentiel', hauteur: 8.8, altitude_minimale_sol: 23.5, altitude_maximale_toit: 33.9 }
  };
  function repli() {
    const o = { lon: REPLI.adresse.lon, lat: REPLI.adresse.lat };
    const pts = dedupe(local(REPLI.ring, o));
    return {
      origin: o, batiments: [{
        id: 'REPLI-0', props: REPLI.props, pts, ring: REPLI.ring,
        aire: area(pts), c: centroid(pts), dist: 0, label: 'Bâtiment principal'
      }]
    };
  }


  /* ================================================================
     CARTE : lisibilité au zoom, fluidité, et règle de mesure
     ================================================================ */
  (function () {
    if (typeof window === 'undefined' || !window.L || window.L.__emPatch) return;
    window.L.__emPatch = 1;
    const L = window.L;
    let MAP = null;

    /* --- 1. tuiles : l'ortho IGN s'arrête vers le niveau 19-20.
       Au-delà, Leaflet réclame des tuiles inexistantes et le fond passe au noir.
       On plafonne le niveau demandé et on laisse Leaflet agrandir la dernière
       tuile disponible : flou, mais on continue de voir le toit. --- */
    const tl = L.tileLayer;
    window.L.tileLayer = function (url, opts) {
      opts = opts || {};
      if (/geopf\.fr/i.test(url || '')) {
        opts.maxNativeZoom = 20;
        opts.maxZoom = Math.max(opts.maxZoom || 21, 22);
        opts.keepBuffer = 6;
        opts.updateWhenZooming = false;
        opts.updateWhenIdle = false;
      }
      const layer = tl(url, opts);
      let ko = 0;
      layer.on('tileerror', function () {
        ko++;
        if (ko > 3 && layer.options.maxNativeZoom > 18) {
          layer.options.maxNativeZoom--;      // la zone ne monte pas si haut
          ko = 0;
          layer.redraw();
        }
      });
      layer.on('tileload', function () { ko = 0; });
      return layer;
    };

    /* --- 2. zoom fluide : le suivi des tracés relançait un rendu complet
       à chaque image. On le cale sur le rafraîchissement de l'écran. --- */
    const mp = L.map;
    window.L.map = function (el, opts) {
      opts = opts || {};
      opts.zoomSnap = 0;                     // zoom continu, sans paliers
      opts.zoomDelta = 0.4;
      opts.fadeAnimation = true;        // garde l'ancienne tuile pendant le chargement
      opts.wheelDebounceTime = 30;
      opts.wheelPxPerZoomLevel = 120;
      opts.zoomAnimation = true;
      opts.maxZoom = Math.max(opts.maxZoom || 21, 22);
      opts.inertia = true;
      const m = mp(el, opts);
      MAP = m;
      setTimeout(() => lisser(m), 60);
      setTimeout(() => regleInit(m), 400);
      return m;
    };

    function lisser(m) {
      // Le calque des tracés est redessiné à chaque image quand la carte bouge.
      // Pendant un zoom c'est inutile et coûteux : on le masque, on le recalcule
      // une fois à l'arrêt.
      let bloque = false, calque = null;
      const trouver = () => calque || (calque = m.getContainer().parentNode &&
        m.getContainer().parentNode.querySelector('svg[data-em-overlay]'));
      const masquer = () => {
        bloque = true;
        const c = trouver();
        if (c) { c.style.transition = 'opacity .08s'; c.style.opacity = '0'; }
      };
      const rendre = () => {
        bloque = false;
        (m.__emRedraw || []).forEach(f => { try { f(); } catch (e) {} });
        const c = trouver();
        if (c) requestAnimationFrame(() => { c.style.opacity = '1'; });
      };
      m.on('zoomstart', masquer);
      m.on('zoomend', rendre);
      m.__emRedraw = [];
      m.__emMasquer = masquer;
      m.__emRendre = rendre;
      ['move', 'zoom'].forEach(ev => {
        const l = (m._events && m._events[ev]) || [];
        l.forEach(o => {
          if (!o.fn || o.fn.__lisse) return;
          const brut = o.fn, ctx = o.ctx || m;
          m.__emRedraw.push(() => brut.call(ctx));
          let attente = 0;
          const doux = function () {
            if (bloque || attente) return;
            attente = requestAnimationFrame(() => { attente = 0; brut.call(ctx); });
          };
          doux.__lisse = 1;
          o.fn = doux;
        });
      });
      zoomFluide(m);
      zoomBtns(m);
      appuiLong(m);
    }

    /* ================================================================
       ZOOM À LA MOLETTE
       Leaflet possède déjà le bon mécanisme : celui du pincement tactile.
       Pendant le geste, il déplace et met à l'échelle les calques existants
       sans recharger la moindre tuile — l'image reste donc à l'écran en
       permanence — puis fixe le niveau réel à l'arrêt. On l'utilise pour la
       molette, au lieu de déclencher une animation par cran, ce qui obligeait
       à recharger les tuiles des dizaines de fois par seconde.
       ================================================================ */
    function zoomFluide(m) {
      const c = m.getContainer();
      if (!c || c.__emWheel) return;
      c.__emWheel = 1;
      try { m.scrollWheelZoom.disable(); } catch (e) {}
      const L = window.L;

      let actif = false, zRef = 0, cRef = null, z = 0, pt = null, raf = 0, fin = 0;

      // centre à donner pour que le point sous le curseur ne bouge pas
      function centreAncre() {
        const k = m.getZoomScale(z, zRef);
        const d = pt.subtract(m.getSize().divideBy(2)).multiplyBy(1 - 1 / k);
        return m.unproject(m.project(cRef, zRef).add(d), zRef);
      }

      function peindre() {
        raf = 0;
        try { m._move(centreAncre(), z, { pinch: true, round: false }); }
        catch (e) { m.setZoomAround(pt, z, { animate: false }); }
      }

      function terminer() {
        actif = false;
        try {
          m._moveEnd(true);
          m.setView(centreAncre(), m._limitZoom(z), { animate: false });
        } catch (e) {}
        if (m.__emRendre) m.__emRendre();
      }

      c.addEventListener('wheel', function (e) {
        e.preventDefault();
        let d = e.deltaY;
        if (e.deltaMode === 1) d *= 18;
        else if (e.deltaMode === 2) d *= 120;

        if (!actif) {
          actif = true;
          zRef = m.getZoom(); z = zRef; cRef = m.getCenter();
          try { m._moveStart(true, false); } catch (err) {}
          if (m.__emMasquer) m.__emMasquer();
        }
        pt = m.mouseEventToContainerPoint(e);
        // le pincement du trackpad arrive avec ctrlKey : geste plus franc
        z += -d * (e.ctrlKey ? 0.013 : 0.0035);
        z = Math.max(m.getMinZoom(), Math.min(m.getMaxZoom(), z));

        if (!raf) raf = requestAnimationFrame(peindre);
        clearTimeout(fin);
        fin = setTimeout(terminer, 150);
      }, { passive: false });
    }

    /* --- appui long : relever la maison qu'on a sous le doigt ---
       Leaflet ne déclenche 'contextmenu' au toucher que sur certains
       navigateurs. On détecte l'appui long nous-mêmes et on émet un
       événement que l'interface écoute. --- */
    function appuiLong(m) {
      const c = m.getContainer();
      if (!c || c.__emLong) return;
      c.__emLong = 1;
      let t = 0, dep = null, bouge = false;

      c.addEventListener('touchstart', function (e) {
        if (e.touches.length !== 1) { clearTimeout(t); dep = null; return; }
        const p = e.touches[0];
        dep = { clientX: p.clientX, clientY: p.clientY };
        bouge = false;
        clearTimeout(t);
        t = setTimeout(function () {
          if (bouge || !dep) return;
          try {
            m.fire('emlongpress', { latlng: m.mouseEventToLatLng(dep) });
            if (navigator.vibrate) navigator.vibrate(35);
          } catch (err) {}
        }, 520);
      }, { passive: true });

      c.addEventListener('touchmove', function (e) {
        if (!dep || !e.touches.length) return;
        const p = e.touches[0];
        if (Math.hypot(p.clientX - dep.clientX, p.clientY - dep.clientY) > 12) {
          bouge = true; clearTimeout(t);
        }
      }, { passive: true });

      ['touchend', 'touchcancel'].forEach(function (ev) {
        c.addEventListener(ev, function () { clearTimeout(t); dep = null; }, { passive: true });
      });
    }

    /* --- appui long : relever la maison qu'on a sous le doigt ---
       Leaflet ne déclenche 'contextmenu' au toucher que sur certains
       navigateurs. On détecte l'appui long nous-mêmes et on émet un
       événement que l'interface écoute. --- */
    function appuiLong(m) {
      const c = m.getContainer();
      if (!c || c.__emLong) return;
      c.__emLong = 1;
      let t = 0, dep = null, bouge = false;

      c.addEventListener('touchstart', function (e) {
        if (e.touches.length !== 1) { clearTimeout(t); dep = null; return; }
        const p = e.touches[0];
        dep = { clientX: p.clientX, clientY: p.clientY };
        bouge = false;
        clearTimeout(t);
        t = setTimeout(function () {
          if (bouge || !dep) return;
          try {
            m.fire('emlongpress', { latlng: m.mouseEventToLatLng(dep) });
            if (navigator.vibrate) navigator.vibrate(35);
          } catch (err) {}
        }, 520);
      }, { passive: true });

      c.addEventListener('touchmove', function (e) {
        if (!dep || !e.touches.length) return;
        const p = e.touches[0];
        if (Math.hypot(p.clientX - dep.clientX, p.clientY - dep.clientY) > 12) {
          bouge = true; clearTimeout(t);
        }
      }, { passive: true });

      ['touchend', 'touchcancel'].forEach(function (ev) {
        c.addEventListener(ev, function () { clearTimeout(t); dep = null; }, { passive: true });
      });
    }



    /* --- boutons + / − : le pincement du trackpad ne suffit pas --- */
    function zoomBtns(m) {
      const c = m.getContainer();
      if (!c || c.querySelector('.em-zoom')) return;
      const wrap = document.createElement('div');
      wrap.className = 'em-zoom';
      css(wrap, {
        position: 'absolute', right: '12px', bottom: '58px', zIndex: 1200,
        display: 'flex', flexDirection: 'column', gap: '10px'
      });
      [['+', 1], ['\u2212', -1]].forEach(([txt, sens]) => {
        const b = document.createElement('button');
        b.textContent = txt;
        b.type = 'button';
        b.setAttribute('aria-label', sens > 0 ? 'Zoomer' : 'Dézoomer');
        css(b, {
          width: '58px', height: '58px', border: '3px solid ' + RB, borderRadius: '10px',
          background: '#FFFFFF', color: RB, font: '700 32px/1 Barlow, sans-serif',
          cursor: 'pointer', boxShadow: '0 3px 12px rgba(0,0,0,.35)',
          touchAction: 'manipulation', display: 'flex', alignItems: 'center',
          justifyContent: 'center', padding: '0', userSelect: 'none'
        });
        /* On vise le niveau entier suivant : les tuiles y sont nettes et ne se
           chargent qu'une fois, au lieu d'un rechargement par demi-niveau. */
        const pas = () => {
          const z = m.getZoom();
          const cible = sens > 0 ? Math.floor(z + 1e-6) + 1 : Math.ceil(z - 1e-6) - 1;
          m.setZoom(Math.max(m.getMinZoom(), Math.min(m.getMaxZoom(), cible)), { animate: true });
        };
        let rep = null;
        b.addEventListener('pointerdown', e => {
          e.preventDefault(); e.stopPropagation();
          pas();                                        // effet immédiat
          rep = setTimeout(function boucle() { pas(); rep = setTimeout(boucle, 320); }, 500);
        });
        const stop = e => { if (e) e.stopPropagation(); clearTimeout(rep); rep = null; };
        ['pointerup', 'pointerleave', 'pointercancel'].forEach(ev => b.addEventListener(ev, stop));
        b.addEventListener('click', e => { e.preventDefault(); e.stopPropagation(); });
        b.addEventListener('dblclick', e => { e.preventDefault(); e.stopPropagation(); });
        wrap.appendChild(b);
      });
      c.appendChild(wrap);
    }

    /* ================================================================
       RÈGLE : mesurer à la main sur la photo
       ================================================================ */
    const RC = '#A02D05', RB = '#14181B';
    let actif = false, pts = [], svg = null, box = null, btn = null, panel = null;

    function regleInit(m) {
      const c = m.getContainer();
      if (!c || c.querySelector('.em-regle-btn')) return;

      btn = document.createElement('button');
      btn.className = 'em-regle-btn';
      btn.setAttribute('aria-label', 'Règle de mesure');
      btn.innerHTML = '<span style="font-size:20px;line-height:1">&#128207;</span><span>RÈGLE</span>';
      css(btn, {
        position: 'absolute', left: '12px', bottom: '58px', zIndex: 1200,
        display: 'flex', alignItems: 'center', gap: '8px',
        minHeight: '56px', padding: '0 20px', border: '3px solid ' + RB,
        borderRadius: '10px', background: '#FFFFFF', color: RB,
        font: '700 17px/1 "Barlow Condensed", Barlow, sans-serif',
        letterSpacing: '.06em', cursor: 'pointer',
        boxShadow: '0 3px 10px rgba(0,0,0,.3)', touchAction: 'manipulation'
      });
      btn.onclick = e => { e.stopPropagation(); basculer(m); };
      c.appendChild(btn);

      panel = document.createElement('div');
      css(panel, {
        position: 'absolute', left: '12px', bottom: '124px', zIndex: 1200,
        display: 'none', padding: '12px 18px', borderRadius: '10px',
        background: RB, color: '#FFFFFF', border: '3px solid #FFFFFF',
        font: '700 15px/1.35 Barlow, sans-serif', boxShadow: '0 3px 10px rgba(0,0,0,.35)',
        maxWidth: 'calc(100% - 24px)'
      });
      c.appendChild(panel);

      svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
      css(svg, { position: 'absolute', inset: '0', width: '100%', height: '100%', zIndex: 850, pointerEvents: 'none', display: 'none' });
      c.appendChild(svg);

      m.on('move zoom', () => { if (actif) tracer(m); });

      // Pendant la mesure, la surface du relevé et ses poignées cachent le toit : on les masque.
      if (!document.getElementById('em-regle-css')) {
        const st = document.createElement('style');
        st.id = 'em-regle-css';
        st.textContent = 'body.em-regle-on [data-em-overlay]{display:none!important}';
        document.head.appendChild(st);
      }
      // Arrêt de la règle depuis l'appli (nouvelle adresse, retour carte) : plus de points orphelins.
      window.EMRegle = { stop: () => { if (actif) basculer(m); } };
    }

    function basculer(m) {
      actif = !actif;
      if (actif) {
        pts = [];
        svg.style.display = 'block';
        panel.style.display = 'block';
        css(btn, { background: RC, color: '#FFFFFF', borderColor: RC });
        m.getContainer().style.cursor = 'crosshair';
        document.body.classList.add('em-regle-on');
        m.on('click', poser);
        maj();
      } else {
        svg.style.display = 'none';
        panel.style.display = 'none';
        css(btn, { background: '#FFFFFF', color: RB, borderColor: RB });
        m.getContainer().style.cursor = '';
        document.body.classList.remove('em-regle-on');
        m.off('click', poser);
        pts = [];
      }
      tracer(m);
    }

    function poser(e) {
      pts.push(e.latlng);
      tracer(MAP); maj();
    }

    function longueur() {
      let d = 0;
      for (let i = 1; i < pts.length; i++) d += pts[i - 1].distanceTo(pts[i]);
      return d;
    }

    function maj() {
      if (!panel) return;
      const d = longueur();
      const n = pts.length;
      if (n === 0) panel.innerHTML = 'Touche un premier point sur le toit';
      else if (n === 1) {
        panel.innerHTML = 'Touche le point suivant'
          + '<div style="margin-top:8px"><span data-em-clear style="text-decoration:underline;cursor:pointer">Effacer</span></div>';
        const c1 = panel.querySelector('[data-em-clear]');
        if (c1) c1.onclick = ev => { ev.stopPropagation(); pts = []; tracer(MAP); maj(); };
      }
      else {
        const seg = pts[n - 2].distanceTo(pts[n - 1]);
        panel.innerHTML =
          '<div style="font:800 30px/1 \'Barlow Condensed\',Barlow,sans-serif">' + d.toFixed(2).replace('.', ',') + ' m</div>'
          + '<div style="opacity:.8;margin-top:4px">dernier segment ' + seg.toFixed(2).replace('.', ',') + ' m · ' + (n - 1) + ' segment' + (n > 2 ? 's' : '') + '</div>'
          + '<div style="margin-top:8px"><span data-em-undo style="text-decoration:underline;cursor:pointer">Annuler le point</span>'
          + ' &nbsp;·&nbsp; <span data-em-clear style="text-decoration:underline;cursor:pointer">Effacer</span></div>';
        const u = panel.querySelector('[data-em-undo]'), c = panel.querySelector('[data-em-clear]');
        if (u) u.onclick = ev => { ev.stopPropagation(); pts.pop(); tracer(MAP); maj(); };
        if (c) c.onclick = ev => { ev.stopPropagation(); pts = []; tracer(MAP); maj(); };
      }
    }

    function tracer(m) {
      if (!svg || !m) return;
      while (svg.firstChild) svg.removeChild(svg.firstChild);
      if (!actif || !pts.length) return;
      const P = pts.map(ll => m.latLngToContainerPoint(ll));
      const el = (t, a) => { const n = document.createElementNS('http://www.w3.org/2000/svg', t); for (const k in a) n.setAttribute(k, a[k]); return n; };
      for (let i = 1; i < P.length; i++) {
        svg.appendChild(el('line', { x1: P[i - 1].x, y1: P[i - 1].y, x2: P[i].x, y2: P[i].y, stroke: '#FFFFFF', 'stroke-width': 7, 'stroke-linecap': 'round' }));
        svg.appendChild(el('line', { x1: P[i - 1].x, y1: P[i - 1].y, x2: P[i].x, y2: P[i].y, stroke: RC, 'stroke-width': 3.5, 'stroke-linecap': 'round' }));
        const d = pts[i - 1].distanceTo(pts[i]);
        const mx = (P[i - 1].x + P[i].x) / 2, my = (P[i - 1].y + P[i].y) / 2;
        const t = d.toFixed(2).replace('.', ',') + ' m';
        const w = t.length * 10 + 16;
        svg.appendChild(el('rect', { x: mx - w / 2, y: my - 15, width: w, height: 30, rx: 6, fill: RB, stroke: '#FFFFFF', 'stroke-width': 2.5 }));
        const tx = el('text', { x: mx, y: my + 7, 'text-anchor': 'middle', fill: '#FFFFFF', 'font-size': 18, 'font-weight': 700, 'font-family': 'Barlow Condensed, Barlow, sans-serif' });
        tx.textContent = t;
        svg.appendChild(tx);
      }
      P.forEach(p => {
        svg.appendChild(el('circle', { cx: p.x, cy: p.y, r: 9, fill: '#FFFFFF' }));
        svg.appendChild(el('circle', { cx: p.x, cy: p.y, r: 5, fill: RC }));
      });
    }

    function css(n, o) { for (const k in o) n.style[k] = o[k]; }
  })();

  /* Prix du gazole du jour, relevé sur les stations autour du point de départ.
     Source : système d'information « Prix des carburants » (ministère de
     l'Économie), actualisé toutes les dix minutes. On prend la médiane des
     stations à moins de 20 km, plus robuste qu'une moyenne face aux
     autoroutes et aux prix aberrants. */
  async function prixGazole(lon, lat) {
    const u = 'https://data.economie.gouv.fr/api/explore/v2.1/catalog/datasets/'
      + 'prix-des-carburants-en-france-flux-instantane-v2/records'
      + '?select=gazole_prix&limit=80'
      + '&where=' + encodeURIComponent("gazole_prix IS NOT NULL and within_distance(geom, geom'POINT("
        + lon + " " + lat + ")', 20km)");
    const r = await fetch(u);
    if (!r.ok) throw new Error('carburant');
    const j = await r.json();
    const p = (j.results || []).map(x => Number(x.gazole_prix)).filter(v => v > 0.5 && v < 4).sort((a, b) => a - b);
    if (!p.length) throw new Error('carburant');
    return { prix: p[p.length >> 1], stations: p.length };
  }

  /* Barème kilométrique des voitures, en vigueur en 2026 (reconduit sans
     revalorisation depuis 2023). Chaque tranche a son propre coefficient ;
     le forfait des tranches intermédiaires est annuel, il ne s'applique pas
     à un trajet isolé. Pour un déplacement, c'est donc le coefficient de la
     tranche où se situe le kilométrage annuel qui s'applique. */
  const BAREME = {
    3: [0.529, 0.316, 0.370],
    4: [0.606, 0.340, 0.407],
    5: [0.636, 0.357, 0.427],
    6: [0.665, 0.374, 0.447],
    7: [0.697, 0.394, 0.470]
  };
  function tauxKm(cv, kmAn, electrique) {
    const c = BAREME[Math.max(3, Math.min(7, Math.round(cv || 5)))] || BAREME[5];
    const t = (kmAn <= 5000) ? c[0] : (kmAn <= 20000 ? c[1] : c[2]);
    return electrique ? t * 1.2 : t;
  }

  /* ================================================================
     DÉPLACEMENT
     Distance routière réelle par le service d'itinéraire de la Géoplateforme
     (réseau BD TOPO), puis coût du trajet aller-retour.
     ================================================================ */
  async function itineraire(dep, arr) {
    const u = 'https://data.geopf.fr/navigation/itineraire?resource=bdtopo-osrm'
      + '&start=' + dep.lon + ',' + dep.lat
      + '&end=' + arr.lon + ',' + arr.lat
      + '&profile=car&optimization=fastest&getSteps=false&getBbox=false'
      + '&distanceUnit=kilometer&timeUnit=minute&crs=EPSG:4326';
    const r = await fetch(u);
    if (!r.ok) throw new Error('itineraire');
    const j = await r.json();
    const km = Number(j.distance), min = Number(j.duration);
    if (!isFinite(km)) throw new Error('itineraire');
    return { km, min: isFinite(min) ? min : null };
  }

  const DEP_DEF = { conso: 8.5, prix: 1.75, cv: 5, kmAn: 15000, elec: false };
  function cout(km, r) {
    const g = Object.assign({}, DEP_DEF, r || {});
    const ar = km * 2;
    const taux = tauxKm(g.cv, g.kmAn, g.elec);
    return {
      km: km, kmAR: ar,
      litres: ar * g.conso / 100,
      carburant: ar * g.conso / 100 * g.prix,
      taux: taux,
      indemnite: ar * taux,
      reglages: g
    };
  }

  /* ---------- formats ---------- */
  const nf = (n, d) => (isFinite(n) ? n : 0).toLocaleString('fr-FR', { minimumFractionDigits: d, maximumFractionDigits: d });
  return {
    local, unlocal, area, perim, centroid, obb, metre, total, adresses, inverse, batiments, repli,
    replAdresse: REPLI.adresse, nf, expo, releve, toL93, lireMNS, analyser, inPoly, itineraire, cout, DEP_DEF, prixGazole, tauxKm, metreLidar
  };
})();
