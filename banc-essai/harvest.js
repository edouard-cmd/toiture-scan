// Banc de test Everest — collecte des données IGN dans le navigateur (3d.html fournit EV3, proj4, createLazPerf).
window.H = window.H || {};
(() => {
  const GEOPF = 'https://data.geopf.fr';
  const LAZ_BASE = 'https://cdn.jsdelivr.net/npm/laz-perf@0.0.7/lib/web/';
  proj4.defs('EPSG:2154', '+proj=lcc +lat_0=46.5 +lon_0=3 +lat_1=49 +lat_2=44 +x_0=700000 +y_0=6600000 +ellps=GRS80 +towgs84=0,0,0,0,0,0,0 +units=m +no_defs');
  H.toL93 = (lon, lat) => proj4('EPSG:4326', 'EPSG:2154', [lon, lat]);
  H.areas = H.areas || {};
  const getJSON = async (u) => { for (let k = 0; k < 4; k++) { const r = await fetch(u); if (r.ok) return r.json(); if (r.status === 429) { await new Promise((s) => setTimeout(s, 15000)); continue; } throw new Error(r.status + ' ' + u); } throw new Error('429'); };
  const bbox = (b) => `${b.minX},${b.minY},${b.maxX},${b.maxY},EPSG:2154`;
  H.geocode = async (q) => {
    const j = await getJSON(`${GEOPF}/geocodage/search?q=${encodeURIComponent(q)}&index=address&limit=1`);
    const f = j.features[0]; const [lon, lat] = f.geometry.coordinates; return { lon, lat, label: f.properties.label };
  };
  H.bats = async (b) => {
    const p = new URLSearchParams({ SERVICE: 'WFS', VERSION: '2.0.0', REQUEST: 'GetFeature', TYPENAMES: 'BDTOPO_V3:batiment', SRSNAME: 'EPSG:2154', OUTPUTFORMAT: 'application/json', COUNT: '1000', BBOX: bbox(b) });
    const j = await getJSON(`${GEOPF}/wfs/ows?${p}`);
    return (j.features || []).filter((f) => f.geometry);
  };
  H.tiles = async (b) => {
    const p = new URLSearchParams({ SERVICE: 'WFS', VERSION: '2.0.0', REQUEST: 'GetFeature', TYPENAMES: 'IGNF_LIDAR-HD_METADONNEE:metadata', SRSNAME: 'EPSG:2154', OUTPUTFORMAT: 'application/json', COUNT: '8', BBOX: bbox(b) });
    const j = await getJSON(`${GEOPF}/wfs/ows?${p}`);
    return (j.features || []).map((f) => { const pr = f.properties || {}; return { url: pr.url || pr.url_npl, mns: pr.url_mns, props: pr }; }).filter((t) => t.url);
  };
  const fetchRange = async (url, s, e) => {
    for (let k = 0; k < 4; k++) {
      const r = await fetch(url, { headers: { Range: `bytes=${s}-${e}` } });
      if (r.status === 206) return new Uint8Array(await r.arrayBuffer());
      if (r.status === 429) { await new Promise((z) => setTimeout(z, 15000)); continue; }
      throw new Error('range ' + r.status);
    }
    throw new Error('429');
  };
  H.loadBox = async (b) => {
    if (!H.laz) H.laz = await createLazPerf({ locateFile: (f) => LAZ_BASE + f });
    const tiles = await H.tiles(b);
    const parts = [];
    for (const t of tiles) parts.push(await EV3.loadCopcBox(t.url, b, { fetchRange, lazPerf: H.laz }));
    const n = parts.reduce((s, p) => s + p.count, 0);
    const P = { x: new Float64Array(n), y: new Float64Array(n), z: new Float64Array(n), cls: new Uint8Array(n), count: n };
    let k = 0;
    for (const p of parts) { P.x.set(p.x, k); P.y.set(p.y, k); P.z.set(p.z, k); P.cls.set(p.cls, k); k += p.count; }
    return { P, tiles: tiles.map((t) => t.url) };
  };
  const b64 = (u8) => { let s = ''; for (let i = 0; i < u8.length; i += 0x8000) s += String.fromCharCode.apply(null, u8.subarray(i, i + 0x8000)); return btoa(s); };
  const blob64 = async (url) => { const r = await fetch(url); if (!r.ok) return null; const buf = new Uint8Array(await r.arrayBuffer()); return buf.length > 2000 ? b64(buf) : null; };

  // Zone : bâtiments BD TOPO dans un carré de demi-côté R autour d'un point, LiDAR sur tout le carré (+ marge).
  H.area = async (name, q, R = 55) => {
    const g = /^-?\d/.test(q) ? (() => { const [la, lo] = q.split(',').map(Number); return { lat: la, lon: lo, label: q }; })() : await H.geocode(q);
    const [x, y] = H.toL93(g.lon, g.lat);
    const b = { minX: x - R, minY: y - R, maxX: x + R, maxY: y + R };
    const feats = await H.bats(b);
    const keep = feats.filter((f) => { const a = EV3.polygonsArea(EV3.toPolygons(f.geometry)); const bb = EV3.polygonsBounds(EV3.toPolygons(f.geometry)); return a >= 35 && a <= 600 && bb.minX > b.minX + 2 && bb.maxX < b.maxX - 2 && bb.minY > b.minY + 2 && bb.maxY < b.maxY - 2; });
    const lb = { minX: b.minX - 4, minY: b.minY - 4, maxX: b.maxX + 4, maxY: b.maxY + 4 };
    const L = await H.loadBox(lb);
    H.areas[name] = { g, b: lb, feats: keep, P: L.P, tiles: L.tiles };
    return { name, label: g.label, nbats: keep.length, points: L.P.count, tiles: L.tiles.length };
  };

  // Gabarit WMS du MNS (comme l'appli).
  H.mnsTpl = async (lon, lat) => {
    if (H._tpl) return H._tpl;
    const d = 0.0004;
    for (const c of ['IGNF_MNS-LIDAR-HD:dalle', 'IGNF_MNS_LIDAR-HD:dalle']) {
      try {
        const j = await getJSON(`${GEOPF}/wfs/ows?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature&TYPENAMES=${encodeURIComponent(c)}&COUNT=1&SRSNAME=EPSG:4326&outputFormat=application/json&BBOX=${lon - d},${lat - d},${lon + d},${lat + d},EPSG:4326`);
        const f = (j.features || [])[0]; if (!f) continue;
        for (const k in f.properties) { const v = f.properties[k]; if (typeof v === 'string' && /^https?:\/\//.test(v) && /BBOX=/i.test(v)) { H._tpl = v; return v; } }
      } catch (e) {}
    }
    return null;
  };
  H.mns = async (bb) => {
    const tpl = H._tpl; if (!tpl) return null;
    const w = Math.round((bb.x1 - bb.x0) / 0.5), h = Math.round((bb.y1 - bb.y0) / 0.5);
    const u = tpl.replace(/([?&]BBOX=)[^&]*/i, '$1' + [bb.x0, bb.y0, bb.x1, bb.y1].join(',')).replace(/([?&]WIDTH=)[^&]*/i, '$1' + w).replace(/([?&]HEIGHT=)[^&]*/i, '$1' + h).replace(/([?&]FORMAT=)[^&]*/i, '$1' + encodeURIComponent('image/x-bil;bits=32'));
    const r = await fetch(u); if (!r.ok) return null;
    const buf = new Uint8Array(await r.arrayBuffer());
    if (buf.length < w * h * 4) return null;
    return { w, h, bb, data: b64(buf.subarray(0, w * h * 4)) };
  };

  // Export d'un bâtiment : points (cm, uint16) dans l'emprise + 6 m, MNS 50 cm (emprise + 3 m), ortho 10 cm (emprise + 5 m).
  H.exportBat = async (name, i, { ortho = true } = {}) => {
    const A = H.areas[name], f = A.feats[i];
    const polys = EV3.toPolygons(f.geometry), bb = EV3.polygonsBounds(polys);
    const m = 6, P = A.P, idx = [];
    for (let k = 0; k < P.count; k++) if (P.x[k] >= bb.minX - m && P.x[k] <= bb.maxX + m && P.y[k] >= bb.minY - m && P.y[k] <= bb.maxY + m) idx.push(k);
    let zmin = Infinity; for (const k of idx) if (P.z[k] < zmin) zmin = P.z[k];
    const o = [Math.floor(bb.minX - m), Math.floor(bb.minY - m), Math.floor(zmin)];
    const buf = new Uint8Array(idx.length * 7), dv = new DataView(buf.buffer);
    idx.forEach((k, j) => {
      dv.setUint16(j * 7, Math.round((P.x[k] - o[0]) * 100), true);
      dv.setUint16(j * 7 + 2, Math.round((P.y[k] - o[1]) * 100), true);
      dv.setUint16(j * 7 + 4, Math.max(0, Math.min(65535, Math.round((P.z[k] - o[2]) * 100))), true);
      dv.setUint8(j * 7 + 6, P.cls[k]);
    });
    const [lon, lat] = proj4('EPSG:2154', 'EPSG:4326', [(bb.minX + bb.maxX) / 2, (bb.minY + bb.maxY) / 2]);
    await H.mnsTpl(lon, lat);
    const mb = { x0: Math.floor(bb.minX - 3), y0: Math.floor(bb.minY - 3), x1: Math.ceil(bb.maxX + 3), y1: Math.ceil(bb.maxY + 3) };
    const mns = await H.mns(mb);
    let orth = null;
    if (ortho) {
      const ob = { minX: bb.minX - 5, minY: bb.minY - 5, maxX: bb.maxX + 5, maxY: bb.maxY + 5 };
      const W = Math.round((ob.maxX - ob.minX) / 0.1), Hh = Math.round((ob.maxY - ob.minY) / 0.1);
      const u = `${GEOPF}/wms-r/wms?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS=HR.ORTHOIMAGERY.ORTHOPHOTOS&STYLES=&CRS=EPSG:2154&BBOX=${ob.minX},${ob.minY},${ob.maxX},${ob.maxY}&WIDTH=${W}&HEIGHT=${Hh}&FORMAT=image/jpeg`;
      orth = { bb: ob, w: W, h: Hh, jpg: await blob64(u) };
    }
    return { id: f.properties.cleabs, area: name, i, props: f.properties, geom: f.geometry, lonlat: [lon, lat], o, n: idx.length, pts: b64(buf), mns, ortho: orth };
  };
  H.list = (name) => H.areas[name].feats.map((f, i) => { const p = EV3.toPolygons(f.geometry); return { i, id: f.properties.cleabs, aire: Math.round(EV3.polygonsArea(p)), nv: p[0][0].length - 1, usage: f.properties.usage_1, h: f.properties.hauteur }; });
  H.exportMany = async (name, ids, opt) => { const out = []; for (const i of ids) { try { out.push(await H.exportBat(name, i, opt)); } catch (e) { out.push({ i, err: String(e) }); } } return out; };
})();
'ok'
