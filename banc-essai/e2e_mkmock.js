// Prépare les réponses simulées de l'IGN pour un test de bout en bout de l'appli.
const fs = require('fs'); const proj4 = require('proj4');
proj4.defs('EPSG:2154', '+proj=lcc +lat_0=46.5 +lon_0=3 +lat_1=49 +lat_2=44 +x_0=700000 +y_0=6600000 +ellps=GRS80 +towgs84=0,0,0,0,0,0,0 +units=m +no_defs');
const f = process.argv[2], out = process.argv[3];
const d = JSON.parse(fs.readFileSync(f, 'utf8'));
const to4326 = (g) => ({ type: g.type, coordinates: (g.type === 'Polygon' ? [g.coordinates] : g.coordinates).map((p) => p.map((r) => r.map(([x, y]) => proj4('EPSG:2154', 'EPSG:4326', [x, y])))) });
const feats = [{ type: 'Feature', id: 'batiment.' + d.id, geometry: Object.assign(to4326(d.geom), { type: 'MultiPolygon' }), properties: d.props }];
for (const n of d.near || []) feats.push({ type: 'Feature', id: 'batiment.' + n.id, geometry: Object.assign(to4326(n.geom), { type: 'MultiPolygon' }), properties: { cleabs: n.id, usage_1: 'Résidentiel', nature: 'Indifférenciée', hauteur: 5 } });
const f93 = [{ type: 'Feature', id: 'batiment.' + d.id, geometry: d.geom, properties: d.props }].concat((d.near || []).map((n) => ({ type: 'Feature', id: 'batiment.' + n.id, geometry: n.geom, properties: { cleabs: n.id, usage_1: 'Résidentiel' } })));
fs.writeFileSync(out, JSON.stringify({ id: d.id, lonlat: d.lonlat, bdtopo93: { type: 'FeatureCollection', features: f93 }, bdtopo: { type: 'FeatureCollection', features: feats }, o: d.o, n: d.n, pts: d.pts, date: d.date }));
console.log('ok', feats.length, d.lonlat);
