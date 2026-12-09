"""Test de bout en bout de l'appli Everest Mètre (bundle) dans Chrome headless, IGN simulé."""
import json, sys, re, asyncio, base64, os
from playwright.async_api import async_playwright

MOCK = json.load(open(sys.argv[2]))
PAGE = sys.argv[1]
OUT = sys.argv[3]
VIEW = sys.argv[4] if len(sys.argv) > 4 else 'mobile'
os.makedirs(OUT, exist_ok=True)
PROJ4 = open('node_modules/proj4/dist/proj4.js').read()
LON, LAT = MOCK['lonlat']

INIT = """
(() => {
  let ev3;
  Object.defineProperty(window, 'EV3', { configurable: true, get() { return ev3; }, set(v) {
    ev3 = v;
    v.loadCopcBox = async (url, box) => {
      const r = await fetch('https://mock.local/points.json'); const j = await r.json();
      const raw = Uint8Array.from(atob(j.pts), c => c.charCodeAt(0)); const dv = new DataView(raw.buffer);
      const n = j.n, P = { x: new Float64Array(n), y: new Float64Array(n), z: new Float64Array(n), cls: new Uint8Array(n), count: n, bytes: raw.length };
      for (let k = 0; k < n; k++) { P.x[k] = j.o[0] + dv.getUint16(k * 7, true) / 100; P.y[k] = j.o[1] + dv.getUint16(k * 7 + 2, true) / 100; P.z[k] = j.o[2] + dv.getUint16(k * 7 + 4, true) / 100; P.cls[k] = dv.getUint8(k * 7 + 6); }
      window.__copcCalls = (window.__copcCalls || 0) + 1;
      return P;
    };
  } });
})();
"""

async def handler(route):
    url = route.request.url
    if url.startswith('http://127.0.0.1') or url.startswith('data:') or url.startswith('blob:'):
        return await route.continue_()
    if 'mock.local/points.json' in url:
        return await route.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps({'o': MOCK['o'], 'n': MOCK['n'], 'pts': MOCK['pts']}))
    if 'three@0.160.0/+esm' in url:
        return await route.fulfill(status=200, content_type='text/javascript', body=open('node_modules/three/build/three.module.js').read())
    if 'OrbitControls.js/+esm' in url:
        src = open('node_modules/three/examples/jsm/controls/OrbitControls.js').read().replace("from 'three'", "from 'https://cdn.jsdelivr.net/npm/three@0.160.0/+esm'")
        return await route.fulfill(status=200, content_type='text/javascript', body=src)
    if 'proj4' in url:
        return await route.fulfill(status=200, content_type='text/javascript', body=PROJ4)
    if 'laz-perf' in url:
        return await route.fulfill(status=200, content_type='text/javascript', body='window.createLazPerf = async () => ({});')
    if 'api-adresse.data.gouv.fr' in url or '/geocodage/' in url:
        feat = {'type': 'Feature', 'geometry': {'type': 'Point', 'coordinates': [LON, LAT]}, 'properties': {'label': '5 Rue de la Luzerne 14990 Bernières-sur-Mer', 'city': 'Bernières-sur-Mer', 'postcode': '14990', 'context': '14, Calvados', 'type': 'housenumber'}}
        return await route.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps({'type': 'FeatureCollection', 'features': [feat]}))
    if 'wfs' in url and 'BDTOPO_V3' in url and 'EPSG%3A2154' in url.split('SRSNAME=')[1][:12] if 'SRSNAME=' in url else False:
        return await route.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps(MOCK['bdtopo93']))
    if 'wfs' in url and 'BDTOPO_V3' in url:
        return await route.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps(MOCK['bdtopo']))
    if 'wfs' in url and 'METADONNEE' in url and os.environ.get('NOLIDAR'):
        return await route.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps({'type': 'FeatureCollection', 'features': []}))
    if 'wfs' in url and 'METADONNEE' in url:
        fc = {'type': 'FeatureCollection', 'features': [{'type': 'Feature', 'geometry': None, 'properties': {'url_npl': 'https://mock.local/dalle.copc.laz', 'date_debut_acquisition': MOCK.get('date') or '2022-11-11Z'}}]}
        return await route.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps(fc))
    if 'wfs' in url:
        return await route.fulfill(status=200, content_type='application/json', headers={'Access-Control-Allow-Origin': '*'}, body=json.dumps({'type': 'FeatureCollection', 'features': []}))
    return await route.fulfill(status=404, body='')

async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(executable_path='/usr/bin/google-chrome', args=['--no-sandbox'])
        if VIEW == 'mobile':
            ctx = await b.new_context(viewport={'width': 390, 'height': 844}, device_scale_factor=2, is_mobile=True, has_touch=True)
        else:
            ctx = await b.new_context(viewport={'width': 1440, 'height': 900})
        await ctx.add_init_script(INIT)
        page = await ctx.new_page()
        logs = []
        page.on('console', lambda m: logs.append(f'[{m.type}] {m.text}'))
        page.on('pageerror', lambda e: logs.append(f'[pageerror] {e}'))
        await page.route('**/*', handler)
        await page.goto(PAGE)
        await page.wait_for_timeout(2500)
        await page.screenshot(path=f'{OUT}/01_accueil.png')
        steps = json.loads(sys.argv[5]) if len(sys.argv) > 5 else []
        for i, st in enumerate(steps):
            kind = st[0]
            try:
                if kind == 'fill': await page.locator(st[1]).first.fill(st[2])
                elif kind == 'type': await page.locator(st[1]).first.type(st[2], delay=40)
                elif kind == 'click': await page.locator(st[1]).first.click(timeout=5000)
                elif kind == 'clicktext': await page.get_by_text(st[1], exact=False).first.click(timeout=5000)
                elif kind == 'wait': await page.wait_for_timeout(st[1])
                elif kind == 'shot': await page.screenshot(path=f'{OUT}/{st[1]}.png', full_page=st[2] if len(st) > 2 else False)
                elif kind == 'eval': logs.append('[eval] ' + json.dumps(await page.evaluate(st[1]), ensure_ascii=False)[:3000])
                elif kind == 'scroll': await page.mouse.wheel(0, st[1])
            except Exception as e:
                logs.append(f'[step {i} {kind}] ERREUR {e}')
        open(f'{OUT}/console.txt', 'w').write('\n'.join(logs))
        await b.close()

asyncio.run(main())
