import json, base64, io, sys, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly
from PIL import Image
rows = {r['f'][:-5]: r for r in json.load(open('out_final.json'))}
COL = ['#f2b705', '#3fa7d6', '#ee6352', '#59cd90', '#b388eb', '#fa8334', '#4ecdc4', '#e56b9f', '#9bc53d', '#5c80bc', '#f4d35e']
LCOL = {'faitage': '#e63946', 'arretier': '#ff9f1c', 'noue': '#3a86ff', 'egout': '#2ec4b6', 'rive': '#ffffff', 'ressaut': '#aaaaaa'}
NOMS = {'bernieres_06': '5 rue de la Luzerne, Bernières', 'asnelles_02': 'Asnelles — contour cadastral décalé', 'luc_04': 'Luc-sur-Mer — décroché + murs', 'colombelles_03': 'Colombelles — pan coupé par un appentis',
        'courseulles_01': 'Courseulles — mitoyen + appentis', 'luc_00': 'Luc-sur-Mer — petite maison de ville', 'frenouville_03': 'Frénouville — L en croupes', 'bernieres_08': 'Bernières — ardoise peu lue'}
sel = sys.argv[2:]
n = len(sel); nc = 4; nr = (n + nc - 1) // nc
fig, axs = plt.subplots(nr, nc, figsize=(5.2 * nc, 6.3 * nr), facecolor='#14181B')
for ax in axs.flat: ax.axis('off')
for ax, k in zip(axs.flat, sel):
    d = json.load(open(f'viz_final/{k}.json')); r = rows[k]
    ob = d['ortho']['bb']; img = Image.open(io.BytesIO(base64.b64decode(d['ortho']['jpg'])))
    ext = [ob['minX'], ob['maxX'], ob['minY'], ob['maxY']]
    ax.imshow(img, extent=ext); ax.set_xlim(ext[:2]); ax.set_ylim(ext[2:]); ax.set_aspect('equal')
    for g in ([d['geom']['coordinates']] if d['geom']['type'] == 'Polygon' else d['geom']['coordinates']):
        q = np.array(g[0]); ax.plot(q[:, 0], q[:, 1], color='white', lw=1.2, ls='--', alpha=.9)
    m = d.get('model')
    if m and m['faces']:
        for f in m['faces']:
            ax.add_patch(MPoly(np.array(f['pts'])[:, :2], closed=True, fc=COL[f['pan'] % len(COL)], ec='none', alpha=.5))
        for a in m['aretes']:
            if a['type'] in LCOL: ax.plot([a['a'][0], a['b'][0]], [a['a'][1], a['b'][1]], color=LCOL[a['type']], lw=2.2)
    else:
        for i, p in enumerate(d['pans']):
            c = np.array(p['cells']); ax.scatter(c[:, 0], c[:, 1], s=1.5, c=COL[i % len(COL)], marker='s', alpha=.5, linewidths=0)
    for g in d['debord']['contourMesure']:
        q = np.array(g[0]); ax.plot(q[:, 0], q[:, 1], color='#7CFF6B', lw=1.6)
    app, toit = r['app']['dev'], r['ev3']['toit']
    pentes = sorted(set(int(round(x)) for x in r['ev3']['pentes'] if x > 12))
    ax.set_title(NOMS.get(k, k), color='white', fontsize=12, fontweight='bold', loc='left', pad=34)
    ax.text(0, 1.065, f"Appli actuelle : {app:.0f} m²  (pente supposée {r['app']['pente']:.0f}°)", transform=ax.transAxes, color='#FFB088', fontsize=10.5)
    ax.text(0, 1.015, f"Mesure LiDAR : {toit:.0f} m²  ({r['ev3']['nPans']} pans {'/'.join(str(p) for p in pentes[:4])}°, débord {r['ev3']['debMoy']*100:.0f} cm)  {(app/toit-1)*100:+.0f} %", transform=ax.transAxes, color='#7CFF6B', fontsize=10.5, fontweight='bold')
fig.text(0.01, 0.005, "Pointillé blanc : emprise BD TOPO (ce que l'appli utilise aujourd'hui).  Vert : bord du toit mesuré dans le LiDAR (débords compris).  Couleurs : pans mesurés ; rouge faîtage, turquoise égout, bleu noue, orange arêtier.", color='#cccccc', fontsize=10)
plt.tight_layout(rect=(0, 0.02, 1, 1)); plt.savefig(sys.argv[1], dpi=80, facecolor=fig.get_facecolor())
