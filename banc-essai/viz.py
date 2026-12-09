"""Planche visuelle d'une maison : photo + emprise + pans détectés | nuage LiDAR (hauteurs) | maquette (pans + arêtes typées)."""
import json, sys, base64, io, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly
from PIL import Image

COL = ['#f2b705', '#3fa7d6', '#ee6352', '#59cd90', '#b388eb', '#fa8334', '#4ecdc4', '#e56b9f', '#9bc53d', '#5c80bc', '#f4d35e', '#c97c5d', '#7bdff2', '#d4a5a5']
LCOL = {'faitage': '#e63946', 'arretier': '#ff9f1c', 'noue': '#3a86ff', 'egout': '#2ec4b6', 'rive': '#ffffff', 'ressaut': '#888888'}

def rings(geom):
    polys = [geom['coordinates']] if geom['type'] == 'Polygon' else geom['coordinates']
    return [p[0] for p in polys]

def sheet(path, out, titre=None, extra=None):
    d = json.load(open(path))
    ob = d['ortho']['bb']
    ext = [ob['minX'], ob['maxX'], ob['minY'], ob['maxY']]
    img = None
    if d['ortho'].get('jpg'):
        img = Image.open(io.BytesIO(base64.b64decode(d['ortho']['jpg'])))
    fig, ax = plt.subplots(1, 3, figsize=(18, 6.4))
    for a in ax:
        a.set_xlim(ext[0], ext[1]); a.set_ylim(ext[2], ext[3]); a.set_aspect('equal'); a.set_xticks([]); a.set_yticks([])
    # 1 : photo + emprises + mailles par pan
    if img is not None: ax[0].imshow(img, extent=ext)
    cs = d['maille']
    for k, p in enumerate(d['pans']):
        c = np.array(p['cells'])
        if len(c): ax[0].scatter(c[:, 0], c[:, 1], s=2.2, c=COL[k % len(COL)], marker='s', alpha=0.45, linewidths=0)
    v = np.array(d['vides'])
    if len(v): ax[0].scatter(v[:, 0], v[:, 1], s=3, c='red', marker='x', linewidths=0.5)
    dh = np.array(d.get('dehors') or [])
    if len(dh): ax[0].scatter(dh[:, 0], dh[:, 1], s=3, c='black', marker='x', linewidths=0.6)
    for r in rings(d['geom']):
        r = np.array(r); ax[0].plot(r[:, 0], r[:, 1], color='white', lw=1, ls='--')
    deb = d.get('debord')
    if deb:
        for c in deb['cotes']:
            if c['d'] is None: continue
            a, b = np.array(c['a']), np.array(c['b']); u = (b - a) / max(1e-9, np.linalg.norm(b - a))
            # normale extérieure : on la retrouve avec le centre de l'emprise
            n = np.array(c['n'])
            m = (a + b) / 2
            col = '#ff00ff' if c['mitoyen'] else ('#00b4ff' if c.get('continu') else ('#00ff66' if c['mesure'] else '#ffaa00'))
            for sgn in (1, -1):
                q = m + sgn * n * 0.3
                pass
            # sens : côté où il n'y a pas de maille de pan
            ax[0].plot([a[0] + n[0] * c['d'], b[0] + n[0] * c['d']], [a[1] + n[1] * c['d'], b[1] + n[1] * c['d']], color=col, lw=1.6)
            ax[0].text(m[0] + n[0] * (c['d'] + 0.5), m[1] + n[1] * (c['d'] + 0.5), '%d' % round(c['d'] * 100), color=col, fontsize=7, ha='center', va='center', weight='bold')
    for r in rings(d['recGeom']):
        r = np.array(r); ax[0].plot(r[:, 0], r[:, 1], color='yellow', lw=1.2)
    for nb in d.get('near', []):
        for r in rings(nb['geom']):
            r = np.array(r); ax[0].plot(r[:, 0], r[:, 1], color='cyan', lw=0.6, alpha=0.6)
    ax[0].set_title('Photo IGN · emprise BD TOPO (pointillé) / recalée (jaune) · pans', fontsize=9)
    # 2 : nuage
    P = np.array(d['pts'])
    if img is not None: ax[1].imshow(img, extent=ext, alpha=0.25)
    if len(P):
        b = P[P[:, 3] == 6]; o = P[(P[:, 3] != 6) & (P[:, 3] != 2)]
        if len(o): ax[1].scatter(o[:, 0], o[:, 1], s=1.2, c='#3d7a46', linewidths=0)
        if len(b):
            sc = ax[1].scatter(b[:, 0], b[:, 1], s=2.0, c=b[:, 2], cmap='turbo', linewidths=0)
            plt.colorbar(sc, ax=ax[1], fraction=0.035, pad=0.01)
    ax[1].set_title('LiDAR HD : points bâtiment (couleur = altitude), vert = végétation/autres', fontsize=9)
    # 3 : maquette
    if img is not None: ax[2].imshow(img, extent=ext, alpha=0.45)
    m = d.get('model')
    if m:
        for f in m['faces']:
            q = np.array(f['pts'])[:, :2]
            ax[2].add_patch(MPoly(q, closed=True, fc=COL[f['pan'] % len(COL)], ec='k', lw=0.4, alpha=0.75))
        for a in m['aretes']:
            ax[2].plot([a['a'][0], a['b'][0]], [a['a'][1], a['b'][1]], color=LCOL.get(a['type'], 'k'), lw=2.2 if a['type'] != 'rive' else 1.4)
        for k, p in enumerate(d['pans']):
            c = np.array(p['cells'])
            if len(c): ax[2].text(c[:, 0].mean(), c[:, 1].mean(), f"{k+1}\n{p['pente']:.0f}°", ha='center', va='center', fontsize=7, color='k', weight='bold')
        lin = m['lineaires']
        ax[2].set_title('Maquette · couverture %.0f%% · faît %.1f · arêt %.1f · noue %.1f · égout %.1f · rive %.1f' % (m['couverture'] * 100, lin['faitage'], lin['arretier'], lin['noue'], lin['egout'], lin['rive']), fontsize=8)
    else:
        ax[2].set_title('Maquette : ' + str(d.get('err')), fontsize=9)
    t = titre or d['f']
    tt = d.get('toit')
    s = (f"toiture {tt:.1f} m² (débord moyen {d['debord']['moyen']*100:.0f} cm) · " if tt and d.get('debord') and d['debord'].get('moyen') is not None else '')
    s = f"{t} — {s}{d['props'].get('usage_1')} · origine {d['props'].get('origine_du_batiment')} · emprise {d['emprise']:.0f} m² · surface pans {d['surf']:.1f} m² · {len(d['pans'])} pans · recalage {np.hypot(*d['shift']):.2f} m"
    if extra: s += ' · ' + extra
    fig.suptitle(s, fontsize=10)
    plt.tight_layout()
    plt.savefig(out, dpi=72)
    plt.close(fig)

if __name__ == '__main__':
    src, dst = sys.argv[1], sys.argv[2]
    os.makedirs(dst, exist_ok=True)
    for f in sorted(os.listdir(src)):
        if f.endswith('.json') and (len(sys.argv) < 4 or any(f.startswith(x) for x in sys.argv[3:])):
            sheet(os.path.join(src, f), os.path.join(dst, f.replace('.json', '.png')))
