"""Render preview pictures of the handle head (run after editing handle_head.py).

    .venv/bin/python hardware/handle/render_preview.py   ->  preview_*.png
"""
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import handle_head as H  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def mesh(shape, tol=0.3):
    verts, tris = shape.tessellate(tol, 0.3)
    v = np.array([(p.x, p.y, p.z) for p in verts])
    return v[np.array(tris)]


def shade(tris, color, light=(0.4, -0.6, 0.7)):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
    k = 0.45 + 0.55 * np.abs(n @ (np.array(light) / np.linalg.norm(light)))
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return np.clip(rgb[None, :] * k[:, None], 0, 1)


def draw(ax, items, elev, azim, title, see_through=()):
    allv = []
    for name, shp, color in items:
        tris = mesh(shp)
        alpha = 0.18 if name in see_through else 1.0
        ax.add_collection3d(Poly3DCollection(tris, facecolors=shade(tris, color), alpha=alpha,
                                             edgecolors='none', linewidths=0))
        allv.append(tris.reshape(-1, 3))
    v = np.vstack(allv)
    c, r = (v.max(0) + v.min(0)) / 2, (v.max(0) - v.min(0)).max() / 2
    for setlim, i in ((ax.set_xlim, 0), (ax.set_ylim, 1), (ax.set_zlim, 2)):
        setlim(c[i] - r, c[i] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title, fontsize=11)
    ax.set_axis_off()


def section(ax, items, title):
    """Cut every part at y = 0 (middle of the head) and draw the cut faces."""
    import trimesh
    for name, shp, color in items:
        tris = mesh(shp, tol=0.1)
        m = trimesh.Trimesh(vertices=tris.reshape(-1, 3),
                            faces=np.arange(len(tris) * 3).reshape(-1, 3))
        m.merge_vertices()
        sec = m.section(plane_origin=(0, 0.01, 0), plane_normal=(0, 1, 0))
        if sec is None:
            continue
        for poly in sec.discrete:
            ax.fill(poly[:, 0], poly[:, 2], color=color, alpha=0.85, lw=0.6, ec='black')
    ax.set_aspect('equal')
    ax.set_title(title, fontsize=11)
    ax.set_xlabel('x (mm)  <- user side      robot front ->')
    ax.set_ylabel('z (mm)')
    ax.grid(alpha=0.3)


def main():
    parts = {name: shp for name, shp in H.build(HERE).items()}

    fig = plt.figure(figsize=(14, 8))
    draw(fig.add_subplot(1, 2, 1, projection='3d'), H.assembly(parts, 0.0), 22, -55,
         'Assembled: rubber bands (red) from the screw to the towers')
    draw(fig.add_subplot(1, 2, 2, projection='3d'), H.assembly(parts, 0.0), 18, 35,
         'Other side: pot bracket (purple) on the pivot axis')
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, 'preview_assembly.png'), dpi=110)

    fig, axes = plt.subplots(1, 3, figsize=(16, 8))
    for ax, ang, t in zip(axes, (0.0, -H.STOP_DEG, H.STOP_DEG),
                          ('Cut through the middle, at rest', 'user pushes: on the end stop',
                           'user lags behind / pulls: on the end stop')):
        section(ax, [it for it in H.assembly(parts, ang) if it[0] not in ('cap', 'bands')],
                f'{t} ({ang:+.0f} deg)')
        # bands run beside the cut plane: draw them as lines
        a = math.radians(ang)
        px = H.BAND_PIN_ABOVE_AXLE * math.sin(a)
        pz = H.Z_AXLE + H.BAND_PIN_ABOVE_AXLE * math.cos(a)
        for sx in (1, -1):
            ax.plot([px, sx * (H.TOWER_X + 3)], [pz, H.TOWER_TOP - 1], color='#d64545', lw=3,
                    label='rubber band (beside the cut)' if sx == 1 else None)
        ax.plot(px, pz, 'ko', ms=5)
        ax.set_xlim(-45, 45)
        ax.legend(loc='lower center', fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, 'preview_section.png'), dpi=100)

    fig = plt.figure(figsize=(16, 5))
    names = ['body', 'lever', 'grip', 'cap', 'pot_bracket', 'fit_test_block']
    for i, n in enumerate(names):
        draw(fig.add_subplot(1, len(names), i + 1, projection='3d'),
             [(n, parts[n], '#7f8c99')], 22, -55, n)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, 'preview_parts.png'), dpi=110)
    print('saved preview_assembly.png, preview_section.png, preview_parts.png')


if __name__ == '__main__':
    main()
