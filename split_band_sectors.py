"""Split band.stl into 36 convex-ish 10-degree sectors for collision.

Why: MuJoCo collides with each mesh's convex hull. The hull of the whole band is a solid
disc (the finger hole is filled in). That is harmless when the outer face touches the
wheel, but when the ring lies flat on a side face the "disc" would touch the felt inside
the finger hole. A 10-degree sector of the band is almost convex (its hull differs from
the real shape by ~0.03 mm), so 36 sector hulls follow the real band closely.

Writes band_sectors/band_XX.stl plus two MJCF snippets that scene_arm.xml includes.
"""
import os
import numpy as np
import trimesh

N = 36
BAND_MASS = 0.002622  # kg (same total as before)
OUT = "band_sectors"
os.makedirs(OUT, exist_ok=True)

band = trimesh.load("band.stl")
V, E = band.vertices, band.edges_unique
ang = np.arctan2(V[:, 0], -V[:, 1]) % (2 * np.pi)


def in_wedge(a, a0, a1):
    return (a >= a0) & (a <= a1)


pieces = []
for k in range(N):
    a0, a1 = np.radians(k * 360 / N), np.radians((k + 1) * 360 / N)
    # keep the wedge between angles a0 and a1, measured with atan2(x, -y)
    # (0 deg = opposite the stone, 180 deg = under the stone)
    # direction at angle a: (sin a, -cos a). Keep points "after" a0 and "before" a1.
    # MuJoCo only uses the convex hull of each piece, so all we need are the points of the
    # wedge: band vertices inside it + where band edges cross its two boundary planes.
    pts = [V[in_wedge(ang, a0, a1)]]
    for a in (a0, a1):
        n = np.array([np.cos(a), np.sin(a), 0.0])          # plane through the Z axis at angle a
        d = np.array([np.sin(a), -np.cos(a), 0.0])         # the half-plane's direction
        with np.errstate(all="ignore"):   # numpy 2 + macOS Accelerate: spurious warnings
            s0, s1 = V[E[:, 0]] @ n, V[E[:, 1]] @ n
        cross = (s0 * s1) < 0
        t = (s0[cross] / (s0[cross] - s1[cross]))[:, None]
        p = V[E[cross, 0]] + t * (V[E[cross, 1]] - V[E[cross, 0]])
        pts.append(p[p @ d > 0])                            # only the half on the wedge's side
    pieces.append(trimesh.convex.convex_hull(np.vstack(pts)))

vols = np.array([p.volume for p in pieces])
print(f"sector hull volumes: min {vols.min():.2f}, max {vols.max():.2f} mm3, "
      f"sum {vols.sum():.2f} (real band {band.volume:.2f}; the difference is the hulls "
      f"bridging small concave bits, mostly at the bridge under the stone)")

assets, geoms = [], []
for k, p in enumerate(pieces):
    fn = f"{OUT}/band_{k:02d}.stl"
    p.export(fn)
    assets.append(f'    <mesh name="band_{k:02d}" file="{fn}" scale="0.001 0.001 0.001"/>')
    mass = BAND_MASS * vols[k] / vols.sum()
    geoms.append(f'  <geom name="band_{k:02d}" type="mesh" mesh="band_{k:02d}" mass="{mass:.8f}" '
                 f'group="3" rgba="0.95 0.8 0.3 0.4"/>')

with open("band_sectors_assets.xml", "w") as f:
    f.write("<mujoco>\n  <asset>\n" + "\n".join(assets) + "\n  </asset>\n</mujoco>\n")
with open("band_sectors_geoms.xml", "w") as f:
    f.write("<mujoco>\n" + "\n".join(geoms) + "\n</mujoco>\n")
print(f"wrote {N} sectors to {OUT}/ and band_sectors_assets.xml, band_sectors_geoms.xml")
