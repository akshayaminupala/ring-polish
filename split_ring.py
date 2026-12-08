"""Step 1: split the ring STL into its two solids (band + head) and save them.

The STL is in millimetres. We keep the saved files in mm too and let MuJoCo
scale them by 0.001 (via <mesh scale=...>), so the files stay easy to inspect.
"""
import numpy as np
import trimesh

SRC = "castable_reference_solitaire_size6.stl"

mesh = trimesh.load(SRC)
print(f"Loaded {SRC}: {len(mesh.vertices)} verts, {len(mesh.faces)} faces")
print("Overall bounds (mm):\n", mesh.bounds)

# split() finds groups of triangles that are connected to each other.
# only_watertight=False so we don't silently drop a body with a tiny hole.
parts = mesh.split(only_watertight=False)
print(f"Found {len(parts)} connected bodies")

# The head sits higher in +Y than the band, so sort by max Y:
# lowest top = band, highest top = head.
parts = sorted(parts, key=lambda p: p.bounds[1][1])
if len(parts) != 2:
    # If the file splits into more than two pieces (e.g. separate prongs),
    # anything whose top is above the band's outer radius belongs to the head.
    band = parts[0]
    head = trimesh.util.concatenate(parts[1:])
else:
    band, head = parts

for name, part in [("band", band), ("head", head)]:
    part.export(f"{name}.stl")
    lo, hi = part.bounds
    print(f"\n{name}.stl  ({len(part.faces)} faces, watertight={part.is_watertight})")
    print(f"  min (mm): {np.round(lo, 3)}")
    print(f"  max (mm): {np.round(hi, 3)}")
    print(f"  size(mm): {np.round(hi - lo, 3)}")

# Quick sanity check of the band's radii in the XY plane (hole runs along Z).
r = np.linalg.norm(band.vertices[:, :2], axis=1)
print(f"\nBand radius in XY: min {r.min():.3f} mm, max {r.max():.3f} mm")
