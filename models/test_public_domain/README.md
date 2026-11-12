# Public-domain figurines

Four figurine STLs for trying arbitrary parts in the printer-tending cell
(`research/HANDOFF.md`, step 4h).

**Licence:** public domain, from the public domain section of Printables (the
individual model pages and authors were not recorded).

| File | Triangles | Size (mm) |
| --- | --- | --- |
| `19snail_10k.stl` | 10,000 | 37.8 x 100 x 74.5 |
| `22pomeranian-dog-figurine_10k.stl` | 10,000 | 63.7 x 100 x 92.4 |
| `19shih-tzu-dog-figurine_10k.stl` | 10,000 | 52.7 x 100 x 72.2 |
| `18miniature-schnauzer-figurine_10k.stl` | 10,000 | 39.9 x 100 x 88.8 |

The originals have about 500,000 triangles (25 MB each) and are not in git
(`.gitignore`): FoundationPose runs out of GPU memory loading them. The `_10k`
files (10,000 triangles each) come from them by quadric edge collapse with

```bash
PYTHONPATH=$HOME/.local/share/omts-simplify \
  bazel run //research/tools:decimate_stl -- --stl <original>.stl \
  --triangles 10000 --out <name>_10k.stl
```

(`fast-simplification`, installed separately: `research/tools/README.md`). They
are closed manifold meshes: the import service reports them closed, with volumes
within 0.2 % of the originals, so they can be imported directly with
`import_part --stl <name>_10k.stl --yaw 90` (or `-90`).
Units are mm and the long axis is y, so `--yaw` turns it along x for the jaws.
