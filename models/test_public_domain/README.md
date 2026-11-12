# Public-domain figurines

Four figurine STLs for trying arbitrary parts in the printer-tending cell
(`research/HANDOFF.md`, step 4h).

**Licence:** public domain, from the public domain section of Printables (the
individual model pages and authors were not recorded).

| File | Triangles | Size (mm) |
| --- | --- | --- |
| `19snail_10k.stl` | 10,016 | 37.8 x 100 x 74.5 |
| `22pomeranian-dog-figurine_10k.stl` | 10,084 | 63.7 x 100 x 92.4 |
| `19shih-tzu-dog-figurine_10k.stl` | 10,058 | 52.7 x 100 x 72.2 |
| `18miniature-schnauzer-figurine_10k.stl` | 10,026 | 39.9 x 100 x 88.8 |

The originals have about 500,000 triangles (25 MB each) and are not in git
(`.gitignore`): FoundationPose runs out of GPU memory loading them. The `_10k`
files come from them with

```bash
bazel run //research/tools:decimate_stl -- --stl <original>.stl \
  --triangles 10000 --out <name>_10k.stl
```

which clusters vertices (see `research/tools/mesh_tools.py`). The result is an
open mesh, so the import service reports its volume as 0: to import one with
`import_part` and get a sensible mass, give `--mass_g`, or import the original
with `--decimate 10000`, which takes the volume and centroid from the original.
Units are mm and the long axis is y: place them with `--yaw 90` or `--yaw -90`
(`--units mm`, the default).
