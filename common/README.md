# Common

What the droids share.

- **[cad/](cad/)**: the CAD scripts (CadQuery).
  - `cad.py`: the shared kit (shapes, materials, the `Model` class and its checks: overlaps, bed fit,
    mass, balance, tipping, lidar shadow).
  - `build_concepts.py`: draws every droid (`shop`, `tread`, `rover`, plus the set-aside `console` and
    `droid`) and checks each one, including the moving parts (door swing, head tilt, arm poses). It
    writes STLs and a report to `cad/out/<key>/` (not in git) and a model for the viewer.
  - `part_folders.py`: sorts every part into its droid's part folders and writes their parts lists.
  - `build_body.py`: the first round body, set aside.
  - `viewer/`: a 3D viewer for all of them (open `viewer/index.html` through a local web server).
- **[set-aside-bodies.md](set-aside-bodies.md)**: the bodies we drew and didn't pick.

```
python common/cad/build_concepts.py rover          # one droid
python common/cad/build_concepts.py --step         # all of them, with STEP files
python common/cad/build_concepts.py --no-clash     # skip the slow overlap checks
```
