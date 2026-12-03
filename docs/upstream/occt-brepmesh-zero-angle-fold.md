# OCCT: a face whose edges meet at a zero angle gets no mesh (`BRepMesh_FaceChecker`, `BRepMesh_ModelHealer`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected files**: `src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_FaceChecker.cxx` and `.hxx`,
  `BRepMesh_ModelHealer.cxx` and `.hxx`
- **Affected versions**: the 8.0.1 tag `b8f597c677` (FaceChecker.cxx blob `26b05c2799`, ModelHealer.cxx
  `1cf0e9ee7a`) and master `4dbfdcc448` (`d151e047da`, `dea892e23f`: license header only); the logic dates
  from the 2017 data-model revision (0026106).
- **Patch**: [`occt-brepmesh-zero-angle-fold.patch`](occt-brepmesh-zero-angle-fold.patch), against master,
  with the GTest `BRepMesh_IncrementalMeshTest.SpherePatchWithZeroAngleCorners_IsMeshedWatertight`.
- **Local carrier**: `src/patches/patch_brepmesh_zero_angle_fold.py`, applied by `nx run ocjs:apply-patches`.
  Remove it once an OCCT release containing the upstream fix is pinned.
- **Status**: prepared, **not submitted**.

## Repro (DRAW)

```tcl
box b 9.65 9.65 0 1.5 1.5 30
pcylinder c 1.5 30
ttranslate c 11.15 11.15 0
bcut w b c           ;# a column whose section has two zero-angle corners
psphere s 22
bcommon r w s
incmesh r 0.01 -a 5.73   ;# Meshing statuses: Failure; the sphere face has no triangulation
```

The same with `psphere s 16` fails at every tolerance from 0.003 to 0.05. Found exporting a Rubik's cube
part to STL: a ball shows through the dip of a cube's filleted edge, and each corner piece came out with 55
open edges.

## Cause

Where a plane and a cylinder tangent to it both cut a sphere, the two section curves meet at a zero angle,
and the face between them has a cusp. Near it the curves are 0.48 s² mm apart, s the distance from the
corner. The chord of one edge sags more than that within its first segment, so it passes beyond the
polygon of the other: the wire's 2D polygon folds. `BRepMesh_Delaun` then finds no domain, and the face
gets no triangles (`IMeshData_Failure`). Inside a shape, the faces around it keep the edges' nodes, and the
mesh is open.

`BRepMesh_FaceChecker` sees the crossing and dismisses it as noise of the discretization:

1. Near-tangent segments (under 5°) are skipped. At a cusp the crossing segments are near-tangent by
   nature, but the test compares directed segments, so it sees the fold or not by the direction the two
   pcurves happen to be stored in (178° in one of the repro's faces, 1.4° in another).
2. A crossing whose loop is under π (2 · deflection)² is skipped. The loop is measured in raw UV
   units: on a sphere of r 23 that bound exceeds the face's whole UV area.

Even when it is reported, `BRepMesh_ModelHealer` refines both edges by the same factor. Taking the curves
as y = a x² and y = b x² near the corner, the chords from it, of length s₀ and s₁, cross the wrong way
when s₁ / s₀ > a / b: the ratio decides the fold, and refining both edges alike keeps it.

## Fix

- Both tests still dismiss crossings within one edge, and crossings between wires.
- A crossing between two edges of one wire that they would dismiss is a fold. The checker reports it apart
  from intersections (`GetFoldingEdges`), naming the edge with the longer crossing segment only: in the
  model above, the edge to refine is always the one with the longer chord.
- The healer refines folding edges with the intersecting ones. A fold left after its iterations is meshed
  as it is, as before: only intersections mark a face `SelfIntersectingWire` and `Failure`. (A first
  version failed such faces, and `bug21968_badf` lost all 16,066 triangles.)

## Effect

Native, on 8.0.1 with this repo's other patches (macOS):

- The repro's sphere radii 16 to 25 and tolerances 0.001 to 0.05 all mesh; the Rubik's cube corners mesh
  closed at 0.01, 0.02 and 0.05.
- The 2,357 B-reps of the test dataset (`opencascade-dataset-7.9.0`, brep and rle), meshed at 1/1000 and
  1/200 of their size: 2,343 give the same mesh. 9 that failed as self-intersecting in 14 runs no longer
  do (OCC736, OCC935_1, buc60782b, bug25593_face1, ...); OCC23 no longer fails at 1/200; bug21968_badf and
  _badf2 get more triangles, with the same statuses. 2 that mesh badly either way mesh badly differently:
  bug24743, a sliver 0.085 mm thick (1 triangle before, 5 now), and bug28377_problemface, a healing test's
  face (1 triangle before; now 68, with 2 free links at 1/200).
- The 538 DRAW cases that mesh, outside `tests/mesh`, give the same results. `tests/mesh` itself mostly needs
  data that isn't public (`shading_*.brep`) and could not be run.
- The new GTest fails without the fix (status `Failure`, the sphere face without triangulation); the 105 mesh
  GTests pass with it.

On master (a build of FoundationClasses, ModelingData and ModelingAlgorithms, no DRAW), the patch applies
with only the test file's includes merged; all 7,388 GTests pass, and the new one fails without the fix,
as on 8.0.1. The DRAW and dataset results are from 8.0.1 only.
