# OCCT: a curve-surface intersection samples the surface once per C2 interval of the curve (`IntCurveSurface_HInter`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected files**: `src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_HInter.cxx`
  (`Perform` over UV bounds) and `IntCurveSurface_Inter.pxx` (`PerformBounds`,
  `InternalPerformPolygonBounds`)
- **Affected versions**: the 8.0.1 tag `b8f597c677` (blobs `1ef15c81b7` and `1591225f04`) and
  master `4dbfdcc448` (`IntCurveSurface_HInter.cxx` changed, blob `296691f2f6`; the `.pxx` the same).
- **Patch**: [`occt-intcurvesurface-polyhedron-once.patch`](occt-intcurvesurface-polyhedron-once.patch),
  against master (branch `fix/intcurvesurface-polyhedron-once` on mfijas/OCCT; it applies cleanly
  there but was built and tested on 8.0.1 only).
- **Local carrier**: `src/patches/patch_intcurvesurface_polyhedron_once.py`, applied by
  `nx run ocjs:apply-patches`. Remove it once an OCCT release containing the upstream fix is pinned.
- **Status**: prepared, **not submitted**. A performance change, not a bug fix.

## Summary

`IntCurveSurface_HInter::Perform(curve, surface)` splits the surface into intervals and calls
`Perform` over each one's UV bounds. There, `PerformBounds` intersects a B-spline curve with
several C2 intervals one interval at a time: for each, it builds the interval's polygon and calls
`InternalPerformPolygonBounds`, which samples the surface within the same bounds into a polyhedron
(`Adaptor3d_TopolTool::SamplePnts`, then the surface evaluated on the sample grid) and intersects
the polygon with it. The polyhedron depends on the surface and its bounds alone, so a curve of n
intervals against a surface of m intervals builds n x m polyhedra where m would do.

`IntTools_BeanFaceIntersector::ComputeAroundExactIntersection` calls this in every edge-face
interference of a boolean. It costs most where two solids are built to touch, and their edges lie
on each other's faces: in shkeetz's interference check of a gutter against its support, a B-spline
edge of degree 6 to 8 with 33 C2 intervals (itself from an earlier intersection) against a fillet
face of 3 x 483 poles in 32 intervals took 0.6 to 0.9 s per edge-face pair, the polyhedra about
two thirds of it.

## Fix

`Perform` over one surface interval keeps the polyhedron built for the first curve interval and
passes it to the others, through the existing `InternalPerform` overload that takes a polyhedron.
Quadric surfaces take the same path as before. The polyhedron's construction moves into
`MakePolyhedron` in the `.pxx`, which `InternalPerformPolygonBounds` now calls, so
`HLRBRep_InterCSurf`, the other user of the `.pxx`, behaves as before.

The `InternalPerform` overload that also takes a `Bnd_BoundSortBox` is not used: its interference
(`Intf_InterferencePolygonPolyhedron` with a grid) extends the polygon's end segments, which the
one without a grid doesn't, and finds different start points.

## Results

Native, 8.0.1 Release, on the gutter and support (18 and 26 faces) dumped as BREP:

- The common's intersection (`bfillds`): edge-face 4.2 s -> 1.2 s, the whole 10.3 s -> 7.9 s.
- Each of its 84 edge-face pairs finds the same number of points and segments as before.
- In shkeetz's wasm build, the common takes 5.1 s instead of 8.1 s.

Tests on 8.0.1: the DRAW groups `boolean`, `blend`, `hlr` and `offset` (6,744 cases) give the same
results with and without it (`offset compshape A3` fails about one run in three either way, its
known problem OCC23068); all 7,277 GTests pass. No test is added: the results don't change, only
the time.
