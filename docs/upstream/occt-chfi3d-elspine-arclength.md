# OCCT: a fillet fails when its spine's edge curve is not parametrized near arc length (`ChFi3d_PerformElSpine`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected files**: `src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_Builder_0.cxx` (`ChFi3d_PerformElSpine`),
  `src/ModelingAlgorithms/TKFillet/ChFiDS/ChFiDS_ElSpine.hxx`/`.cxx`
- **Affected versions**: the 8.0.1 tag `b8f597c677`.
- **Patch**: [`occt-chfi3d-elspine-arclength.patch`](occt-chfi3d-elspine-arclength.patch), against master
  `4dbfdcc448`: the 8.0.1 commit with one conflict resolved, where master's #1501 changed when a
  periodic elspine's closure knot is removed (that removal now goes through the guarded
  `ChFi3d_RemoveKnot`). Built and tested on 8.0.1 only, not yet on master.
- **Local carrier**: `src/patches/patch_chfi3d_elspine_arclength.py`, applied by
  `nx run ocjs:apply-patches` after `patch_chfi3d_inttraces_recadre.py` (which edits
  `ChFi3d_Builder_0.cxx` too; this patch starts from its result). Remove it once an OCCT
  release containing the upstream fix is pinned.
- **Status**: prepared, **not submitted**.

## Summary

The walking that builds a fillet takes its section planes from a guide curve, the
elspine, at the spine abscissa W. `ChFi3d_PerformElSpine` builds the elspine by
concatenating the spine's edge curves and mapping their knots *linearly* onto the
abscissa range (`BSplCLib::Reparametrize(Wrefdeb, Wreffin, ...)`). That puts the guide
point at W near the spine point at abscissa W only if the edge curves run at a
near-constant parametric speed.

Edges from surface intersection often do not. In the repro, the four closed edges
where lofted tubes (one rational B-spline face each, closed by a seam) meet a
B-spline face were made by a fuse: degree 7 or 8, about 200 poles, each 19.44 mm
long. Their parametric speed runs from about 8 to 265; normalized parameter and
normalized abscissa drift apart by 2 to 9 mm.

On the failing edge (speed 211 at t = 0, 11.7 midway, 25 at the end) the guide runs
10.9 times too fast from the loop's start, is 4.03 mm ahead of the spine at W = 0.46,
then nearly stalls. The walk follows it and stops at W = 0.477, short of the end and
off any restriction. `ComputeData` judges that it drags and walks again at the first
walk's average step (5e-4). That crawls 37,296 points to the end, and the trace is
found twisted with no neighbour to fill from: `ChFiDS_TwistedSurface`. A slightly
different loft fails with `ChFiDS_Error` instead.

A second defect is hidden behind the first. To make the elspine C2 (or C4) in its own
parameter, `PerformElSpine` removes knots with a tolerance of a tenth of the spine's
length. Where the parametric speed drops fast (12 times within one knot span, where two
intersection edges meet), that can only be done by folding the curve. One tube's
elspine got a near cusp of curvature 1.26e5 (0.42 at most before the removal), within
a micron of the edge. Once the guide followed the spine, the walk stalled on that cusp.

## Fix

1. `ChFiDS_ElSpine::SetLengthParametrization` keeps the elspine's curve exactly and
   maps its parameter W to the curve's parameter by length. The signed length is
   tabulated at 256 parameters or more (8-point Gauss between them) and inverted by
   safeguarded Newton. D1 to D3 follow by the chain rule; `Intervals`, `Resolution`,
   `Trim`, `SetOrigin` and `GetType` (`GeomAbs_OtherCurve`, since `BSpline()` would give
   the curve in its own parameter) follow the map. On a curve that is not periodic,
   only the spine's part is mapped. Beyond it, on the extensions past the stripe's
   ends, W stays proportional to the curve parameter, joined C1. With the extensions
   mapped too, the end corner of a fillet round a drafted ellipse ending at a tab
   failed at 3 of 7 radii, where the extension's fillet crosses a face edge.
2. `PerformElSpine` applies the map when, on the spine's part, the parameter drifts from
   the length by more than 1% of it (200 samples). It then checks each knot removal:
   a removal at a tangent-continuous knot is undone if it makes the curvature near the
   knot more than 10 times its largest value. Removals that smooth a real tangent kink
   are kept: in `blend bfuseblend B7` the elspine of two crossed cylinders has a 37°
   kink at its seam, which only the removal makes walkable. Curves below the threshold
   go exactly as before.

An earlier version replaced the curve with an `Approx_CurvilinearParameter`
approximation (C2, tolerance `tolesp`). It fixed the repro but broke 8 DRAW cases
through its approximation error: the fillet code expects the elspine to lie on the
spine's edges.

## Effect

Native build of 8.0.1 (RelWithDebInfo, `-UOCC_CONVERT_SIGNALS`, macOS):

- R0.8 on all four tube edges: both repros build. The blends add 2.73 to 2.92 mm³
  each, and BRepCheck finds the results valid.
- DRAW, with the 7.9.0 test dataset: `tests/blend`, `tests/chamfer` and 65
  fillet/chamfer cases from other groups (819 cases) show no regressions. Two cases
  improve: `bugs modalg_7 bug25206` and `chamfer dist_angle A1`.
- All 7,275 OCCT GTests pass.

The drafted-ellipse fillet above, at R0.4, then failed in its end corner (`OneCorner :
bouchon non ecrit`), though unpatched OCCT builds it. The cause is a separate defect in
`ChFi3d_FilBuilder::SplitSurf`, which unpatched OCCT avoids by a 13% margin on a chance
trigger. See [`occt-chfi3d-splitsurf.md`](occt-chfi3d-splitsurf.md). With both patches it
builds at all 7 radii.
