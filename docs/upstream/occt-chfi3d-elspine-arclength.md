# OCCT: a fillet fails when its spine's edge curve is not parametrized near arc length (`ChFi3d_PerformElSpine`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected file**: `src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_Builder_0.cxx` (`ChFi3d_PerformElSpine`)
- **Affected versions**: the 8.0.1 tag `b8f597c677` (blob `2fe42a0028`).
- **Patch**: [`occt-chfi3d-elspine-arclength.patch`](occt-chfi3d-elspine-arclength.patch)
- **Local carrier**: `src/patches/patch_chfi3d_elspine_arclength.py`, applied by
  `nx run ocjs:apply-patches` after `patch_chfi3d_inttraces_recadre.py` (same file;
  it starts from that patch's result). Remove it once an OCCT release containing the
  upstream fix is pinned.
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
different loft fails with `ChFiDS_Error` instead. Each loop starts at its tube's seam,
so the bad stretch of the guide is where the walk starts and crosses the seam. Cutting
the tube face in two (which also cuts and reapproximates the edge) hides the bug;
making the face periodic doesn't.

## Fix

After the extensions past the stripe's ends are made (`GeomLib::ExtendCurveToPoint`), sample
the abscissa of the spine's part of the curve at 200 parameters. If the normalized parameter
strays from the normalized abscissa by more than 1%, replace the whole curve, extensions
included, with an `Approx_CurvilinearParameter` approximation (C2, tolerance `tolesp`, degree at
most 14; it cuts at the curve's own C2/C3 breaks). Its parameter is scaled so that the spine's
ends keep their places, and the elspine's first and last parameters are moved to the same points.
Lines, circles and curves parametrized close to arc length are untouched.

It has to come after the extensions. `ExtendCurveToPoint` matches the end derivatives with respect
to the parameter, so an extension built from the reparametrized curve has another shape. A fillet
round a drafted ellipse ending at a tab (drift 1.8%) extends its elspine 25 mm past each end. Built
from the reparametrized curve, the extension ran 15 mm off the spine's tangent where the original
ran 9 mm, and the corner at the tab failed, or not, depending on the approximation's degree.
Reparametrized after the extensions, it builds at every degree tried (5, 8, 11, 14).

## Effect

Native build of 8.0.1 (RelWithDebInfo, `-UOCC_CONVERT_SIGNALS`, macOS), R0.8 on all
four edges: both repros build (0.29 s and 0.39 s; before, one edge failed after
9.7 s). The blends add 2.74 to 2.92 mm³ each, and BRepCheck finds the results
valid. The drafted-ellipse fillet above builds as before the patch. All 7,275 OCCT GTests pass. The DRAW `tests/blend` suite has not been run.
