# OCCT: B-spline samplers evaluate the same points many times (`IntCurveSurface_TheHCurveTool::SamplePars`, and on 8.0.1 `Adaptor3d_TopolTool::BSplSamplePnts` and `GeomGridEval_BSplineSurface`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected files**: `src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_TheHCurveTool.cxx`
  (`SamplePars`); on 8.0.1 also `src/ModelingData/TKG3d/Adaptor3d/Adaptor3d_TopolTool.cxx`
  (`BSplSamplePnts`) and `src/ModelingData/TKG3d/GeomGridEval/GeomGridEval_BSplineSurface.cxx`.
- **Affected versions**: the 8.0.1 tag `b8f597c677` (`SamplePars` blob `f11a9f09c9`) and master
  `4dbfdcc448` (blob `8dd072917f`, the same code). Master already evaluates each point once along each
  isoline in `BSplSamplePnts` (#1640) and groups a grid's parameters by span (#1511), so only
  `SamplePars` is left there.
- **Patch**: [`occt-intcurvesurface-samplepars-once.patch`](occt-intcurvesurface-samplepars-once.patch),
  `SamplePars` alone, against master (branch `fix/intcurvesurface-samplepars-once` on mfijas/OCCT;
  it applies cleanly there but was built and tested on 8.0.1 only).
- **Local carrier**: `src/patches/patch_bspline_sample_once.py`, all three files, applied by
  `nx run ocjs:apply-patches`. Remove it once an OCCT release with #1511, #1640 and the upstream fix
  is pinned.
- **Status**: prepared, **not submitted**. A performance change, not a bug fix.

## Summary

`SamplePars` chooses a B-spline curve's sample points for `IntCurveSurface_HInter`: it walks the
candidate points (`degree` per knot span) and tests each run against the line through its ends.
For each new end it evaluated again every point before it, with `Geom_BSplineCurve::Value`, which
keeps no cache: quadratic in the length of a run. `BSplSamplePnts` did the same over a surface's
grid, row by row and then column by column, through the adaptor, whose one-span cache was rebuilt
at every jump between spans. `GeomGridEval_BSplineSurface` walked a grid U by U and built its cache
again at each V span of each U parameter.

They cost most in a boolean between solids built to touch: in shkeetz's interference check of a
gutter against its support (fillet surfaces of degree 14 with 3 x 483 poles), the three took about
an eighth of the pave filler's instructions.

## Fix

Each candidate point is evaluated once, when first needed, and kept. On 8.0.1 the grid is filled
run of V parameters by run, and its cache is rebuilt only when the spans `BuildCache` would locate
change. A B-spline's value at a point doesn't depend on which span was cached before
(`BSplCLib_CacheParams::IsCacheValid` agrees with `LocateParameter`), so every value is the same,
to the bit.

## Results

Native, 8.0.1 Release without `OCC_CONVERT_SIGNALS` (as the wasm is built), on the gutter and
support (18 and 26 faces) dumped as BREP: the pave filler and the general fuse retire 12.7 % fewer
instructions (`BSplSamplePnts` 6.7 %, the grid 3.7 %, `SamplePars` 2.3 %), and the general fuse's
BREP is the same file.

Tests on 8.0.1: the DRAW groups `boolean`, `blend`, `hlr` and `offset` (6,744 cases) give the same
results with and without it (the logs that differ differ the same way between two runs of one
build); all 7,278 GTests pass, with the new `GeomGridEval_BSplineSurfaceTest.MultiSpanSurface_GridEqualsItsRows`,
which checks a grid's values and first derivatives against its rows evaluated alone, bit for bit.
