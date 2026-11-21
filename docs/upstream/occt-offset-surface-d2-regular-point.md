# OCCT: an offset surface's D2 evaluates basis derivatives it never reads (`Geom_OffsetSurfaceUtils`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected file**: `src/ModelingData/TKG3d/Geom/Geom_OffsetSurfaceUtils.pxx` (`EvaluateD2`)
- **Affected versions**: the 8.0.1 tag `b8f597c677` (blob `9ec0e2b247`) and master
  `4dbfdcc448` (the same file).
- **Patch**: [`occt-offset-surface-d2-regular-point.patch`](occt-offset-surface-d2-regular-point.patch)
- **Local carrier**: `src/patches/patch_offset_surface_d2_regular.py`, applied by
  `nx run ocjs:apply-patches`. Remove it once an OCCT release containing the
  upstream fix is pinned.
- **Status**: prepared, **not submitted**. A performance change, not a bug fix.

## Summary

`EvaluateD2` gets the basis surface's derivatives up to order 3 (one D3 call). At a
point where the normal is defined (`MaxOrder` 0) it then fills the derivatives of
N = dS/du ^ dS/dv with `ComputeDerivatives`, for i, j ≤ 2. That takes the basis
derivatives up to (3, 3): six `EvalDN` calls of orders 4 to 6. Afterwards
`CSLib::Normal` and `CSLib::DNNormal` read only the entries with i + j ≤ 2, which
need the basis derivatives up to order 3, all already there. It then fetches
D2U, D2V and D2UV again with three more `EvalDN` calls, though D3 returned them.

`EvalDN` on a B-spline is uncached (`BSplSLib::DN`), so on an offset of a
high-degree rational B-spline these nine calls dominate the offset's D2. D0 and D1
already have a fast path for the regular point; D2 had none.

## Fix

At `MaxOrder` 0, fill only N's derivatives with i + j ≤ 2, by `CSLib::DNNUV` from the
derivatives at hand, and take D2U, D2V, D2UV from them. The first part gives
bit-identical results. The second may differ in the last bits, since D3 and `EvalDN`
compute the same derivatives by different paths. The singular branch is unchanged.

## Effect

A fuse of three solids grown by `BRepOffsetAPI_MakeOffsetShape` (one face an offset of a
rational 6 × 10 B-spline, 7 × 35 poles), built natively with `-UOCC_CONVERT_SIGNALS` as
this image is: 2.34 s before, 2.05 s after, giving the same solid (1 valid solid, 37 faces,
56 497.986 mm³). All 7,275 OCCT GTests pass (macOS, RelWithDebInfo).
