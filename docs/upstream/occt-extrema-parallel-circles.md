# OCCT: extrema of two circles on different axes at a constant distance raise `StdFail_NotDone` (`Extrema_ExtCC`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected file**: `src/ModelingData/TKGeomBase/Extrema/Extrema_ExtCC.cxx` (`PrepareParallelResult`)
- **Affected versions**: the 8.0.1 tag `b8f597c677` (blob `135a99b244`) and master `4dbfdcc448`
  (the same code; only the licence header differs).
- **Patch**: [`occt-extrema-parallel-circles.patch`](occt-extrema-parallel-circles.patch), against master,
  with the DRAW test `lowalgos/extcc/bug_parallel_circles_off_axis`.
- **Local carrier**: `src/patches/patch_extrema_parallel_circles.py`, applied by
  `nx run ocjs:apply-patches`. Remove it once an OCCT release containing the upstream fix is pinned.
- **Status**: prepared, **not submitted**.

## Repro (DRAW)

```tcl
circle c1 19.14 23.9 16.2 0 -1 0 0 0 -1 0.3
trim c1 c1 0 pi/2
circle c2 19.14 23.9 19.2 -1 0 0 0 0 1 3
extrema c1 c2        ;# raises StdFail_NotDone
mkedge e1 c1
mkedge e2 c2
distmini d e1 e2     ;# raises StdFail_NotDone; 0.3 with the fix
```

`c1` (R0.3) is centred on `c2` (R3) and lies in the plane normal to `c2` there, so every point of
`c1` is 0.3 from `c2`. Found as `BRepExtrema_DistShapeShape` between a box's R0.3 round and a lid's
hinge knuckle (R3), closed.

## Cause

The generic curve-curve extrema rightly finds the two circles parallel: their distance is constant.
`PrepareParallelResult`'s circle-circle branch then analyses them as coaxial circles, projecting a
point of one onto the other with `Extrema_ExtPElC`. Here that point is `c2`'s centre, where the
projection is not done, and `NbExt` raises `StdFail_NotDone`.

## Fix

Run the circle-circle analysis only when the axes are parallel (either way) and on one line;
otherwise keep the generic result, parallel at that distance, as for curves other than lines and
circles. A first version tested `gp_Ax1::IsCoaxial`, which misses axes pointing opposite ways, and
broke `lowalgos/extcc/bug29712_37`.

## Effect

Native DRAW (macOS, on 8.0.1 with this repo's other patches): the `lowalgos` grid and the 134
`bugs` cases that measure distances (482 cases) give the same results with and without it; the new
case fails without it and passes with it.
