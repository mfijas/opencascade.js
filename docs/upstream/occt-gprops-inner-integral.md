# OCCT: the adaptive Gauss rule for volumes and areas never refines its inner integral (`BRepGProp_Gauss`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected file**: `src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Gauss.cxx` (`Compute`, the
  overload with a tolerance)
- **Affected versions**: the 8.0.1 tag `b8f597c677` (blob `853f746f75`) and master `4dbfdcc448` (blob
  `e0fb4dfe9b`, refactored, the same logic); the code dates from 6.5.0.
- **Patch**: [`occt-gprops-inner-integral.patch`](occt-gprops-inner-integral.patch), against master, with the
  GTest `BRepGPropTest.Tolerance_EllipticPrismConverges`, the DRAW test
  `bugs/modalg_8/bug_gprops_elliptic_prism`, and 42 DRAW reference values that had been recorded with the
  old rule.
- **Local carrier**: `src/patches/patch_gprops_inner_integral.py`, applied by `nx run ocjs:apply-patches`.
  Remove it once an OCCT release containing the upstream fix is pinned.
- **Status**: prepared, **not submitted**.

## Repro (DRAW)

```tcl
ellipse e 0 0 0 26.75 20
mkedge ed e
wire w ed
mkplane f w
prism p f 0 0 21
vprops p 1.e-7     ;# 35296.5, relative error reported 1e-16; πab·h = 35295.8
explode p f
sprops p_1 1.e-7   ;# 3080.28; the side is 3100.354 (perimeter × h)
```

Found measuring a drafted, elliptic part: its volume read 2e-5 high at any tolerance.

## Cause

With a tolerance, `Compute` integrates each face along its boundary (L) and, at each boundary point,
across the face (U). Each integral takes two Gauss rules (N points and fewer) and subdivides where they
differ by more than the tolerance. Three defects keep the U integral at its first subdivision, and its
error out of the face's:

1. `EpsU`, U's tolerance, is never set: it stays 0, and the U loop stops after its first subdivision.
2. The U error is computed only on the first L pass (`if (iGL > 0) continue;`, and the second pass
   integrates with one rule only), and `ErrorU` is updated only when the last U interval is reached.
3. `ErrUL`, the U error handed on to the L integral, is reset at each boundary point and overwritten by
   the second L pass, so the face's error reads only the L rules' difference.

A face whose U integral the first rule misses comes out wrong whatever the tolerance, with a small error
reported. The side of the prism above is one closed edge, so U spans the ellipse's whole period with 5
points.

## Fix

- U's tolerance is the face's share, `0.1 * Eps / |(u2 - u1) * Dul|`, matching how `Eps` is formed from
  `EpsU` below. It is 0 on the first L pass, before `Eps` is known.
- Both rules run on both L passes, so the two passes differ only by the L rule, and `ErrorU` is updated
  on every refinement.
- `ErrUL` is reset once per L interval and takes the largest U error along it.

The prism's volume then comes to πab·h within 1e-15 at tolerances 1e-5 to 1e-9, and the side's area to the
perimeter × h within 10× the tolerance.

## Effect

Native DRAW (macOS, on 8.0.1 with this repo's other patches), the 20 grids that measure properties
(10,914 cases): 42 cases change result, all because their reference values were recorded with the old
rule. In each, the new value agrees with the rule at tolerance 1e-9; where the default 61-point rule
disagrees with it, the area of a fine triangulation (`incmesh 0.0002 -relative`, `sprops -tri`) sides with
the new value:

| Case | Recorded | New | Default rule | Triangulation |
| --- | --- | --- | --- | --- |
| bugs modalg_2 bug5805_21 | 304.115 | 244.195 | 253.49 | 244.183 |
| bugs modalg_2 bug5805_45 | 909.684 | 744.174 | 767.644 | 744.140 |
| pipe standard E6 | 4352.33 | 4698.34 | 4687.7 | 4698.55 |
| blend buildevol F1 | 78977.9 | 76975.2 | 76975.3 | |

The patch updates those 42 references. The 221 other cases that measure properties, in other grids (heal,
xde, step, iges, lowalgos and more), give the same results with and without it (113 skip for missing
data). `offset compshape A3` fails one run in four with or without it, its known problem OCC23068. The new GTest and DRAW case fail without the fix; all 7,276 GTests pass on 8.0.1.

On master (a build of FoundationClasses, ModelingData and ModelingAlgorithms, no DRAW), all 7,396 GTests
pass once `AdaptiveVolumeProperties_Cylinder`, master's own, bounds the centre at 1e-10 instead of 1e-12:
one rule over the side's whole period put it on the axis to round-off; subdivided to the tolerance 1e-8,
it is 3.9e-11 off. The patch makes that change. The DRAW results are from 8.0.1 only; master's 42
reference values are the same as 8.0.1's.
