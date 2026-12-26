# OCCT: a fillet can fail by the order its edges were added (`ChFi3d_IntTraces`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected file**: `src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_Builder_0.cxx`
- **Affected versions**: the 8.0.1 tag `b8f597c677` (blob `2fe42a0028`) and master
  `4dbfdcc448`; reproduced natively on both.
- **Patch**: [`occt-chfi3d-inttraces-periodic-param.patch`](occt-chfi3d-inttraces-periodic-param.patch)
- **Local carrier**: `src/patches/patch_chfi3d_inttraces_recadre.py`, applied by
  `nx run ocjs:apply-patches`. Remove it once an OCCT release containing the
  upstream fix is pinned.
- **Status**: submitted 2026-12-25 as issue [#1952](https://github.com/Open-Cascade-SAS/OCCT/issues/1952) and PR
  [#1953](https://github.com/Open-Cascade-SAS/OCCT/pull/1953) against `IR`,
  not merged yet. The PR's branch is rebased and has a GTest; the patch here is
  the version our build carries.

## Summary

A round of seven edges round a pocket's foot (R0.7, past a 0.51 mm arc between
a notch and a flat) builds in 1 of the 8 orders its edges can be added in, on
the same solid. The others throw `Standard_ConstructionError` from
`ChFi3d_StripeEdgeInter`: a `Geom2dAdaptor_Curve` with first > last.

Where two stripes meet on a face they share, `ChFi3d_IntTraces` intersects
their traces on that face. When both traces are circles and a later
intersection point lies nearer the reference parameter, it takes that point,
brings the first trace's parameter into range with `recadre`, and takes the
second's raw from `int2d.ParamOnSecond()`, in [0, 2π):

```cpp
pp1 = recadre(pp1, pref1, sens1, first1, last1);
if ((std::abs(pp1 - pref1) < std::abs(p1 - pref1)))
{
  p1  = pp1;
  p2  = int2d.ParamOnSecond();
  p2d = int2d.Value();
}
```

At the corner (2.1, 2.8) the R3.5 arc's stripe then gets the range
[6.2264, 1.2870] instead of [−0.0568, 1.3438], whenever it is the second
stripe of the pair. Which stripe is second follows the order the edges were
added.

## Fix

`recadre` the second parameter too when its trace is periodic, as the code
before this branch does when it first sets `p2`:

```cpp
p1 = pp1;
p2 = int2d.ParamOnSecond();
if (isper2)
{
  p2 = recadre(p2, pref2, sens2, first2, last2);
}
p2d = int2d.Value();
```

With it every order builds the same valid solid, 627.013 mm³, the volume
Onshape gives for the part.
