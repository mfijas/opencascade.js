# OCCT: a fillet of constant section is split at round-off "singularities" (`ChFi3d_FilBuilder::SplitSurf`)

- **Upstream project**: [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT)
- **Affected file**: `src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_FilBuilder.cxx` (`SplitSurf`)
- **Affected versions**: the 8.0.1 tag `b8f597c677`.
- **Patch**: [`occt-chfi3d-splitsurf.patch`](occt-chfi3d-splitsurf.patch), independent of the
  elspine patch. It applies alone on `b8f597c677`.
- **Local carrier**: part of `src/patches/patch_chfi3d_elspine_arclength.py` (item 3), since the
  elspine patch is what exposed it here.
- **Status**: **fixed upstream** on master by `3f3d32d9f3` ("Fix continuity, tolerance and
  feature construction", #1620, 2026-10-13), which tests the squared distance between the isos
  the same way; not in 8.0.1. Nothing to submit: drop the carrier's item 3 once a release with
  #1620 is pinned.

## Summary

After walking a fillet, `ChFi3d_FilBuilder::PerformSurf` calls `SplitSurf` when
`Func.GetMinimalDistance() <= 100 * tolapp3d`. `SplitSurf` is meant to cut the surface where
its section shrinks to a point ("Finds vi so that iso v=vi is punctual"). It takes the local
minima of the distance between the contact points along the walked line, refines each one with
`math_FunctionRoot` on `ChFi3d_SearchSing`, and keeps the root if

```cpp
Fonc.Value(Resol.Root(), Val);
if (Val < tolapp3d)
```

`ChFi3d_SearchSing::Value` is `(P2 - P1) . (P2' - P1')`, the derivative of half the squared
distance. It is zero, up to round-off, at every root the solver returns. So every local
minimum passes, singular or not.

Two things make it bite:

- On a fillet of constant section, for example a constant radius between two planar or
  drafted faces, the distance between the contact points is constant. Its "local minima"
  among the line's points are round-off, and the solver finds a root next to each one.
- `GetMinimalDistance` is the minimum over every evaluation of the blend function, including
  the solver's trial points, not over the solution. Whether it drops below `100 * tolapp3d`
  depends on the path the solver takes.

## Repro

A constant radius fillet (R0.4) along the edge between a drafted elliptic face and a plane,
ending at a tab (shkeetz `draft-ellipse-tab`, edge 0). The chord between the contact points is
a constant 0.575472.

- Unpatched OCCT: `GetMinimalDistance` is 0.0113 against a threshold of 0.01, so `SplitSurf`
  does not run, and the fillet builds by a 13% margin.
- With the elspine patch (`occt-chfi3d-elspine-arclength.patch`), the solver visits other trial
  points: `GetMinimalDistance` is 9e-5. `SplitSurf` cuts the surface at W = -2.36, 6.57,
  37.4, 64.7, 95.1 and 130.8. At each of those, the distance is 0.575472 and `Val` is about
  1e-16. The first piece is degenerate (its interference on S1 runs from -0.0055 to -2.36).
  The onsame end corner, given that piece, finds no intersection of its trace with the face at
  the end: `OneCorner : bouchon non ecrit`.

## Fix

Keep a root only if the distance between the boundary isos there is below `tolapp3d`, which
is what the comment says the loop is for:

```cpp
const double racine = Resol.Root();
if (Courbe1->Value(racine).Distance(Courbe2->Value(racine)) < tolapp3d)
```

Where the section really vanishes, the distance at the root is below `tolapp3d` and the cut is
made as before.

## Effect

Native 8.0.1 build (RelWithDebInfo, `-UOCC_CONVERT_SIGNALS`, macOS), DRAW with the 7.9.0
dataset: `tests/blend`, `tests/chamfer` and 65 fillet/chamfer cases from other groups (819
cases).

- This patch alone, against unpatched OCCT: no regressions. In the parallel run,
  `blend simple P5` showed as "Killed by CPU limit" after it had passed `checkprops`, at
  0.89 s CPU, with the limit reported as 9223372036854775807 s. That is a watchdog glitch:
  run alone, it passes 3 times out of 3.
- Together with the elspine patch, against unpatched OCCT: no regressions, the same 2
  improvements as the elspine patch alone (`bugs modalg_7 bug25206`,
  `chamfer dist_angle A1`). `draft-ellipse-tab` builds at all 7 radii (0.3 to 0.7) on both
  edges.
- All 7,275 OCCT GTests pass.

The trigger itself (`GetMinimalDistance` over trial points) is left as it is. With the fix, a
spurious trigger costs only the search for minima.
