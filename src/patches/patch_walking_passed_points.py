#!/usr/bin/env python3
"""Idempotently patch IntWalk_IWalking.gxx — a walk's test for passed points
measures angles and lengths in one unit.

THE BUG (upstream OCCT, in the pinned b8f597c677, and on master):

The walk along an intersection takes a stop point for passed by the sign of a
dot product in the surface's parameters, and picks the nearest of several by a
distance there. Where U is an angle and V a length, as on a cylinder, the sums
add the two as they are. A small hole across the edge where a flat wall runs
into a large arc at a tangent starts with a long step along the hole; the
length wins over the angle, the far side of the hole is taken for the end, and
the rest of the curve is lost. The cut then removes nothing, or too much, in a
valid solid, or is left with a tolerance of up to 1 mm.

THE FIX — both parameters are taken in units of the surface's resolution in
each, as the tests of nearness beside these already are. The GTest
HoleAcrossTangentEdgeOfSplineWall fails without it.

IntPatch_TheIWalking_0.cxx (TKGeomAlgo) and Contap_TheIWalking_0.cxx (TKHLR)
include the file.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677).
PRISTINE_SHA256 = "328a7c7863d5c6f915f77c66536647fc1cff6f6cbeffe9db23184ed87911b16e"
PATCHED_SHA256 = "53e976813082315e11068604f1d700605bfc196daa6d8b2c65be35888c9dbb2b"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
  double tolv2 = 10. * tolerance(2);

  bool Arrive = false;

  // crossing test  on point that can start a loop; mark
  // as processed if passes through an open line
""",
        """\
  double tolv2 = 10. * tolerance(2);

  bool Arrive = false;
  // U and V may be scaled apart (an angle beside a length), so angles and distances
  // between points are measured in units of the surface's resolution in each.
  const double wu = 1. / (tolu * tolu), wv = 1. / (tolv * tolv);

  // crossing test  on point that can start a loop; mark
  // as processed if passes through an open line
""",
    ),
    (
        """\
        {
          double UV1mUtest = UV(1) - Utest;
          double UV2mVtest = UV(2) - Vtest;
          if (((Dup * UV1mUtest + Dvp * UV2mVtest) < 0)
              || (std::abs(UV1mUtest) < tolu && std::abs(UV2mVtest) < tolv))
          {
            i_candidates.Append((int)i);
            SqDist_candidates.Append(Dup * Dup + Dvp * Dvp);
            /*
        Irang=i;
        Arrive = true;
""",
        """\
        {
          double UV1mUtest = UV(1) - Utest;
          double UV2mVtest = UV(2) - Vtest;
          if (((wu * Dup * UV1mUtest + wv * Dvp * UV2mVtest) < 0)
              || (std::abs(UV1mUtest) < tolu && std::abs(UV2mVtest) < tolv))
          {
            i_candidates.Append((int)i);
            SqDist_candidates.Append(wu * Dup * Dup + wv * Dvp * Dvp);
            /*
        Irang=i;
        Arrive = true;
""",
    ),
    (
        """\
            }
            for (j = N + 1; j <= N + nbMultiplicities[i]; j++)
            {
              if (((Up - Umult(j)) * (UV(1) - Umult(j)) + (Vp - Vmult(j)) * (UV(2) - Vmult(j)) < 0)
                  || (std::abs(UV(1) - Umult(j)) < tolu && std::abs(UV(2) - Vmult(j)) < tolv))
              {
                Irang  = (int)i;
""",
        """\
            }
            for (j = N + 1; j <= N + nbMultiplicities[i]; j++)
            {
              if ((wu * (Up - Umult(j)) * (UV(1) - Umult(j))
                     + wv * (Vp - Vmult(j)) * (UV(2) - Vmult(j))
                   < 0)
                  || (std::abs(UV(1) - Umult(j)) < tolu && std::abs(UV(2) - Vmult(j)) < tolv))
              {
                Irang  = (int)i;
""",
    ),
    (
        """\
  int    N;
  bool   Found = false;

  Irang = 0;
  for (int i = 1; i < (int)wd1.Size(); i++)
  {
    if (wd1[i].etat < 0)
""",
        """\
  int    N;
  bool   Found = false;

  Irang           = 0;
  const double wu = 1. / (tolerance(1) * tolerance(1)), wv = 1. / (tolerance(2) * tolerance(2));
  for (int i = 1; i < (int)wd1.Size(); i++)
  {
    if (wd1[i].etat < 0)
""",
    ),
    (
        """\
        CutVectorByTolerances(aVec1, tolerance);
        CutVectorByTolerances(aVec2, tolerance);

        Scal = aVec1 * aVec2;

        // if a stop point is found: stop the line on this point.
        if (Scal < 0)
""",
        """\
        CutVectorByTolerances(aVec1, tolerance);
        CutVectorByTolerances(aVec2, tolerance);

        Scal = wu * aVec1.X() * aVec2.X() + wv * aVec1.Y() * aVec2.Y();

        // if a stop point is found: stop the line on this point.
        if (Scal < 0)
""",
    ),
    (
        """\
            CutVectorByTolerances(aVec1, tolerance);
            CutVectorByTolerances(aVec2, tolerance);

            Scal = aVec1 * aVec2;

            if (Scal < 0)
            {
""",
        """\
            CutVectorByTolerances(aVec1, tolerance);
            CutVectorByTolerances(aVec2, tolerance);

            Scal = wu * aVec1.X() * aVec2.X() + wv * aVec1.Y() * aVec2.Y();

            if (Scal < 0)
            {
""",
    ),
    (
        """\
      CutVectorByTolerances(aVec1, tolerance);
      CutVectorByTolerances(aVec2, tolerance);

      Scal = aVec1 * aVec2;

      if (Scal < 0)
      {
""",
        """\
      CutVectorByTolerances(aVec1, tolerance);
      CutVectorByTolerances(aVec2, tolerance);

      Scal = wu * aVec1.X() * aVec2.X() + wv * aVec1.Y() * aVec2.Y();

      if (Scal < 0)
      {
""",
    ),
    (
        """\
          CutVectorByTolerances(aVec1, tolerance);
          CutVectorByTolerances(aVec2, tolerance);

          Scal = aVec1 * aVec2;

          if (Scal < 0)
          {
""",
        """\
          CutVectorByTolerances(aVec1, tolerance);
          CutVectorByTolerances(aVec2, tolerance);

          Scal = wu * aVec1.X() * aVec2.X() + wv * aVec1.Y() * aVec2.Y();

          if (Scal < 0)
          {
""",
    ),
    (
        """\
                                                math_Vector&                   UV,
                                                int&                           Irang)
{
  bool   Arrive = false;
  double Dup, Dvp, Utest, Vtest;
  double tolu = tolerance(1);
  double tolv = tolerance(2);
  int    i, j, k, N;
  for (i = 1; i < (int)wd.Size(); i++)
  {
    if (wd[i].etat < -11)
""",
        """\
                                                math_Vector&                   UV,
                                                int&                           Irang)
{
  bool         Arrive = false;
  double       Dup, Dvp, Utest, Vtest;
  double       tolu = tolerance(1);
  double       tolv = tolerance(2);
  int          i, j, k, N;
  const double wu = 1. / (tolu * tolu), wv = 1. / (tolv * tolv);
  for (i = 1; i < (int)wd.Size(); i++)
  {
    if (wd[i].etat < -11)
""",
    ),
    (
        """\
      {
        double UV1mUtest = UV(1) - Utest;
        double UV2mVtest = UV(2) - Vtest;
        if (((Dup * UV1mUtest + Dvp * UV2mVtest) < 0)
            || (std::abs(UV1mUtest) < tolu && std::abs(UV2mVtest) < tolv))
        {
          Irang  = i;
""",
        """\
      {
        double UV1mUtest = UV(1) - Utest;
        double UV2mVtest = UV(2) - Vtest;
        if (((wu * Dup * UV1mUtest + wv * Dvp * UV2mVtest) < 0)
            || (std::abs(UV1mUtest) < tolu && std::abs(UV2mVtest) < tolv))
        {
          Irang  = i;
""",
    ),
    (
        """\
          }
          for (j = N + 1; j <= N + nbMultiplicities[i]; j++)
          {
            if (((prevUp - Umult(j)) * (UV(1) - Umult(j)) + (prevVp - Vmult(j)) * (UV(2) - Vmult(j))
                 < 0)
                || (std::abs(UV(1) - Umult(j)) < tolu && std::abs(UV(2) - Vmult(j)) < tolv))
            {
""",
        """\
          }
          for (j = N + 1; j <= N + nbMultiplicities[i]; j++)
          {
            if ((wu * (prevUp - Umult(j)) * (UV(1) - Umult(j))
                   + wv * (prevVp - Vmult(j)) * (UV(2) - Vmult(j))
                 < 0)
                || (std::abs(UV(1) - Umult(j)) < tolu && std::abs(UV(2) - Vmult(j)) < tolv))
            {
""",
    ),
)


def apply(content: str) -> str:
    for anchor, replacement in REPLACEMENTS:
        found = content.count(anchor)
        if found != 1:
            raise RuntimeError(
                f"expected exactly 1 occurrence of anchor, found {found}:\n{anchor}"
            )
        content = content.replace(anchor, replacement, 1)
    return content


def patch(filepath: str) -> bool:
    with open(filepath, encoding="utf-8") as f:
        content = f.read()

    actual = hashlib.sha256(content.encode("utf-8")).hexdigest()
    if actual == PATCHED_SHA256:
        print(f"Already patched: {filepath}")
        return True
    if actual != PRISTINE_SHA256:
        print(f"ERROR: unexpected source for {filepath}")
        print(f"  expected pristine: {PRISTINE_SHA256}")
        print(f"  or already patched: {PATCHED_SHA256}")
        print(f"  actual:            {actual}")
        print("  OCCT drifted — re-verify the changed functions by hand and reseed")
        print("  both hashes in src/patches/patch_walking_passed_points.py.")
        return False

    try:
        patched = apply(content)
    except RuntimeError as error:
        print(f"ERROR: {error}")
        return False

    result = hashlib.sha256(patched.encode("utf-8")).hexdigest()
    if result != PATCHED_SHA256:
        print("ERROR: post-patch SHA256 mismatch.")
        print(f"  expected: {PATCHED_SHA256}")
        print(f"  actual:   {result}")
        return False

    with open(filepath, "w", encoding="utf-8") as f:
        f.write(patched)

    print(f"Patched: {filepath}")
    print("  A walk's test for passed points measures angles and lengths in one unit.")
    return True


def main():
    occt_root = os.environ.get("OCCT_ROOT", "")
    if not occt_root:
        print("ERROR: OCCT_ROOT not set")
        sys.exit(1)

    target = os.path.join(
        occt_root,
        "src",
        "ModelingAlgorithms",
        "TKGeomAlgo",
        "IntWalk",
        "IntWalk_IWalking.gxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
