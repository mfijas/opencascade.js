#!/usr/bin/env python3
"""Idempotently patch IntWalk_PWalking.cxx — a walking line ends at a border
where the surfaces touch.

THE BUG (upstream OCCT, in the pinned b8f597c677):

Where two surfaces touch, several branches of their intersection can cross at
one point, and a branch's direction, the cross product of the normals, is
reversed past it. Two rounds of one radius that run into one flat touch where
both end, on the border of both faces. A step of the walk past that border
went onto the other branch in two ways:
- the point was on the right branch, with the direction reversed. TestDeflection
  took that for an inflexion, halved the step and accepted the next point
  unchecked, which was on the other branch, before TestArret could end the line;
- the point was on the other branch already, past the border of the torus only.
  A periodic surface is walked on a domain widened past its border, so TestArret
  saw nothing to end the line at.
The line ended 6e-5 off the vertex and was dropped, and the boolean took the
shapes as apart: shkeetz's arm swept over a disc's rim was lost.

THE FIX — a step that turns sharply (over 25 degrees) across a border, where the
normals are parallel, cuts the walking domain at that border, so TestArret ends
the line there. The domain is put back when the line is done. The GTest
RoundsTouchingAtBorderOfFaces fails without it.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677).
PRISTINE_SHA256 = "d2982335f5750694c712447966208e9a6e366bc829be749840f756ff6254f5b2"
PATCHED_SHA256 = "1bbd803c4e886ca439b4418374d9ad8e6b473a71bdf7f03b3cadf554a81356f1"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
#include <NCollection_Array1.hxx>
""",
        """\
#include <NCollection_Array1.hxx>

#include <array>
""",
    ),
    (
        """\
//=================================================================================================

IntWalk_PWalking::IntWalk_PWalking(const occ::handle<Adaptor3d_Surface>& Caro1,
                                   const occ::handle<Adaptor3d_Surface>& Caro2,
                                   const double                          TolTangency,
                                   const double                          Epsilon,
                                   const double                          Deflection,
                                   const double                          Increment)
""",
        """\
namespace
{
//! Puts the bounds of the walking domain back when a line is done:
//! TestDeflection() can move one to the border of a surface where the surfaces touch there.
class BoundsKeeper
{
public:
  BoundsKeeper(const std::array<double*, 8>& theBounds)
      : myBounds(theBounds)
  {
    for (size_t i = 0; i < myBounds.size(); ++i)
    {
      myValues[i] = *myBounds[i];
    }
  }

  ~BoundsKeeper()
  {
    for (size_t i = 0; i < myBounds.size(); ++i)
    {
      *myBounds[i] = myValues[i];
    }
  }

  BoundsKeeper(const BoundsKeeper&)            = delete;
  BoundsKeeper& operator=(const BoundsKeeper&) = delete;

private:
  std::array<double*, 8> myBounds;
  std::array<double, 8>  myValues;
};

//! Returns true if the normals of the surfaces at the point are parallel within 0.8 degrees.
bool areNormalsParallel(const Adaptor3d_Surface& theSurf1,
                        const Adaptor3d_Surface& theSurf2,
                        const IntSurf_PntOn2S&   thePoint)
{
  double aU1, aV1, aU2, aV2;
  thePoint.Parameters(aU1, aV1, aU2, aV2);
  gp_Pnt aPnt;
  gp_Vec aDU1, aDV1, aDU2, aDV2;
  theSurf1.D1(aU1, aV1, aPnt, aDU1, aDV1);
  theSurf2.D1(aU2, aV2, aPnt, aDU2, aDV2);
  const gp_Vec aN1 = aDU1.Crossed(aDV1), aN2 = aDU2.Crossed(aDV2);
  const double aDot = aN1.Dot(aN2);
  return aDot * aDot > 0.9998 * aN1.SquareMagnitude() * aN2.SquareMagnitude();
}
} // namespace

//=================================================================================================

IntWalk_PWalking::IntWalk_PWalking(const occ::handle<Adaptor3d_Surface>& Caro1,
                                   const occ::handle<Adaptor3d_Surface>& Caro2,
                                   const double                          TolTangency,
                                   const double                          Epsilon,
                                   const double                          Deflection,
                                   const double                          Increment)
""",
    ),
    (
        """\
  // xt
  //
  done = false;
""",
        """\
  // xt
  //
  const BoundsKeeper aBoundsKeeper({&Um1, &UM1, &Vm1, &VM1, &Um2, &UM2, &Vm2, &VM2});
  done = false;
""",
    ),
    (
        """\
  //==================================================================================
  //=========   R i s k   o f    i n f l e x i o n   p o i n t  ============
""",
        """\
  //==================================================================================
  //=========   S u r f a c e s   t o u c h i n g   a t   a   b o r d e r   ============
  //==================================================================================
  // Where the surfaces touch, several lines can cross at one point, and the direction of a
  // line is reversed past it, as the cross product of the normals changes its sign. If such a
  // point is on the border of a surface, the line ends there, but a step past the border can
  // find a point of another line, or the reversed direction, taken below for an inflexion, makes
  // the next, smaller step find one. So the domain is cut at the border, for TestArret() to
  // end the line there. (It can be wider than the surface, if the surface is periodic.)
  if (aCosBetweenTangent < 0.9)
  {
    double aPrev[4], aCurr[4];
    previousPoint.Parameters(aPrev[0], aPrev[1], aPrev[2], aPrev[3]);
    CurrentPoint.Parameters(aCurr[0], aCurr[1], aCurr[2], aCurr[3]);
    const double aFirst[4]  = {Adaptor3d_HSurfaceTool::FirstUParameter(Caro1),
                               Adaptor3d_HSurfaceTool::FirstVParameter(Caro1),
                               Adaptor3d_HSurfaceTool::FirstUParameter(Caro2),
                               Adaptor3d_HSurfaceTool::FirstVParameter(Caro2)};
    const double aLast[4]   = {Adaptor3d_HSurfaceTool::LastUParameter(Caro1),
                               Adaptor3d_HSurfaceTool::LastVParameter(Caro1),
                               Adaptor3d_HSurfaceTool::LastUParameter(Caro2),
                               Adaptor3d_HSurfaceTool::LastVParameter(Caro2)};
    const double aReso[4]   = {ResoU1, ResoV1, ResoU2, ResoV2};
    double*      aLower[4]  = {&Um1, &Vm1, &Um2, &Vm2};
    double*      anUpper[4] = {&UM1, &VM1, &UM2, &VM2};
    for (int i = 0; i < 4; ++i)
    {
      const bool isBelow = aPrev[i] > aFirst[i] && aCurr[i] < aFirst[i] - aReso[i];
      const bool isAbove = aPrev[i] < aLast[i] && aCurr[i] > aLast[i] + aReso[i];
      if ((isBelow || isAbove) && areNormalsParallel(*Caro1, *Caro2, CurrentPoint))
      {
        (isBelow ? *aLower[i] : *anUpper[i]) = isBelow ? aFirst[i] : aLast[i];
        return IntWalk_OK;
      }
    }
  }

  //==================================================================================
  //=========   R i s k   o f    i n f l e x i o n   p o i n t  ============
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
        print("  OCCT drifted — re-verify TestDeflection by hand and reseed")
        print("  both hashes in src/patches/patch_walking_touching_at_border.py.")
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
    print("  A walking line ends at a border where the surfaces touch.")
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
        "IntWalk_PWalking.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
