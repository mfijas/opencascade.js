#!/usr/bin/env python3
"""Idempotently patch GeomFill_CorrectedFrenet — a sweep along a planar curve
whose ends point opposite ways starts with its profile the right way up.

THE BUG (upstream OCCT, in the pinned b8f597c677, and on master and IR):

GeomFill_CorrectedFrenet measures how the Frenet frame twists along a planar
curve in one step, from its start to its end. CalcAngleAT turns the normal back
about the cross product of the two tangents, which is nothing when they are
exactly opposite, as at the ends of an arch, so it left the normal as it was and
read half a turn of twist where there is none. The frame was then turned over at
the first parameter alone, and the sweep was an invalid solid, or, along an arch
closed by an arc, a valid one of the arc's part only.

THE FIX — opposite tangents of a planar curve turn the normal by half a turn
about the plane's normal, which Init finds once and keeps in a new member. Every
object that allocates the class has to be compiled again. A cusp of a curve out
of a plane is left as it was. The test PlanarCurveWithOppositeEnds in
GeomFill_CorrectedFrenet_Test.cxx fails without it.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before, SHA256 after, (anchor, replacement)
# pairs applied in order, each anchor matching exactly once).
TARGETS = (
    (
        "src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_CorrectedFrenet.cxx",
        "3e34505a4e2fc3bfc6a5fb7fae549c99918a31abdbf69898312b540bd9c4ef3a",
        "8b3b050e3dc9353cdf97bc3a776f7de1c3569ddb8a3e3e8a54477169727482ef",
        (
            (
                """\

void GeomFill_CorrectedFrenet::Init()
{
  EvolAroundT                    = new Law_Composite();
  int                        NbI = frenet->NbIntervals(GeomAbs_C0), i;
  NCollection_Array1<double> T(1, NbI + 1);
""",
                """\

void GeomFill_CorrectedFrenet::Init()
{
  myPlaneNormal = gp_Vec(0, 0, 0);
  occ::handle<Geom_Plane> aPlane;
  if (!myForEvaluation && FindPlane(myCurve, aPlane))
  {
    myPlaneNormal = gp_Vec(aPlane->Position().Direction());
  }

  EvolAroundT                    = new Law_Composite();
  int                        NbI = frenet->NbIntervals(GeomAbs_C0), i;
  NCollection_Array1<double> T(1, NbI + 1);
""",
            ),
            (
                """\
  double angleAT  = 0.;
  double currStep = Step;

  occ::handle<Geom_Plane> aPlane;
  bool                    isPlanar = false;
  if (!myForEvaluation)
  {
    isPlanar = FindPlane(myCurve, aPlane);
  }

  int          i         = 1;
  double       currParam = Param;
""",
                """\
  double angleAT  = 0.;
  double currStep = Step;

  // A planar curve is taken in one step
  const bool isPlanar = myPlaneNormal.SquareMagnitude() > 0.;

  int          i         = 1;
  double       currParam = Param;
""",
            ),
            (
                """\
    cross      = Tangent.Crossed(prevTangent).Normalized();
    Normal_rot = Normal + sin(angle) * cross.Crossed(Normal)
                 + (1 - cos(angle)) * cross.Crossed(cross.Crossed(Normal));
  }
  else
  {
""",
                """\
    cross      = Tangent.Crossed(prevTangent).Normalized();
    Normal_rot = Normal + sin(angle) * cross.Crossed(Normal)
                 + (1 - cos(angle)) * cross.Crossed(cross.Crossed(Normal));
  }
  else if (std::abs(angle) >= M_PI - Precision::Angular() && myPlaneNormal.SquareMagnitude() > 0.)
  {
    // Opposite tangents give no axis to turn about, but a planar curve turns about its plane's
    // normal. The Frenet normal of a straight piece may lie out of the plane, so only its part in
    // the plane is turned over. A cusp of a curve out of a plane has no such axis: its normal is
    // left as it is, below.
    Normal_rot = 2. * Normal.Dot(myPlaneNormal) * myPlaneNormal - Normal;
  }
  else
  {
""",
            ),
        ),
    ),
    (
        "src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_CorrectedFrenet.hxx",
        "c0066ee27bc26c1be60a101022c390f44f3ff790eca8026eaaf36e543b160d03",
        "536d782e299850bfbde38db6204355dd52fc820d19192bb7d02e445e559b25d9",
        (
            (
                """\
  occ::handle<Law_Function>                TLaw;
  gp_Vec                                   AT;
  gp_Vec                                   AN;
  bool                                     isFrenet;
  bool                                     myForEvaluation;
  occ::handle<NCollection_HArray1<double>> HArrPoles;
""",
                """\
  occ::handle<Law_Function>                TLaw;
  gp_Vec                                   AT;
  gp_Vec                                   AN;
  gp_Vec                                   myPlaneNormal; //!< null if not taken as planar
  bool                                     isFrenet;
  bool                                     myForEvaluation;
  occ::handle<NCollection_HArray1<double>> HArrPoles;
""",
            ),
        ),
    ),
)


def apply(content: str, replacements) -> str:
    for anchor, replacement in replacements:
        found = content.count(anchor)
        if found != 1:
            raise RuntimeError(
                f"expected exactly 1 occurrence of anchor, found {found}:\n{anchor}"
            )
        content = content.replace(anchor, replacement, 1)
    return content


def sha256(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def patch(occt_root: str) -> bool:
    # Check every file before writing any, so a drifted tree is left as is.
    pending = []
    for rel, pristine, patched, replacements in TARGETS:
        path = os.path.join(occt_root, *rel.split("/"))
        if not os.path.isfile(path):
            print(f"ERROR: {path} not found")
            return False
        with open(path, encoding="utf-8") as f:
            content = f.read()
        actual = sha256(content)
        if actual == patched:
            print(f"Already patched: {path}")
            continue
        if actual != pristine:
            print(f"ERROR: unexpected source for {path}")
            print(f"  expected pristine: {pristine}")
            print(f"  or already patched: {patched}")
            print(f"  actual:            {actual}")
            print("  OCCT drifted — re-verify GeomFill_CorrectedFrenet by hand and")
            print("  reseed the hashes in src/patches/patch_corrected_frenet_opposite_ends.py.")
            return False
        try:
            result = apply(content, replacements)
        except RuntimeError as error:
            print(f"ERROR: {path}: {error}")
            return False
        if sha256(result) != patched:
            print(f"ERROR: post-patch SHA256 mismatch for {path}.")
            print(f"  expected: {patched}")
            print(f"  actual:   {sha256(result)}")
            return False
        pending.append((path, result))

    for path, result in pending:
        with open(path, "w", encoding="utf-8") as f:
            f.write(result)
        print(f"Patched: {path}")
    if pending:
        print("  A planar curve with opposite ends no longer turns its frame over.")
    return True


def main():
    occt_root = os.environ.get("OCCT_ROOT", "")
    if not occt_root:
        print("ERROR: OCCT_ROOT not set")
        sys.exit(1)
    if not patch(occt_root):
        sys.exit(1)


if __name__ == "__main__":
    main()
