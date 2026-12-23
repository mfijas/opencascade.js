#!/usr/bin/env python3
"""Idempotently patch BOPAlgo_PaveFiller_6.cxx — a section curve that ends on
an edge of a face is no longer lost.

THE BUG (upstream OCCT, in the pinned b8f597c677):

PutBoundPaveOnCurve puts a vertex on an end of a section curve that has none,
if the end is valid for both faces. IsValidPointForFace projects it and
classifies the projection with IntTools_FClass2d, whose tolerance is the
smaller of the face tolerance's resolutions in U and V: on a leg of radius
2.5, 1e-7 becomes 4e-8, also along V, where a unit is 1 mm. An end 5.2e-8 off
the face's edge, inside the edge's tolerance (1e-7) and the curve's (5e-6),
was outside. Without the vertex the curve has no pave block, so no section
edge, and the faces aren't split. Where two equally wide round sides meet in
two ellipses, only one of the crossings had a vertex of its own: fusing
shkeetz's leg and stub gave 187.2 mm3 for 237.8 in one order, nothing in the
other, and their common was empty.

THE FIX — an end the classifier puts outside a face is still valid if it lies
on one of the face's edges, in 3D, within the curve's tolerance, which the new
vertex gets too. The GTest SectionCurveEndingOnEdgeOfFace fails without it.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677).
PRISTINE_SHA256 = "4ad550a359b9bd35391a8c4fdeb52364c2b47ec9d1541638021636a4856716aa"
PATCHED_SHA256 = "f4eff21e9351dffba08223b358d1bc7249ee7859ed432fdf3414b25d8599e06a"
# The file once later patches to it have run on top of this one, also
# "already patched" here (patch_existing_edge_on_both_faces.py).
LATER_PATCHED_SHA256 = (
    "902eba466d477bfd346b170c7ae3b595b3e295f9959f7432dc4e1f58fb30e1b5",
)

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
void BOPAlgo_PaveFiller::PutBoundPaveOnCurve(const TopoDS_Face&     aF1,
""",
        """\
// Returns true if the point lies on one of the edges of the face, within
// the given tolerance and the tolerance of the edge.
static bool isPointOnBoundary(const BOPDS_DS*                      theDS,
                              const occ::handle<IntTools_Context>& theContext,
                              const gp_Pnt&                        thePnt,
                              const TopoDS_Face&                   theFace,
                              const double                         theTol)
{
  Bnd_Box aBoxP;
  aBoxP.Add(thePnt);
  aBoxP.SetGap(theTol);

  const NCollection_List<int>& aSubShapes = theDS->ShapeInfo(theDS->Index(theFace)).SubShapes();
  for (NCollection_List<int>::Iterator anIt(aSubShapes); anIt.More(); anIt.Next())
  {
    const BOPDS_ShapeInfo& aSI = theDS->ShapeInfo(anIt.Value());
    // degenerated edges are marked with the flag
    if (aSI.ShapeType() != TopAbs_EDGE || aSI.HasFlag() || aSI.Box().IsOut(aBoxP))
    {
      continue;
    }
    double aT, aDist;
    if (theContext->ComputePE(thePnt, theTol, TopoDS::Edge(aSI.Shape()), aT, aDist) == 0)
    {
      return true;
    }
  }
  return false;
}

//=================================================================================================

void BOPAlgo_PaveFiller::PutBoundPaveOnCurve(const TopoDS_Face&     aF1,
""",
    ),
    (
        """\
      bool bVF = myContext->IsValidPointForFaces(aP[j], aF1, aF2, aTolR3D);
""",
        """\
      // The end may lie on the boundary of a face, where the classification of its
      // projection, done without the tolerances of the edges, can put it outside.
      bool bVF = (myContext->IsValidPointForFace(aP[j], aF1, aTolR3D)
                  || isPointOnBoundary(myDS, myContext, aP[j], aF1, aTolR3D))
                 && (myContext->IsValidPointForFace(aP[j], aF2, aTolR3D)
                     || isPointOnBoundary(myDS, myContext, aP[j], aF2, aTolR3D));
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
    if actual == PATCHED_SHA256 or actual in LATER_PATCHED_SHA256:
        print(f"Already patched: {filepath}")
        return True
    if actual != PRISTINE_SHA256:
        print(f"ERROR: unexpected source for {filepath}")
        print(f"  expected pristine: {PRISTINE_SHA256}")
        print(f"  or already patched: {PATCHED_SHA256}")
        print(f"  actual:            {actual}")
        print("  OCCT drifted — re-verify PutBoundPaveOnCurve by hand and reseed")
        print("  both hashes in src/patches/patch_section_curve_end_on_edge.py.")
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
    print("  A section curve that ends on an edge of a face gets its vertex.")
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
        "TKBO",
        "BOPAlgo",
        "BOPAlgo_PaveFiller_6.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
