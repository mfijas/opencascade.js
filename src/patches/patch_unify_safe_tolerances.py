#!/usr/bin/env python3
"""Idempotently patch ShapeUpgrade_UnifySameDomain.cxx — in the safe input mode,
merging faces and edges no longer raises the tolerances of the input's own.

THE BUG (upstream OCCT, in the pinned b8f597c677):

SetSafeInputMode(true) says the input shape isn't modified, but UnifyEdges
ends with ShapeFix_Face on each changed face, and
ShapeFix_Edge::FixSameParameter raises tolerances in place on the edges and
vertices the result still shares with the input. When the merged face is
wrong the raise is large: merging shkeetz's blended Support cut by its
Gutter grown 0.25 raised a vertex of the cut's own argument from 0.0016 to
4.87 mm, and the same cut built again from it came out 9 mm3 off, valid.

THE FIX — in the safe mode, store the tolerances of the input's edges and
vertices before merging. After it, give those raised their own back, and
replace them in the result by copies with the raised ones. The result is
the same. On 2,430 B-reps of the 7.9.0 dataset, merged natively, counts,
volume, area, tolerances and validity are the same with and without it. The
GTest SafeInputModeKeepsInputTolerances fails without it.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677).
PRISTINE_SHA256 = "dbb137cde1fb7b189dec9a68fe25c820fc8b6abd25f46708e9878c108915f780"
PATCHED_SHA256 = "3ab2560cf2992e479db8d7c1e2dd8ba9335fd9afc261d4822e2490a1f94abdc4"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
#include <BRep_Tool.hxx>
""",
        """\
#include <BRep_TEdge.hxx>
#include <BRep_Tool.hxx>
#include <BRep_TVertex.hxx>
""",
    ),
    (
        """\
#include <ShapeBuild_ReShape.hxx>
""",
        """\
#include <ShapeBuild_Edge.hxx>
#include <ShapeBuild_ReShape.hxx>
""",
    ),
    (
        """\
//=================================================================================================

void ShapeUpgrade_UnifySameDomain::Build()
{
  TopExp::MapShapesAndAncestors(myInitShape, TopAbs_EDGE, TopAbs_FACE, myEFmap);

""",
        """\
//=======================================================================
// function : StoreTolerances
// purpose  : Stores the tolerances of the vertices and edges of the shape
//=======================================================================
static void StoreTolerances(
  const TopoDS_Shape&                                                        theShape,
  NCollection_IndexedDataMap<TopoDS_Shape, double, TopTools_ShapeMapHasher>& theTolerances)
{
  for (TopExp_Explorer anExp(theShape, TopAbs_VERTEX); anExp.More(); anExp.Next())
  {
    theTolerances.Add(anExp.Current(), BRep_Tool::Tolerance(TopoDS::Vertex(anExp.Current())));
  }
  for (TopExp_Explorer anExp(theShape, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    theTolerances.Add(anExp.Current(), BRep_Tool::Tolerance(TopoDS::Edge(anExp.Current())));
  }
}

//=======================================================================
// function : RestoreTolerances
// purpose  : Gives the vertices and edges whose tolerances have been raised their stored
//            tolerances back, replacing them in the context by copies with the raised ones.
//            Returns true if there are such shapes.
//=======================================================================
static bool RestoreTolerances(
  const NCollection_IndexedDataMap<TopoDS_Shape, double, TopTools_ShapeMapHasher>& theTolerances,
  const occ::handle<ShapeBuild_ReShape>&                                           theContext)
{
  bool isRestored = false;
  for (int i = 1; i <= theTolerances.Extent(); ++i)
  {
    const TopoDS_Shape& aShape     = theTolerances.FindKey(i);
    const double        aTolerance = theTolerances(i);
    TopoDS_Shape        aCopy;
    if (aShape.ShapeType() == TopAbs_VERTEX)
    {
      const TopoDS_Vertex& aVertex = TopoDS::Vertex(aShape);
      if (BRep_Tool::Tolerance(aVertex) <= aTolerance)
      {
        continue;
      }
      aCopy = aVertex.EmptyCopied();
      occ::down_cast<BRep_TVertex>(aVertex.TShape())->Tolerance(aTolerance);
    }
    else
    {
      const TopoDS_Edge& anEdge = TopoDS::Edge(aShape);
      if (BRep_Tool::Tolerance(anEdge) <= aTolerance)
      {
        continue;
      }
      aCopy = ShapeBuild_Edge().Copy(anEdge, false);
      occ::down_cast<BRep_TEdge>(anEdge.TShape())->Tolerance(aTolerance);
    }
    if (!theContext->IsRecorded(aShape))
    {
      theContext->Replace(aShape, aCopy);
    }
    isRestored = true;
  }
  return isRestored;
}

//=================================================================================================

void ShapeUpgrade_UnifySameDomain::Build()
{
  TopExp::MapShapesAndAncestors(myInitShape, TopAbs_EDGE, TopAbs_FACE, myEFmap);

  // Fixing the changed faces raises tolerances in place, also on the edges and vertices
  // the result still shares with the input, which must stay as it was in the safe mode.
  NCollection_IndexedDataMap<TopoDS_Shape, double, TopTools_ShapeMapHasher> anInputTolerances;
  if (mySafeInputMode)
  {
    StoreTolerances(myInitShape, anInputTolerances);
  }

""",
    ),
    (
        """\
  if (myUnifyEdges)
  {
    UnifyEdges();
  }
""",
        """\
  if (myUnifyEdges)
  {
    UnifyEdges();
  }

  if (RestoreTolerances(anInputTolerances, myContext))
  {
    myShape = myContext->Apply(myShape);
  }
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
        print("  OCCT drifted — re-verify the safe input mode by hand and reseed")
        print("  both hashes in src/patches/patch_unify_safe_tolerances.py.")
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
    print("  UnifySameDomain keeps its input's tolerances in the safe input mode.")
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
        "TKShHealing",
        "ShapeUpgrade",
        "ShapeUpgrade_UnifySameDomain.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
