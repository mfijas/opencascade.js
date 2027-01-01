#!/usr/bin/env python3
"""Idempotently patch BRepOffset_Inter3d and BRepOffset_Tool — offset faces
keep a section for each edge the faces share, not for one of them.

THE BUG (upstream OCCT, in the pinned b8f597c677):

With the rounded join (GeomAbs_Arc), BRepOffset_Inter3d::ConnexIntByArc
intersects the offsets of two faces that meet at a concave edge (convex when
shrinking) once per pair of faces, with the first such edge as the reference.
BRepOffset_Tool::Inter3D then keeps only the connected part of the section
nearest to that edge. Two faces can meet along several edges: a half cylinder
lying on a plane meets it along two lines. The other lines got no section, and
- a box with a half cylinder on it grew into the rounded box alone, a valid
  solid with the half cylinder lost;
- with a step beside it, which the half cylinder crosses, the result was null:
  shkeetz's clearance failed on the filament bracket's clip.

THE FIX — Inter3D takes a list of reference edges, all those where the two
faces meet with the same concavity, and keeps the nearest part of the section
for each. With one reference edge it does what it did. The GTests
HalfCylinderOnPlaneKeepsBothLines and HalfCylinderAcrossRailOntoPlane fail
without it. The sharp join (ConnexIntByInt) still passes one edge: more of
them alone don't make it right.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# BRepOffset_Inter3d.cxx once later patches to it have run on top of this one, also
# "already patched" here (patch_offset_vertex_into_edge.py).
LATER_PATCHED_SHA256 = (
    "9405fce7bc5a9922cc98d7d3cb2d4a6be9115a1138b2b2e50258a7c398cc985f",
    "a993706d57ec9a14400ffb7f7b0daac0684138ac95d9c407666d27393fb4fad3",
)

# (path in the OCCT tree, SHA256 before, SHA256 after, (anchor, replacement)
# pairs applied in order, each anchor matching exactly once).
# All files are pristine (OCCT b8f597c677).
TARGETS = (
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Inter3d.cxx',
        '8f459fa0a645a8fe06760620ad2796e401d58945d7e7dca7720982912fb8d382',
        'f9f9347d0fc35097ea6272c1f606dc36cb64c7338c944e3b26071314eae9d8c8',
        (
            (
"""\
  Store(F1, F2, LInt1, LInt2);
}

//=================================================================================================

void BRepOffset_Inter3d::ConnexIntByArc(const NCollection_List<TopoDS_Shape>& /*SetOfFaces*/,
""",
"""\
  Store(F1, F2, LInt1, LInt2);
}

//=======================================================================
// function : SharedEdges
// purpose  : Returns <theE> and the other edges where the faces <theF1> and
//            <theF2> meet with the same concavity.
//=======================================================================

static NCollection_List<TopoDS_Shape> SharedEdges(const TopoDS_Edge&        theE,
                                                  const TopoDS_Face&        theF1,
                                                  const TopoDS_Face&        theF2,
                                                  const BRepOffset_Analyse& theAnalyse)
{
  const ChFiDS_TypeOfConcavity   aType = theAnalyse.Type(theE).First().Type();
  NCollection_List<TopoDS_Shape> aLE, aShared;
  aLE.Append(theE);
  BRepOffset_Tool::FindCommonShapes(theF1, theF2, TopAbs_EDGE, aShared);
  for (const TopoDS_Shape& aS : aShared)
  {
    if (aS.IsSame(theE) || !theAnalyse.HasAncestor(aS)
        || theAnalyse.Ancestors(aS).Extent() != 2)
    {
      continue;
    }
    const NCollection_List<BRepOffset_Interval>& aL = theAnalyse.Type(TopoDS::Edge(aS));
    if (!aL.IsEmpty() && aL.First().Type() == aType)
    {
      aLE.Append(aS);
    }
  }
  return aLE;
}

//=================================================================================================

void BRepOffset_Inter3d::ConnexIntByArc(const NCollection_List<TopoDS_Shape>& /*SetOfFaces*/,
""",
            ),
            (
"""\
        F2                        = TopoDS::Face(InitOffsetFace.Image(InitF2).First());
        if (!IsDone(F1, F2))
        {
          BRepOffset_Tool::Inter3D(F1, F2, LInt1, LInt2, mySide, E, InitF1, InitF2);
          Store(F1, F2, LInt1, LInt2);
        }
      }
""",
"""\
        F2                        = TopoDS::Face(InitOffsetFace.Image(InitF2).First());
        if (!IsDone(F1, F2))
        {
          const NCollection_List<TopoDS_Shape> aLE = SharedEdges(E, InitF1, InitF2, Analyse);
          BRepOffset_Tool::Inter3D(F1, F2, LInt1, LInt2, mySide, aLE, InitF1, InitF2);
          Store(F1, F2, LInt1, LInt2);
        }
      }
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Tool.cxx',
        '405f66364bee880e069cb34996d4f96541d7276ff529e9e030a2d79f0fb98067',
        'f10597de203e16f4479a21bc0d74823092e1cdc1c81c8b3f974a1d258556caad',
        (
            (
"""\

//=================================================================================================

void BRepOffset_Tool::Inter3D(const TopoDS_Face&              F1,
                              const TopoDS_Face&              F2,
                              NCollection_List<TopoDS_Shape>& L1,
""",
"""\

//=================================================================================================

// Adds to <theL1> and <theL2> the section edges found by <aPF> between <F1> and <F2> that
// replace <RefEdge>, or all of them if it is null, but for those in <theUsed>, which other
// reference edges took before.
static void AddSections(BOPAlgo_PaveFiller&             aPF,
                        const TopoDS_Face&              F1,
                        const TopoDS_Face&              F2,
                        NCollection_List<TopoDS_Shape>& theL1,
                        NCollection_List<TopoDS_Shape>& theL2,
                        const TopAbs_State              Side,
                        const TopoDS_Edge&              RefEdge,
                        const TopoDS_Face&              theRefFace1,
                        const TopoDS_Face&              theRefFace2,
                        NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher>& theUsed);

//=================================================================================================

void BRepOffset_Tool::Inter3D(const TopoDS_Face&              F1,
                              const TopoDS_Face&              F2,
                              NCollection_List<TopoDS_Shape>& L1,
""",
            ),
            (
"""\
                              const TopoDS_Edge&              RefEdge,
                              const TopoDS_Face&              theRefFace1,
                              const TopoDS_Face&              theRefFace2)
{

  // Check if the faces are planar and not trimmed - in this case
""",
"""\
                              const TopoDS_Edge&              RefEdge,
                              const TopoDS_Face&              theRefFace1,
                              const TopoDS_Face&              theRefFace2)
{
  NCollection_List<TopoDS_Shape> aRefEdges;
  if (!RefEdge.IsNull())
  {
    aRefEdges.Append(RefEdge);
  }
  Inter3D(F1, F2, L1, L2, Side, aRefEdges, theRefFace1, theRefFace2);
}

//=================================================================================================

void BRepOffset_Tool::Inter3D(const TopoDS_Face&                    F1,
                              const TopoDS_Face&                    F2,
                              NCollection_List<TopoDS_Shape>&       L1,
                              NCollection_List<TopoDS_Shape>&       L2,
                              const TopAbs_State                    Side,
                              const NCollection_List<TopoDS_Shape>& theRefEdges,
                              const TopoDS_Face&                    theRefFace1,
                              const TopoDS_Face&                    theRefFace2)
{

  // Check if the faces are planar and not trimmed - in this case
""",
            ),
            (
"""\
  //
  aPF.Perform();

  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> TrueEdges;
  if (!RefEdge.IsNull())
  {
""",
"""\
  //
  aPF.Perform();

  L1.Clear();
  L2.Clear();
  NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> aUsed;
  if (theRefEdges.IsEmpty())
  {
    AddSections(aPF, F1, F2, L1, L2, Side, TopoDS_Edge(), theRefFace1, theRefFace2, aUsed);
  }
  // The faces can meet along several edges, as a half cylinder lying on a plane does along two
  // lines: each of them has its own section.
  for (const TopoDS_Shape& aRefEdge : theRefEdges)
  {
    AddSections(aPF,
                F1,
                F2,
                L1,
                L2,
                Side,
                TopoDS::Edge(aRefEdge),
                theRefFace1,
                theRefFace2,
                aUsed);
  }
}

//=================================================================================================

static void AddSections(BOPAlgo_PaveFiller&             aPF,
                        const TopoDS_Face&              F1,
                        const TopoDS_Face&              F2,
                        NCollection_List<TopoDS_Shape>& theL1,
                        NCollection_List<TopoDS_Shape>& theL2,
                        const TopAbs_State              Side,
                        const TopoDS_Edge&              RefEdge,
                        const TopoDS_Face&              theRefFace1,
                        const TopoDS_Face&              theRefFace2,
                        NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher>& theUsed)
{
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> TrueEdges;
  if (!RefEdge.IsNull())
  {
""",
            ),
            (
"""\
  int                                       aNb  = aFFs.Length();
  int                                       i = 0, j = 0, k;
  // Store Result
  L1.Clear();
  L2.Clear();
  TopAbs_Orientation O1, O2;
  BRep_Builder       BB;
  //
  const occ::handle<IntTools_Context>& aContext = aPF.Context();
  //
""",
"""\
  int                                       aNb  = aFFs.Length();
  int                                       i = 0, j = 0, k;
  // Store Result
  NCollection_List<TopoDS_Shape> L1, L2;
  TopAbs_Orientation             O1, O2;
  BRep_Builder                   BB;
  //
  const occ::handle<IntTools_Context>& aContext = aPF.Context();
  //
""",
            ),
            (
"""\
          BB.UpdateEdge(anEdge, aC2d, F2, aTolEdge);
        }

        OrientSection(anEdge, F1, F2, O1, O2);
        if (Side == TopAbs_OUT)
        {
          O1 = TopAbs::Reverse(O1);
""",
"""\
          BB.UpdateEdge(anEdge, aC2d, F2, aTolEdge);
        }

        BRepOffset_Tool::OrientSection(anEdge, F1, F2, O1, O2);
        if (Side == TopAbs_OUT)
        {
          O1 = TopAbs::Reverse(O1);
""",
            ),
            (
"""\
      } // if closed
    } // if (!aV1.IsSame(aV2))
  } // if (L1.Extent() > 1 && (!isEl1 || !isEl2) && !theRefFace1.IsNull())

  if (L1.Extent() > 1 && (!isEl1 || !isEl2))
  {
""",
"""\
      } // if closed
    } // if (!aV1.IsSame(aV2))
  } // if (L1.Extent() > 1 && (!isEl1 || !isEl2) && !theRefFace1.IsNull())

  // Leave out what another reference edge took
  NCollection_List<TopoDS_Shape>::Iterator anIt1(L1), anIt2(L2);
  while (anIt1.More())
  {
    if (theUsed.Add(anIt1.Value()))
    {
      anIt1.Next();
      anIt2.Next();
    }
    else
    {
      TrueEdges.RemoveKey(anIt1.Value());
      L1.Remove(anIt1);
      L2.Remove(anIt2);
    }
  }

  if (L1.Extent() > 1 && (!isEl1 || !isEl2))
  {
""",
            ),
            (
"""\
#endif
        }

        OrientSection(anEdge, F1, F2, O1, O2);
        if (Side == TopAbs_OUT)
        {
          O1 = TopAbs::Reverse(O1);
""",
"""\
#endif
        }

        BRepOffset_Tool::OrientSection(anEdge, F1, F2, O1, O2);
        if (Side == TopAbs_OUT)
        {
          O1 = TopAbs::Reverse(O1);
""",
            ),
            (
"""\
      BRepLib::SameParameter(anEdge, aSameParTol, true);
    }
  }
}

//=================================================================================================
""",
"""\
      BRepLib::SameParameter(anEdge, aSameParTol, true);
    }
  }

  theL1.Append(L1);
  theL2.Append(L2);
}

//=================================================================================================
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Tool.hxx',
        '8bf8e4e1a06f155623294ac20e7e7fa7fc7816cb9f8ddfaa8c43986b212f74a1',
        '021949abdf8c7855f8688bcf13f0d5022c031905e915cdc161e4e9577da9d9d4',
        (
            (
"""\
                                      const TopoDS_Edge&              RefEdge,
                                      const TopoDS_Face&              RefFace1,
                                      const TopoDS_Face&              RefFace2);

  //! Find if the edges <Edges> of the face <F2> are on
  //! the face <F1>.
""",
"""\
                                      const TopoDS_Edge&              RefEdge,
                                      const TopoDS_Face&              RefFace1,
                                      const TopoDS_Face&              RefFace2);

  //! Computes the Section between <F1> and <F2> as above, keeping
  //! for each edge of <theRefEdges>, the edges shared by <theRefFace1>
  //! and <theRefFace2>, the section nearest to it. With no edge given
  //! the whole section is kept.
  Standard_EXPORT static void Inter3D(const TopoDS_Face&                    F1,
                                      const TopoDS_Face&                    F2,
                                      NCollection_List<TopoDS_Shape>&       LInt1,
                                      NCollection_List<TopoDS_Shape>&       LInt2,
                                      const TopAbs_State                    Side,
                                      const NCollection_List<TopoDS_Shape>& theRefEdges,
                                      const TopoDS_Face&                    theRefFace1,
                                      const TopoDS_Face&                    theRefFace2);

  //! Find if the edges <Edges> of the face <F2> are on
  //! the face <F1>.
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
        if actual == patched or actual in LATER_PATCHED_SHA256:
            print(f"Already patched: {path}")
            continue
        if actual != pristine:
            print(f"ERROR: unexpected source for {path}")
            print(f"  expected pristine: {pristine}")
            print(f"  or already patched: {patched}")
            print(f"  actual:            {actual}")
            print("  OCCT drifted — re-verify BRepOffset_Tool::Inter3D by hand and")
            print("  reseed the hashes in src/patches/patch_offset_faces_sharing_edges.py.")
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
        print("  Offset faces keep a section for each edge the faces share.")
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
