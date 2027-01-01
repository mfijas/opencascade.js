#!/usr/bin/env python3
"""Idempotently patch BRepOffset_Inter3d and BRepOffset_MakeOffset — the edge
the offset puts between two faces that touch in a corner only is made on curved
solids too, and runs the right way.

THE BUG (upstream OCCT, in the pinned b8f597c677):

Where four faces meet in a corner, two of them touch there only, and the offset
with the sharp join (GeomAbs_Intersection) can put an edge between them.
BRepOffset_Inter3d::ConnexIntByInt looked for that edge on solids with flat
faces alone, and then always ran it as at a concave corner, so the loop lost it
at the others. A box with a cylinder on its side that sticks out past the
side's edge became a thick solid with the cylinder left solid, and valid:
12,687.94 mm3 for 8,864.60 (solidcore's case 1494).

THE FIX — the edge is made at every corner of four sharp edges
(IsVertexOfFourFaces), and BuildOffsetByInter runs it, and the vertices it ends
in, the way the outline of the original face passes the corner
(OrientEdgesFromVertices). The GTests ThickSolid_CylinderPastEdgeOfSide and
ThickSolid_BoxPastEdgeOfSide fail without it. A cylinder whose seam ends in the
corner, or up to a wall's thickness inside it, still fails.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before, SHA256 after, (anchor, replacement)
# pairs applied in order, each anchor matching exactly once).
# The files as patch_offset_faces_sharing_edges.py (Inter3d) and
# patch_offset_mapsf_order.py (MakeOffset) leave them: run after those.
# A file once patch_offset_shallow_crease.py has run on top of this one, also
# "already patched" here.
LATER_PATCHED_SHA256 = (
    "a993706d57ec9a14400ffb7f7b0daac0684138ac95d9c407666d27393fb4fad3",
    "c3ef9cb36e83989e806bb9ff82d20b470be5e8736facc08fd178e3cbba4fdb50",
)

TARGETS = (
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Inter3d.cxx',
        'f9f9347d0fc35097ea6272c1f606dc36cb64c7338c944e3b26071314eae9d8c8',
        '9405fce7bc5a9922cc98d7d3cb2d4a6be9115a1138b2b2e50258a7c398cc985f',
        (
            (
"""\
}

//=================================================================================================

void BRepOffset_Inter3d::ConnexIntByInt(
  const TopoDS_Shape&                                                                  SI,
  const NCollection_DataMap<TopoDS_Shape, BRepOffset_Offset, TopTools_ShapeMapHasher>& MapSF,
  const BRepOffset_Analyse&                                                            Analyse,
""",
"""\
}

//=================================================================================================

//! Returns true if four sharp edges and four faces meet in <theV>, so that the offset may
//! replace it by an edge between the offsets of two faces that touch in the vertex only.
static bool IsVertexOfFourFaces(const TopoDS_Shape&                   theV,
                                const NCollection_List<TopoDS_Shape>& theLF,
                                const BRepOffset_Analyse&             theAnalyse)
{
  if (theLF.Extent() != 4)
  {
    return false;
  }
  NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> aME;
  for (NCollection_List<TopoDS_Shape>::Iterator itE(theAnalyse.Ancestors(theV)); itE.More();
       itE.Next())
  {
    const TopoDS_Edge& aE = TopoDS::Edge(itE.Value());
    if (!aME.Add(aE))
    {
      continue;
    }
    const NCollection_List<BRepOffset_Interval>& aLI = theAnalyse.Type(aE);
    if (theAnalyse.Ancestors(aE).Extent() != 2 || aLI.Extent() != 1
        || (aLI.First().Type() != ChFiDS_Convex && aLI.First().Type() != ChFiDS_Concave))
    {
      return false;
    }
  }
  return aME.Extent() == 4;
}

//=================================================================================================

void BRepOffset_Inter3d::ConnexIntByInt(
  const TopoDS_Shape&                                                                  SI,
  const NCollection_DataMap<TopoDS_Shape, BRepOffset_Offset, TopTools_ShapeMapHasher>& MapSF,
  const BRepOffset_Analyse&                                                            Analyse,
""",
            ),
            (
"""\
  //
  TopExp::MapShapes(SI, TopAbs_EDGE, VEmap);
  // Take the vertices for treatment
  Message_ProgressScope aPSOuter(theRange, nullptr, 10);
  if (bIsPlanar)
  {
    aNb = VEmap.Extent();
    for (i = 1; i <= aNb; ++i)
    {
      const TopoDS_Edge& aE    = TopoDS::Edge(VEmap(i));
      TopoDS_Shape       aFGen = Analyse.Generated(aE);
""",
"""\
  //
  TopExp::MapShapes(SI, TopAbs_EDGE, VEmap);
  // Take the vertices for treatment
  Message_ProgressScope aPSOuter(theRange, nullptr, 10);
  aNb = VEmap.Extent();
  if (bIsPlanar)
  {
    for (i = 1; i <= aNb; ++i)
    {
      const TopoDS_Edge& aE    = TopoDS::Edge(VEmap(i));
      TopoDS_Shape       aFGen = Analyse.Generated(aE);
""",
            ),
            (
"""\
      {
        TopExp::MapShapes(aFGen, TopAbs_EDGE, VEmap);
      }
    }

    // Add vertices for treatment
    TopExp::MapShapes(SI, TopAbs_VERTEX, VEmap);

    for (NCollection_List<TopoDS_Shape>::Iterator itNF(Analyse.NewFaces()); itNF.More();
         itNF.Next())
    {
      TopExp::MapShapes(itNF.Value(), TopAbs_VERTEX, VEmap);
""",
"""\
      {
        TopExp::MapShapes(aFGen, TopAbs_EDGE, VEmap);
      }
    }
  }

  // Add vertices for treatment
  TopExp::MapShapes(SI, TopAbs_VERTEX, VEmap);
  if (bIsPlanar)
  {
    for (NCollection_List<TopoDS_Shape>::Iterator itNF(Analyse.NewFaces()); itNF.More();
         itNF.Next())
    {
      TopExp::MapShapes(itNF.Value(), TopAbs_VERTEX, VEmap);
""",
            ),
            (
"""\
    aDMVLF1, aDMVLF2, aDMIntFF;
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    aDMIntE;
  //
  if (bIsPlanar)
  {
    // Find internal edges in the faces to skip them while preparing faces
    // for intersection through vertices
    NCollection_DataMap<TopoDS_Shape,
""",
"""\
    aDMVLF1, aDMVLF2, aDMIntFF;
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
    aDMIntE;
  //
  {
    // Find internal edges in the faces to skip them while preparing faces
    // for intersection through vertices
    NCollection_DataMap<TopoDS_Shape,
""",
            ),
            (
"""\
          }
        }
      }

      if (aLF.Extent() < 2)
      {
        continue;
      }

""",
"""\
          }
        }
      }

      if (aLF.Extent() < 2 || (!bIsPlanar && !IsVertexOfFourFaces(aS, aLF, Analyse)))
      {
        continue;
      }

""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_MakeOffset.cxx',
        'fa99530c1985357f1d3585520cb0a04887fb6932f31a15563bee501ae3696a81',
        'b4cfe7096daa94722b68e47e7add35d245885b10cfc3423ae3a77ce9f98ff378',
        (
            (
"""\
                                         const double                            theVParam,
                                         const occ::handle<Geom_Surface>&        theSurf,
                                         const NCollection_DynamicArray<gp_Pnt>& theBadPoints);

//---------------------------------------------------------------------
static void UpdateTolerance(
  TopoDS_Shape&                                                        theShape,
  const NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>& theFaces,
""",
"""\
                                         const double                            theVParam,
                                         const occ::handle<Geom_Surface>&        theSurf,
                                         const NCollection_DynamicArray<gp_Pnt>& theBadPoints);

//! Finds the edges of the offset face <theFO> built for <theE>, an edge or a vertex of the face
//! that <theOF> offsets.
static void OffsetEdgesOf(
  const TopoDS_Shape&                                                                  theE,
  const BRepOffset_Offset&                                                             theOF,
  const TopoDS_Shape&                                                                  theFO,
  const NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>&      theMES,
  const NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>&      theBuild,
  const occ::handle<BRepAlgo_AsDes>&                                                   theAsDes,
  NCollection_List<TopoDS_Shape>&                                                      theLE)
{
  TopoDS_Shape aImage;
  if (theBuild.IsBound(theE))
  {
    aImage = theBuild(theE);
  }
  else
  {
    aImage = theOF.Generated(theE);
    if (theMES.IsBound(aImage))
    {
      aImage = theMES(aImage);
    }
  }
  NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> aMImage;
  for (TopExp_Explorer aExp(aImage, TopAbs_EDGE); aExp.More(); aExp.Next())
  {
    aMImage.Add(aExp.Current());
  }
  for (NCollection_List<TopoDS_Shape>::Iterator it(theAsDes->Descendant(theFO)); it.More();
       it.Next())
  {
    if (aMImage.Contains(it.Value()))
    {
      theLE.Append(it.Value());
    }
  }
}

//! Finds the vertex shared by two edges, the closest one to <theP>.
static TopoDS_Vertex SharedVertex(const TopoDS_Shape&                theE1,
                                  const TopoDS_Shape&                theE2,
                                  const gp_Pnt&                      theP,
                                  const occ::handle<BRepAlgo_AsDes>& theAsDes)
{
  TopoDS_Vertex aRes;
  double        aDMin = RealLast();
  for (NCollection_List<TopoDS_Shape>::Iterator it1(theAsDes->Descendant(theE1)); it1.More();
       it1.Next())
  {
    for (NCollection_List<TopoDS_Shape>::Iterator it2(theAsDes->Descendant(theE2)); it2.More();
         it2.Next())
    {
      if (it1.Value().IsSame(it2.Value()))
      {
        const double aD = BRep_Tool::Pnt(TopoDS::Vertex(it1.Value())).SquareDistance(theP);
        if (aD < aDMin)
        {
          aDMin = aD;
          aRes  = TopoDS::Vertex(it1.Value());
        }
      }
    }
  }
  return aRes;
}

//! Gives the vertex the orientation <theOr> on the edge.
static void OrientVertexOnEdge(const TopoDS_Shape&                theE,
                               const TopoDS_Shape&                theV,
                               const TopAbs_Orientation           theOr,
                               const occ::handle<BRepAlgo_AsDes>& theAsDes)
{
  for (NCollection_List<TopoDS_Shape>::Iterator it(theAsDes->ChangeDescendant(theE)); it.More();
       it.Next())
  {
    if (it.Value().IsSame(theV))
    {
      it.ChangeValue().Orientation(theOr);
    }
  }
}

//! Returns the direction of the oriented edge in its vertex.
static bool DirectionInVertex(const TopoDS_Shape& theE, const TopoDS_Vertex& theV, gp_Vec& theDir)
{
  const TopoDS_Edge& aE = TopoDS::Edge(theE);
  double             aT;
  if (BRep_Tool::Degenerated(aE)
      || !BRep_Tool::Parameter(TopoDS::Vertex(theV.Oriented(TopAbs_INTERNAL)), aE, aT))
  {
    return false;
  }
  gp_Pnt aP;
  BRepAdaptor_Curve(aE).D1(aT, aP, theDir);
  if (theDir.SquareMagnitude() < gp::Resolution())
  {
    return false;
  }
  if (aE.Orientation() == TopAbs_REVERSED)
  {
    theDir.Reverse();
  }
  return true;
}

//! The offset may replace a vertex, in which two faces touch without a shared edge, by an edge
//! between the offsets of these faces. In each of them it joins the offsets of the two edges
//! which meet in the vertex: orients it, and the vertices it ends in, the way the contour of
//! the initial face passes the vertex. The intersection doesn't know this way, as it depends on
//! which of the other faces in the vertex goes further.
static void OrientEdgesFromVertices(
  const NCollection_List<TopoDS_Shape>&                                                theLF,
  const NCollection_DataMap<TopoDS_Shape, BRepOffset_Offset, TopTools_ShapeMapHasher>& theMapSF,
  const NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>&      theMES,
  const NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>&      theBuild,
  const occ::handle<BRepAlgo_AsDes>&                                                   theAsDes)
{
  for (NCollection_List<TopoDS_Shape>::Iterator itF(theLF); itF.More(); itF.Next())
  {
    const TopoDS_Shape       aF  = itF.Value().Oriented(TopAbs_FORWARD);
    const BRepOffset_Offset& aOF = theMapSF(itF.Value());
    TopoDS_Shape             aFO = aOF.Face();
    if (theMES.IsBound(aFO))
    {
      aFO = theMES(aFO);
    }
    //
    NCollection_IndexedDataMap<TopoDS_Shape,
                               NCollection_List<TopoDS_Shape>,
                               TopTools_ShapeMapHasher>
      aDMVE;
    TopExp::MapShapesAndAncestors(aF, TopAbs_VERTEX, TopAbs_EDGE, aDMVE);
    for (int i = 1; i <= aDMVE.Extent(); ++i)
    {
      const TopoDS_Vertex& aV = TopoDS::Vertex(aDMVE.FindKey(i));
      if (!theBuild.IsBound(aV) || aDMVE(i).Extent() != 2)
      {
        continue;
      }
      // the edge of the contour that ends in the vertex, and the one that starts there
      TopoDS_Shape aEIn, aEOut;
      for (NCollection_List<TopoDS_Shape>::Iterator itE(aDMVE(i)); itE.More(); itE.Next())
      {
        TopoDS_Vertex aV1, aV2;
        TopExp::Vertices(TopoDS::Edge(itE.Value()), aV1, aV2, true);
        if (aV1.IsSame(aV2))
        {
          continue;
        }
        (aV2.IsSame(aV) ? aEIn : aEOut) = itE.Value();
      }
      if (aEIn.IsNull() || aEOut.IsNull())
      {
        continue;
      }
      NCollection_List<TopoDS_Shape> aLIn, aLOut, aLNew;
      OffsetEdgesOf(aEIn, aOF, aFO, theMES, theBuild, theAsDes, aLIn);
      OffsetEdgesOf(aEOut, aOF, aFO, theMES, theBuild, theAsDes, aLOut);
      OffsetEdgesOf(aV, aOF, aFO, theMES, theBuild, theAsDes, aLNew);
      //
      // the edge that joins the two closest to the vertex
      const gp_Pnt  aP    = BRep_Tool::Pnt(aV);
      double        aDMin = RealLast();
      TopoDS_Shape  aNew, aIn, aOut;
      TopoDS_Vertex aVIn, aVOut;
      for (NCollection_List<TopoDS_Shape>::Iterator itN(aLNew); itN.More(); itN.Next())
      {
        for (NCollection_List<TopoDS_Shape>::Iterator it1(aLIn); it1.More(); it1.Next())
        {
          const TopoDS_Vertex aVx1 = SharedVertex(itN.Value(), it1.Value(), aP, theAsDes);
          if (aVx1.IsNull() || itN.Value().IsSame(it1.Value()))
          {
            continue;
          }
          for (NCollection_List<TopoDS_Shape>::Iterator it2(aLOut); it2.More(); it2.Next())
          {
            const TopoDS_Vertex aVx2 = SharedVertex(itN.Value(), it2.Value(), aP, theAsDes);
            if (aVx2.IsNull() || itN.Value().IsSame(it2.Value()) || aVx1.IsSame(aVx2)
                || it1.Value().IsSame(it2.Value()))
            {
              continue;
            }
            const double aD =
              BRep_Tool::Pnt(aVx1).Distance(aP) + BRep_Tool::Pnt(aVx2).Distance(aP);
            if (aD < aDMin)
            {
              aDMin = aD;
              aNew  = itN.Value();
              aIn   = it1.Value();
              aOut  = it2.Value();
              aVIn  = aVx1;
              aVOut = aVx2;
            }
          }
        }
      }
      if (aNew.IsNull() || BRep_Tool::IsClosed(TopoDS::Edge(aNew)))
      {
        continue;
      }
      // the contour of the offset face may go the other way than the one of the initial face
      gp_Vec aD1, aD2;
      if (!DirectionInVertex(aEIn, aV, aD1) || !DirectionInVertex(aIn, aVIn, aD2))
      {
        continue;
      }
      if (aD1.Dot(aD2) < 0.)
      {
        std::swap(aIn, aOut);
        std::swap(aVIn, aVOut);
      }
      double aT1, aT2;
      if (!BRep_Tool::Parameter(TopoDS::Vertex(aVIn.Oriented(TopAbs_INTERNAL)),
                                TopoDS::Edge(aNew),
                                aT1)
          || !BRep_Tool::Parameter(TopoDS::Vertex(aVOut.Oriented(TopAbs_INTERNAL)),
                                   TopoDS::Edge(aNew),
                                   aT2))
      {
        continue;
      }
      const bool isForward = aT1 < aT2;
      for (NCollection_List<TopoDS_Shape>::Iterator itE(theAsDes->ChangeDescendant(aFO));
           itE.More();
           itE.Next())
      {
        if (itE.Value().IsSame(aNew))
        {
          itE.ChangeValue().Orientation(isForward ? TopAbs_FORWARD : TopAbs_REVERSED);
        }
      }
      OrientVertexOnEdge(aNew, aVIn, isForward ? TopAbs_FORWARD : TopAbs_REVERSED, theAsDes);
      OrientVertexOnEdge(aNew, aVOut, isForward ? TopAbs_REVERSED : TopAbs_FORWARD, theAsDes);
      OrientVertexOnEdge(aIn, aVIn, TopAbs::Reverse(aIn.Orientation()), theAsDes);
      OrientVertexOnEdge(aOut, aVOut, aOut.Orientation(), theAsDes);
    }
  }
}

//---------------------------------------------------------------------
static void UpdateTolerance(
  TopoDS_Shape&                                                        theShape,
  const NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>& theFaces,
""",
            ),
            (
"""\
                                aPS2dCaps.Next());
  }
  //
  BRepOffset_Inter2d::FuseVertices(aDMVV, AsDes, myImageVV);
  //-------------------------------
  // Unwinding of extended Faces.
  //-------------------------------
  //
""",
"""\
                                aPS2dCaps.Next());
  }
  //
  BRepOffset_Inter2d::FuseVertices(aDMVV, AsDes, myImageVV);
  // The mode excluded here makes its faces from splits (BuildSplitsOfExtendedFaces below), not
  // from the contours the orientation is for.
  if (!((myJoin == GeomAbs_Intersection) && myInter && myIsPlanar))
  {
    OrientEdgesFromVertices(aLFaces, MapSF, MES, Build, AsDes);
  }
  //-------------------------------
  // Unwinding of extended Faces.
  //-------------------------------
  //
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
            print("  OCCT drifted — re-verify ConnexIntByInt and BuildOffsetByInter by hand and")
            print("  reseed the hashes in src/patches/patch_offset_vertex_into_edge.py.")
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
        print("  Offset faces that touch in a corner only get their edge on curved solids.")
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
