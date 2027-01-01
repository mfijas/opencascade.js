#!/usr/bin/env python3
"""Idempotently patch BRepOffset_Analyse, BRepOffset_Inter3d and
BRepOffset_MakeOffset — a solid with a shallow crease that ends on other faces
offsets with round edges (GeomAbs_Arc).

THE BUG (upstream OCCT, in the pinned b8f597c677):

BRepOffset_Analyse takes two faces that are not both planes for tangent up to
0.1 radian, and any two that carry a smoothness flag, as BRepSweep sets below
1e-3. TangentEdges, which decides whether the edges beside the crease go on into
each other, used the offset's own tolerance, about 2e-5. At the end of a crease
in between, the faces were smooth and the edges beside it were not, so no corner
was made and the offset failed: two planes at 0.05 degrees, a plane and a cone
at anything from 0.01 to 5.7.

THE FIX — BRepOffset_Analyse::TreatShallowCrease types the crease by what its
offset can be cut at, from how far apart the offset faces end along it, and
TangentEdges takes the edges beside a smooth crease for tangent as loosely as
its faces, where it is asked to. MakeOffset types the creases after
UpdateFaceOffset(), and Clear() clears the analysis. The nine GTests
Arc_ShallowCrease*, Arc_ConcaveCrease* and Arc_OffsetOfOneFace* go with it. Some
solids still fail shrinking by a few sizes of crease.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before, SHA256 after, (anchor, replacement)
# pairs applied in order, each anchor matching exactly once).
# The files as patch_offset_vertex_into_edge.py (Inter3d, MakeOffset) leaves
# them: run after that.
TARGETS = (
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Analyse.cxx',
        '94c63042cd60fb109fc5a450d9e26fab61a9d547688cfe328bbb04c5e57c78b5',
        'bd59d815a69f2d6d79212b3d1b1f0c498d1133fe0108ae4108efa1dc96fc5817',
        (
            (
"""\
    TangVec.Reverse();
  }
}

static bool CheckMixedContinuity(const TopoDS_Edge& theEdge,
                                 const TopoDS_Face& theFace1,
""",
"""\
    TangVec.Reverse();
  }
}

// The angle up to which ChFi3d::IsTangentFaces takes two faces for tangent.
static constexpr double THE_SHALLOW_ANGLE = 0.1;

// How far apart the parallels of two faces may end along an edge that is taken for smooth, if
// a round comes between them there.
static constexpr double THE_SMOOTH_GAP_ROUND = 0.001;
// The same where they overlap and are cut in a solid that grows: the rounds of the edges beside
// overlap there too, and cannot be trimmed where they do by less.
static constexpr double THE_SMOOTH_GAP_CUT = 0.005;
// What the depth two faces can be cut from is measured in. A tighter tolerance of the offset does
// not lower it: below these depths the cut fails at 1e-8 too. A looser one raises it only where a
// solid grows.
static constexpr double THE_CUT_TOLERANCE = 1.e-6;

static bool CheckMixedContinuity(const TopoDS_Edge& theEdge,
                                 const TopoDS_Face& theFace1,
""",
            ),
            (
"""\
    return;
  }
  myDone = true;
}

//=================================================================================================
""",
"""\
    return;
  }
  myDone = true;
}

//=================================================================================================

// Finds the least and the greatest sine of the angle between the faces along the edge, positive
// where the edge is convex. Returns false if the faces turn back on each other, or if there is
// no normal to measure it by.
static bool CreaseSines(const TopoDS_Edge& theEdge,
                        const TopoDS_Face& theFace1,
                        const TopoDS_Face& theFace2,
                        double&            theMin,
                        double&            theMax)
{
  double                          aFirst, aLast;
  const occ::handle<Geom2d_Curve> aC1 = BRep_Tool::CurveOnSurface(theEdge, theFace1, aFirst, aLast);
  const occ::handle<Geom2d_Curve> aC2 = BRep_Tool::CurveOnSurface(theEdge, theFace2, aFirst, aLast);
  if (aC1.IsNull() || aC2.IsNull() || BRep_Tool::Degenerated(theEdge))
  {
    return false;
  }
  const occ::handle<Geom_Surface> aS1 = BRep_Tool::Surface(theFace1);
  const occ::handle<Geom_Surface> aS2 = BRep_Tool::Surface(theFace2);
  const BRepAdaptor_Curve         aCurve(theEdge);
  const bool                      isTurned = (BRepTools::OriEdgeInFace(theEdge, theFace1) == TopAbs_REVERSED)
                        != (theFace1.Orientation() == TopAbs_REVERSED);

  auto aNormal = [](const occ::handle<Geom_Surface>& theSurf,
                    const gp_Pnt2d&                  theUV,
                    const TopAbs_Orientation         theOri) {
    gp_Pnt aP;
    gp_Vec aDU, aDV;
    theSurf->D1(theUV.X(), theUV.Y(), aP, aDU, aDV);
    const gp_Vec aN = aDU ^ aDV;
    return theOri == TopAbs_REVERSED ? -aN : aN;
  };

  theMin = RealLast();
  theMax = RealFirst();
  constexpr int aNbSamples = 11;
  for (int i = 0; i < aNbSamples; i++)
  {
    const double aPar = aFirst + (aLast - aFirst) * i / (aNbSamples - 1);
    gp_Vec       aN1  = aNormal(aS1, aC1->Value(aPar), theFace1.Orientation());
    gp_Vec       aN2  = aNormal(aS2, aC2->Value(aPar), theFace2.Orientation());
    gp_Vec       aT   = aCurve.DN(aPar, 1);
    if (aN1.Magnitude() <= gp::Resolution() || aN2.Magnitude() <= gp::Resolution()
        || aT.Magnitude() <= gp::Resolution())
    {
      continue; // the apex of a cone, say
    }
    aN1.Normalize();
    aN2.Normalize();
    aT.Normalize();
    if (aN1.Dot(aN2) <= 0.)
    {
      return false;
    }
    const double aSine = (aN1 ^ aN2).Dot(isTurned ? -aT : aT);
    theMin             = std::min(theMin, aSine);
    theMax             = std::max(theMax, aSine);
  }
  return theMin <= theMax;
}

//=================================================================================================

void BRepOffset_Analyse::TreatShallowCrease(const TopoDS_Edge& theEdge,
                                            const double       theOffset,
                                            const double       theTol)
{
  NCollection_List<BRepOffset_Interval>* aLI = myMapEdgeType.ChangeSeek(theEdge);
  if (!aLI || aLI->Extent() != 1 || !HasAncestor(theEdge) || Ancestors(theEdge).Extent() != 2)
  {
    return;
  }
  const ChFiDS_TypeOfConcavity aType    = aLI->First().Type();
  const ChFiDS_TypeOfConcavity aCutType = theOffset > 0. ? ChFiDS_Concave : ChFiDS_Convex;
  // A face that stays where it is has no gap to go by.
  if (theOffset == 0. || (aType != ChFiDS_Tangential && aType != aCutType))
  {
    return;
  }

  const TopoDS_Face& aF1  = TopoDS::Face(Ancestors(theEdge).First());
  const TopoDS_Face& aF2  = TopoDS::Face(Ancestors(theEdge).Last());
  double             aMin = 0., aMax = 0.;
  if (!CreaseSines(theEdge, aF1, aF2, aMin, aMax))
  {
    return;
  }
  const double aLargest = std::max(std::abs(aMin), std::abs(aMax));
  if (aLargest >= THE_SHALLOW_ANGLE)
  {
    return;
  }

  const double aGap     = std::abs(theOffset) * aLargest;
  const bool   isCut    = theOffset > 0. ? aMin < 0. : aMax > 0.;
  bool         isSmooth = false;
  if (!isCut)
  {
    isSmooth = aGap <= THE_SMOOTH_GAP_ROUND;
  }
  else
  {
    // How far the border of one parallel lies from the other. Two planes are cut from there on
    // where a solid shrinks, and need some more where it grows, for the rounds. Other faces are
    // smooth for as long as that works: up to about eight times the tolerance, cutting them
    // does not.
    const double aDepth     = aGap * aLargest / 2.;
    const bool   isOfPlanes = BRepAdaptor_Surface(aF1, false).GetType() == GeomAbs_Plane
                            && BRepAdaptor_Surface(aF2, false).GetType() == GeomAbs_Plane;
    if (theOffset > 0.)
    {
      isSmooth = aGap <= THE_SMOOTH_GAP_CUT
                 && (!isOfPlanes || aDepth <= 6. * std::max(theTol, THE_CUT_TOLERANCE));
    }
    else
    {
      isSmooth = aDepth <= (isOfPlanes ? 0.32 : 1.23) * THE_CUT_TOLERANCE;
    }
  }
  if (isSmooth)
  {
    aLI->First().Type(ChFiDS_Tangential);
  }
  else if (aType == ChFiDS_Tangential)
  {
    // An edge that is a crease along only a part of it, or one way here and the other way
    // there, stays smooth.
    const double aSinTol = std::abs(std::sin(myAngle));
    if (aMin > aSinTol)
    {
      aLI->First().Type(ChFiDS_Convex);
    }
    else if (aMax < -aSinTol)
    {
      aLI->First().Type(ChFiDS_Concave);
    }
  }
}

//=================================================================================================
""",
            ),
            (
"""\

//=================================================================================================

void BRepOffset_Analyse::TangentEdges(const TopoDS_Edge&              Edge,
                                      const TopoDS_Vertex&            Vertex,
                                      NCollection_List<TopoDS_Shape>& Edges) const
{
  gp_Vec V, VRef;

""",
"""\

//=================================================================================================

// Whether <theE1> and <theE2>, edges of one face, go on into each other across the end of a smooth
// edge at <theVertex>: each bounds another of the two faces that meet along it.
static bool IsAcrossSmoothEdge(const BRepOffset_Analyse& theAnalyse,
                               const TopoDS_Edge&        theE1,
                               const TopoDS_Edge&        theE2,
                               const TopoDS_Vertex&      theVertex)
{
  auto aBounds = [&theAnalyse](const TopoDS_Shape& theEdge, const TopoDS_Shape& theFace) {
    for (const TopoDS_Shape& aFace : theAnalyse.Ancestors(theEdge))
    {
      if (aFace.IsSame(theFace))
      {
        return true;
      }
    }
    return false;
  };

  bool isOneFace = false;
  for (const TopoDS_Shape& aFace : theAnalyse.Ancestors(theE1))
  {
    isOneFace = isOneFace || aBounds(theE2, aFace);
  }
  if (!isOneFace)
  {
    return false;
  }
  for (const TopoDS_Shape& anEdge : theAnalyse.Ancestors(theVertex))
  {
    if (anEdge.IsSame(theE1) || anEdge.IsSame(theE2))
    {
      continue;
    }
    const NCollection_List<BRepOffset_Interval>& aLI = theAnalyse.Type(TopoDS::Edge(anEdge));
    const NCollection_List<TopoDS_Shape>&        aLF = theAnalyse.Ancestors(anEdge);
    if (aLI.IsEmpty() || aLI.First().Type() != ChFiDS_Tangential || aLF.Extent() != 2)
    {
      continue;
    }
    if ((aBounds(theE1, aLF.First()) && aBounds(theE2, aLF.Last()))
        || (aBounds(theE1, aLF.Last()) && aBounds(theE2, aLF.First())))
    {
      return true;
    }
  }
  return false;
}

//=================================================================================================

void BRepOffset_Analyse::TangentEdges(const TopoDS_Edge&              Edge,
                                      const TopoDS_Vertex&            Vertex,
                                      NCollection_List<TopoDS_Shape>& Edges,
                                      const bool theAcrossSmooth) const
{
  gp_Vec V, VRef;

""",
            ),
            (
"""\
    {
      continue;
    }
    if (V.IsOpposite(VRef, myAngle))
    {
      Edges.Append(CurE);
    }
""",
"""\
    {
      continue;
    }
    if (V.IsOpposite(VRef, myAngle)
        || (theAcrossSmooth && V.IsOpposite(VRef, THE_SHALLOW_ANGLE)
            && IsAcrossSmoothEdge(*this, Edge, CurE, Vertex)))
    {
      Edges.Append(CurE);
    }
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Analyse.hxx',
        '6c82d49d07e1228ee877ce1aaa20b516bc0d5e0bd449d55ebb379c1f7e5761bb',
        'e0bcea9f14e093c13862e74fe1baa393ce6eb82cd322246cf3681da590955518',
        (
            (
"""\
                               const double                 theAngle,
                               const Message_ProgressRange& theRange = Message_ProgressRange());

public: //! @name Results
  //! Returns status of the algorithm
  bool IsDone() const { return myDone; }
""",
"""\
                               const double                 theAngle,
                               const Message_ProgressRange& theRange = Message_ProgressRange());

  //! Types the edge <theEdge> again, if its two faces meet at less than 0.1 rad, by how far apart
  //! their parallels at <theOffset> end along it: a smooth edge where that is next to nothing,
  //! a convex or a concave one where it is not. <theTol> is the tolerance of the offset.
  //! Perform() does not know the offset, and takes any two faces that are not both planes for
  //! smooth up to that angle.
  Standard_EXPORT void TreatShallowCrease(const TopoDS_Edge& theEdge,
                                          const double       theOffset,
                                          const double       theTol);

public: //! @name Results
  //! Returns status of the algorithm
  bool IsDone() const { return myDone; }
""",
            ),
            (
"""\
                             NCollection_List<TopoDS_Shape>& theL) const;

  //! set in <Edges> all the Edges of <Shape> which are
  //! tangent to <Edge> at the vertex <Vertex>.
  Standard_EXPORT void TangentEdges(const TopoDS_Edge&              theEdge,
                                    const TopoDS_Vertex&            theVertex,
                                    NCollection_List<TopoDS_Shape>& theEdges) const;

  //! Checks if the given shape has ancestors
  bool HasAncestor(const TopoDS_Shape& theS) const { return myAncestors.Contains(theS); }
""",
"""\
                             NCollection_List<TopoDS_Shape>& theL) const;

  //! set in <Edges> all the Edges of <Shape> which are
  //! tangent to <Edge> at the vertex <Vertex>. With <theAcrossSmooth>, two edges of one face that
  //! go on into each other across the end of a smooth edge are tangent as loosely as the faces
  //! along that edge are.
  Standard_EXPORT void TangentEdges(const TopoDS_Edge&              theEdge,
                                    const TopoDS_Vertex&            theVertex,
                                    NCollection_List<TopoDS_Shape>& theEdges,
                                    const bool theAcrossSmooth = false) const;

  //! Checks if the given shape has ancestors
  bool HasAncestor(const TopoDS_Shape& theS) const { return myAncestors.Contains(theS); }
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Inter3d.cxx',
        '9405fce7bc5a9922cc98d7d3cb2d4a6be9115a1138b2b2e50258a7c398cc985f',
        'a993706d57ec9a14400ffb7f7b0daac0684138ac95d9c407666d27393fb4fad3',
        (
            (
"""\
          //-----------------------------
          const NCollection_List<TopoDS_Shape>& Anc = Analyse.Ancestors(V[i]);
          NCollection_List<TopoDS_Shape>        TangOnV;
          Analyse.TangentEdges(E1, V[i], TangOnV);
          NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> MTEV;
          for (it.Initialize(TangOnV); it.More(); it.Next())
          {
""",
"""\
          //-----------------------------
          const NCollection_List<TopoDS_Shape>& Anc = Analyse.Ancestors(V[i]);
          NCollection_List<TopoDS_Shape>        TangOnV;
          Analyse.TangentEdges(E1, V[i], TangOnV, true);
          NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> MTEV;
          for (it.Initialize(TangOnV); it.More(); it.Next())
          {
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_MakeOffset.cxx',
        'b4cfe7096daa94722b68e47e7add35d245885b10cfc3423ae3a77ce9f98ff378',
        'c3ef9cb36e83989e806bb9ff82d20b470be5e8736facc08fd178e3cbba4fdb50',
        (
            (
"""\
  myFaceOffset.Clear();
  myEdgeIntEdges.Clear();
  myAsDes->Clear();
  myDone = false;
  myGenerated.Clear();
  myResMap.Clear();
""",
"""\
  myFaceOffset.Clear();
  myEdgeIntEdges.Clear();
  myAsDes->Clear();
  myAnalyse.Clear();
  myDone = false;
  myGenerated.Clear();
  myResMap.Clear();
""",
            ),
            (
"""\

  if (myJoin == GeomAbs_Arc)
  {
    BuildOffsetByArc(aPS.Next(aSteps(PIOperation_BuildOffsetBy)));
  }
  else if (myJoin == GeomAbs_Intersection)
""",
"""\

  if (myJoin == GeomAbs_Arc)
  {
    // After UpdateFaceOffset(), which spreads the offsets of faces over smooth edges
    for (anEExp.ReInit(); anEExp.More(); anEExp.Next())
    {
      const TopoDS_Edge& anE = TopoDS::Edge(anEExp.Current());
      if (myAnalyse.Ancestors(anE).Extent() != 2)
      {
        continue;
      }
      const TopoDS_Shape& aF1       = myAnalyse.Ancestors(anE).First();
      const TopoDS_Shape& aF2       = myAnalyse.Ancestors(anE).Last();
      const double        anOffset1 = myFaceOffset.IsBound(aF1) ? myFaceOffset(aF1) : myOffset;
      const double        anOffset2 = myFaceOffset.IsBound(aF2) ? myFaceOffset(aF2) : myOffset;
      if (anOffset1 == anOffset2)
      {
        myAnalyse.TreatShallowCrease(anE, anOffset1, myTol);
      }
    }
    BuildOffsetByArc(aPS.Next(aSteps(PIOperation_BuildOffsetBy)));
  }
  else if (myJoin == GeomAbs_Intersection)
""",
            ),
            (
"""\
          TopoDS_Vertex V1f, V1l;
          TopExp::Vertices(E, V1f, V1l);
          NCollection_List<TopoDS_Shape> TangE;
          myAnalyse.TangentEdges(E, V1f, TangE);
          // find if the pipe on the tangent edges are soon created.
          NCollection_List<TopoDS_Shape>::Iterator itl(TangE);
          bool                                     Find = false;
""",
"""\
          TopoDS_Vertex V1f, V1l;
          TopExp::Vertices(E, V1f, V1l);
          NCollection_List<TopoDS_Shape> TangE;
          myAnalyse.TangentEdges(E, V1f, TangE, true);
          // find if the pipe on the tangent edges are soon created.
          NCollection_List<TopoDS_Shape>::Iterator itl(TangE);
          bool                                     Find = false;
""",
            ),
            (
"""\
            }
          }
          TangE.Clear();
          myAnalyse.TangentEdges(E, V1l, TangE);
          // find if the pipe on the tangent edges are soon created.
          itl.Initialize(TangE);
          Find = false;
""",
"""\
            }
          }
          TangE.Clear();
          myAnalyse.TangentEdges(E, V1l, TangE, true);
          // find if the pipe on the tangent edges are soon created.
          itl.Initialize(TangE);
          Find = false;
""",
            ),
            (
"""\
      if (LV.Extent() == 1)
      {
        NCollection_List<TopoDS_Shape> LEdTg;
        myAnalyse.TangentEdges(TopoDS::Edge(Root1), TopoDS::Vertex(LV.First()), LEdTg);
        NCollection_List<TopoDS_Shape>::Iterator it(LEdTg);
        for (; it.More(); it.Next())
        {
""",
"""\
      if (LV.Extent() == 1)
      {
        NCollection_List<TopoDS_Shape> LEdTg;
        myAnalyse.TangentEdges(TopoDS::Edge(Root1), TopoDS::Vertex(LV.First()), LEdTg, true);
        NCollection_List<TopoDS_Shape>::Iterator it(LEdTg);
        for (; it.More(); it.Next())
        {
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
            print("  OCCT drifted — re-verify TreatShallowCrease and its callers by hand and")
            print("  reseed the hashes in src/patches/patch_offset_shallow_crease.py.")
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
        print("  Solids with a shallow crease that ends on other faces offset.")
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
