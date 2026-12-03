#!/usr/bin/env python3
"""Idempotently patch BRepMesh_FaceChecker and BRepMesh_ModelHealer — a face
whose wire folds where two edges meet at a zero angle gets meshed, by
refining the edge whose chord passes beyond the other's polygon.

THE BUG (upstream OCCT, in the pinned b8f597c677 and in master 4dbfdcc448,
the same since the 2017 data-model revision, 0026106):

Where two edges of a face meet at a zero angle (a sphere's sections by a
plane and by a cylinder tangent to that plane, where a fillet's dip shows a
ball), the chord of one edge can pass beyond the polygon of the other near
the corner: the wire's 2D polygon folds. BRepMesh_Delaun then finds no
domain and the face gets no triangles (IMeshData_Failure); in a shape, the
faces around it keep the edges' nodes, so the mesh is open. shkeetz's
rubiks-cube Corners exported with 55 open edges per solid at 0.01 / 0.1 rad.

BRepMesh_FaceChecker takes such a crossing for noise of the discretization:
- near-tangent segments (under 5 degrees) are skipped, and the test compares
  directed segments, so a fold is seen or not by the direction its pcurves
  are stored in;
- a crossing that closes a loop under pi * (2 * deflection)^2, in raw UV
  units, is skipped too.
Even when it is reported, the healer refines both edges by the same factor,
which keeps the ratio of their chords near the corner that decides the fold.

THE FIX — both tests still skip crossings within one edge and crossings
between wires. A crossing between two edges of one wire is a fold: the
checker reports it apart from intersections (GetFoldingEdges), naming only
the edge with the longer crossing segment, and the healer refines it with
the others. A fold left after refinement is meshed as it is, as before:
only intersections mark a face SelfIntersectingWire and Failure.

Native results on 8.0.1: the 2357 dataset B-reps meshed at 1/1000 and 1/200
of their size give the same mesh in 2343; 9 that failed as
self-intersecting no longer do; 2 badly meshed with both versions change.
The 538 DRAW cases that mesh outside tests/mesh are unchanged. New GTest
BRepMesh_IncrementalMeshTest.SpherePatchWithZeroAngleCorners_IsMeshedWatertight.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before, SHA256 after, (anchor, replacement)
# pairs applied in order, each anchor matching exactly once).
# All files are pristine (OCCT b8f597c677).
TARGETS = (
    (
        'src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_FaceChecker.hxx',
        'f5f4dfcf6c78c1196684b3c22a89cc28ebed5e699ed3264adb99381e7eb82498',
        '87b8b2fda8a593d00ec3227fc97ea2cdf543b68d7c20391a06ea624022229d43',
        (
            (
"""\
    return myIntersectingEdges;
  }

  //! Checks wire with the given index for intersection with others.
  void operator()(const int theWireIndex) const { perform(theWireIndex); }

""",
"""\
    return myIntersectingEdges;
  }

  //! Returns edges to refine where the wire folds between two edges: a crossing
  //! that is near-tangent or closes a small loop, as where edges meet at a zero
  //! angle. A fold does not make the wire self-intersecting.
  const Handle(IMeshData::MapOfIEdgePtr)& GetFoldingEdges() const { return myFoldingEdges; }

  //! Checks wire with the given index for intersection with others.
  void operator()(const int theWireIndex) const { perform(theWireIndex); }

""",
            ),
            (
"""\
  occ::handle<ArrayOfSegments>      myWiresSegments;
  occ::handle<ArrayOfBndBoxTree>    myWiresBndBoxTree;
  occ::handle<ArrayOfMapOfIEdgePtr> myWiresIntersectingEdges;
  Handle(IMeshData::MapOfIEdgePtr)  myIntersectingEdges;
};

#endif
""",
"""\
  occ::handle<ArrayOfSegments>      myWiresSegments;
  occ::handle<ArrayOfBndBoxTree>    myWiresBndBoxTree;
  occ::handle<ArrayOfMapOfIEdgePtr> myWiresIntersectingEdges;
  occ::handle<ArrayOfMapOfIEdgePtr> myWiresFoldingEdges;
  Handle(IMeshData::MapOfIEdgePtr)  myIntersectingEdges;
  Handle(IMeshData::MapOfIEdgePtr)  myFoldingEdges;
};

#endif
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_FaceChecker.cxx',
        '65bb5e3daf348e93726c5893489729b58448c1e9bf005eae2b17358c8304e520',
        'd69726685f9ba2de1b5312f16e73cc5a8e561197702e3b02aba0f539c8fbfa66',
        (
            (
"""\
      : myMaxLoopSize(M_PI * theTolerance * theTolerance),
        mySelfSegmentIndex(-1),
        mySegment(nullptr),
        myIndices(256, new NCollection_IncAllocator(IMeshData::MEMORY_BLOCK_SIZE_HUGE))
  {
  }

""",
"""\
      : myMaxLoopSize(M_PI * theTolerance * theTolerance),
        mySelfSegmentIndex(-1),
        mySegment(nullptr),
        myIndices(256, new NCollection_IncAllocator(IMeshData::MEMORY_BLOCK_SIZE_HUGE)),
        myFoldIndices(16, new NCollection_IncAllocator(IMeshData::MEMORY_BLOCK_SIZE_HUGE))
  {
  }

""",
            ),
            (
"""\
  void Reset(const BRepMesh_FaceChecker::Segment* theSegment, const int theSelfSegmentIndex)
  {
    myIndices.Clear();

    mySelfSegmentIndex = theSelfSegmentIndex;
    mySegment          = theSegment;
""",
"""\
  void Reset(const BRepMesh_FaceChecker::Segment* theSegment, const int theSelfSegmentIndex)
  {
    myIndices.Clear();
    myFoldIndices.Clear();

    mySelfSegmentIndex = theSelfSegmentIndex;
    mySegment          = theSegment;
""",
            ),
            (
"""\

    if (aIntStatus == BRepMesh_GeomTool::Cross)
    {
      const double aAngle = gp_Vec2d(mySegment->Point1->XY(), mySegment->Point2->XY())
                              .Angle(gp_Vec2d(aSegment.Point1->XY(), aSegment.Point2->XY()));

      if (std::abs(aAngle) < MaxTangentAngle)
      {
        return false;
      }

      if (mySelfSegmentIndex != -1)
      {
        gp_XY        aPrevVec;
        double       aSumS   = 0.;
        const gp_XY& aRefPnt = aIntPnt.Coord();
        for (int i = mySelfSegmentIndex; i < theSegmentIndex; ++i)
        {
          const BRepMesh_FaceChecker::Segment& aCurrSegment = mySegments->Value(i);
          gp_XY                                aCurVec      = aCurrSegment.Point2->XY() - aRefPnt;

          if (aCurVec.SquareModulus() < gp::Resolution())
          {
            continue;
          }

          if (aPrevVec.SquareModulus() > gp::Resolution())
          {
            aSumS += aPrevVec ^ aCurVec;
          }

          aPrevVec = aCurVec;
        }

        if (std::abs(aSumS / 2.) < myMaxLoopSize)
        {
          return false;
        }
      }

      myIndices.Append(theSegmentIndex);
""",
"""\

    if (aIntStatus == BRepMesh_GeomTool::Cross)
    {
      // A near-tangent crossing or a small loop within one edge is noise of
      // its discretization. Between two edges of a wire it is a fold,
      // typically where they meet at a zero angle: the chord of one passes
      // beyond the polygon of the other, and the face cannot be triangulated.
      if (isNoise(aSegment, theSegmentIndex, aIntPnt))
      {
        if (mySelfSegmentIndex == -1 || aSegment.EdgePtr == mySegment->EdgePtr)
        {
          return false;
        }

        myFoldIndices.Append(theSegmentIndex);
        return true;
      }

      myIndices.Append(theSegmentIndex);
""",
            ),
            (
"""\
  //! Returns indices of intersecting segments.
  const IMeshData::VectorOfInteger& Indices() const { return myIndices; }

private:
  double                                 myMaxLoopSize;
  int                                    mySelfSegmentIndex;
""",
"""\
  //! Returns indices of intersecting segments.
  const IMeshData::VectorOfInteger& Indices() const { return myIndices; }

  //! Returns indices of segments of other edges that fold with the current one.
  const IMeshData::VectorOfInteger& FoldIndices() const { return myFoldIndices; }

private:
  //! Returns true if the crossing of the current segment with the given one is
  //! near-tangent or closes a loop smaller than the tolerance.
  bool isNoise(const BRepMesh_FaceChecker::Segment& theSegment,
               const int                            theSegmentIndex,
               const gp_Pnt2d&                      theIntPnt) const
  {
    const double aAngle = gp_Vec2d(mySegment->Point1->XY(), mySegment->Point2->XY())
                            .Angle(gp_Vec2d(theSegment.Point1->XY(), theSegment.Point2->XY()));

    if (std::abs(aAngle) < MaxTangentAngle)
    {
      return true;
    }

    if (mySelfSegmentIndex == -1)
    {
      return false;
    }

    gp_XY        aPrevVec;
    double       aSumS   = 0.;
    const gp_XY& aRefPnt = theIntPnt.Coord();
    for (int i = mySelfSegmentIndex; i < theSegmentIndex; ++i)
    {
      const BRepMesh_FaceChecker::Segment& aCurrSegment = mySegments->Value(i);
      gp_XY                                aCurVec      = aCurrSegment.Point2->XY() - aRefPnt;

      if (aCurVec.SquareModulus() < gp::Resolution())
      {
        continue;
      }

      if (aPrevVec.SquareModulus() > gp::Resolution())
      {
        aSumS += aPrevVec ^ aCurVec;
      }

      aPrevVec = aCurVec;
    }

    return std::abs(aSumS / 2.) < myMaxLoopSize;
  }

private:
  double                                 myMaxLoopSize;
  int                                    mySelfSegmentIndex;
""",
            ),
            (
"""\
  const BRepMesh_FaceChecker::Segment*   mySegment;
  Bnd_Box2d                              myBox;
  IMeshData::VectorOfInteger             myIndices;
};
} // namespace

""",
"""\
  const BRepMesh_FaceChecker::Segment*   mySegment;
  Bnd_Box2d                              myBox;
  IMeshData::VectorOfInteger             myIndices;
  IMeshData::VectorOfInteger             myFoldIndices;
};
} // namespace

""",
            ),
            (
"""\
bool BRepMesh_FaceChecker::Perform()
{
  myIntersectingEdges = new IMeshData::MapOfIEdgePtr;
  collectSegments();

  OSD_Parallel::For(0, myDFace->WiresNb(), *this, !isParallel());
""",
"""\
bool BRepMesh_FaceChecker::Perform()
{
  myIntersectingEdges = new IMeshData::MapOfIEdgePtr;
  myFoldingEdges      = new IMeshData::MapOfIEdgePtr;
  collectSegments();

  OSD_Parallel::For(0, myDFace->WiresNb(), *this, !isParallel());
""",
            ),
            (
"""\
  myWiresBndBoxTree.Nullify();
  myWiresSegments.Nullify();
  myWiresIntersectingEdges.Nullify();
  return myIntersectingEdges->IsEmpty();
}

""",
"""\
  myWiresBndBoxTree.Nullify();
  myWiresSegments.Nullify();
  myWiresIntersectingEdges.Nullify();
  myWiresFoldingEdges.Nullify();
  return myIntersectingEdges->IsEmpty();
}

""",
            ),
            (
"""\
  OSD_Parallel::For(0, myDFace->WiresNb(), aSegmentsFiller, !isParallel());

  myWiresIntersectingEdges = new ArrayOfMapOfIEdgePtr(0, myDFace->WiresNb() - 1);
}

//=================================================================================================
""",
"""\
  OSD_Parallel::For(0, myDFace->WiresNb(), aSegmentsFiller, !isParallel());

  myWiresIntersectingEdges = new ArrayOfMapOfIEdgePtr(0, myDFace->WiresNb() - 1);
  myWiresFoldingEdges      = new ArrayOfMapOfIEdgePtr(0, myDFace->WiresNb() - 1);
}

//=================================================================================================
""",
            ),
            (
"""\
  const occ::handle<Segments>&      aSegments1 = myWiresSegments->Value(theWireIndex);
  Handle(IMeshData::MapOfIEdgePtr)& aIntersections =
    myWiresIntersectingEdges->ChangeValue(theWireIndex);

  // TODO: Tolerance is set to twice value of face deflection in order to fit regressions.
  BndBox2dTreeSelector aSelector(2 * myDFace->GetDeflection());
""",
"""\
  const occ::handle<Segments>&      aSegments1 = myWiresSegments->Value(theWireIndex);
  Handle(IMeshData::MapOfIEdgePtr)& aIntersections =
    myWiresIntersectingEdges->ChangeValue(theWireIndex);
  Handle(IMeshData::MapOfIEdgePtr)& aFoldings = myWiresFoldingEdges->ChangeValue(theWireIndex);

  // TODO: Tolerance is set to twice value of face deflection in order to fit regressions.
  BndBox2dTreeSelector aSelector(2 * myDFace->GetDeflection());
""",
            ),
            (
"""\
      aSelector.Reset(&aSegment1, (aWireIt == theWireIndex) ? aSegmentIt : -1);
      if (aBndBoxTree2->Select(aSelector) != 0)
      {
        if (aIntersections.IsNull())
        {
          aIntersections = new IMeshData::MapOfIEdgePtr;
        }

        aIntersections->Add(aSegment1.EdgePtr);

        const IMeshData::VectorOfInteger& aSegments = aSelector.Indices();
        for (int aSelIt = 0; aSelIt < aSegments.Length(); ++aSelIt)
        {
          const BRepMesh_FaceChecker::Segment& aSegment2 = aSegments2->Value(aSegments(aSelIt));
          aIntersections->Add(aSegment2.EdgePtr);
        }
      }
    }
""",
"""\
      aSelector.Reset(&aSegment1, (aWireIt == theWireIndex) ? aSegmentIt : -1);
      if (aBndBoxTree2->Select(aSelector) != 0)
      {
        const IMeshData::VectorOfInteger& aSegments = aSelector.Indices();
        if (!aSegments.IsEmpty())
        {
          if (aIntersections.IsNull())
          {
            aIntersections = new IMeshData::MapOfIEdgePtr;
          }
          aIntersections->Add(aSegment1.EdgePtr);
        }

        for (int aSelIt = 0; aSelIt < aSegments.Length(); ++aSelIt)
        {
          const BRepMesh_FaceChecker::Segment& aSegment2 = aSegments2->Value(aSegments(aSelIt));
          aIntersections->Add(aSegment2.EdgePtr);
        }

        // Refining both edges of a fold keeps the ratio of their chords,
        // which decides the fold, so only the edge with the longer chord
        // is refined.
        const IMeshData::VectorOfInteger& aFolds = aSelector.FoldIndices();
        if (!aFolds.IsEmpty() && aFoldings.IsNull())
        {
          aFoldings = new IMeshData::MapOfIEdgePtr;
        }
        for (int aSelIt = 0; aSelIt < aFolds.Length(); ++aSelIt)
        {
          const BRepMesh_FaceChecker::Segment& aSegment2 = aSegments2->Value(aFolds(aSelIt));
          const double aSqLen1 = aSegment1.Point1->SquareDistance(*aSegment1.Point2);
          const double aSqLen2 = aSegment2.Point1->SquareDistance(*aSegment2.Point2);
          aFoldings->Add(aSqLen1 > aSqLen2 ? aSegment1.EdgePtr : aSegment2.EdgePtr);
        }
      }
    }
""",
            ),
            (
"""\
    {
      NCollection_MapAlgo::Unite(*myIntersectingEdges, *aEdges);
    }
  }
}
""",
"""\
    {
      NCollection_MapAlgo::Unite(*myIntersectingEdges, *aEdges);
    }

    const Handle(IMeshData::MapOfIEdgePtr)& aFoldEdges = myWiresFoldingEdges->Value(aWireIt);
    if (!aFoldEdges.IsNull())
    {
      NCollection_MapAlgo::Unite(*myFoldingEdges, *aFoldEdges);
    }
  }
}
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_ModelHealer.hxx',
        '86b76a23464be0f25c343eee7bbe765174cc2df54c1e5335443ba998a04ab2c0',
        '2a1eaaf24124db3fe13679a12a40f00e9e720af2eb36fc6c98e39589f5a37b63',
        (
            (
"""\
  occ::handle<IMeshData_Model>                     myModel;
  IMeshTools_Parameters                            myParameters;
  Handle(IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs) myFaceIntersectingEdges;
};

#endif""",
"""\
  occ::handle<IMeshData_Model>                     myModel;
  IMeshTools_Parameters                            myParameters;
  Handle(IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs) myFaceIntersectingEdges;
  Handle(IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs) myFaceFoldingEdges;
};

#endif""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_ModelHealer.cxx',
        'ed95c3cafe6ae6658d1a3a5c74705e48f8dbf78353d7cd5d1358f575e2c2a908',
        '7172649bfc46bcf53256fb0b5e21a970f785093d1e32a3a7c6acfae8471fa801',
        (
            (
"""\
  myParameters.MinSize = Precision::Confusion();

  myFaceIntersectingEdges = new IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs;
  for (int aFaceIt = 0; aFaceIt < myModel->FacesNb(); ++aFaceIt)
  {
    myFaceIntersectingEdges->Bind(myModel->GetFace(aFaceIt).get(),
                                  Handle(IMeshData::MapOfIEdgePtr)());
  }

  // TODO: Here we can process edges in order to remove close discrete points.
""",
"""\
  myParameters.MinSize = Precision::Confusion();

  myFaceIntersectingEdges = new IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs;
  myFaceFoldingEdges      = new IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs;
  for (int aFaceIt = 0; aFaceIt < myModel->FacesNb(); ++aFaceIt)
  {
    myFaceIntersectingEdges->Bind(myModel->GetFace(aFaceIt).get(),
                                  Handle(IMeshData::MapOfIEdgePtr)());
    myFaceFoldingEdges->Bind(myModel->GetFace(aFaceIt).get(), Handle(IMeshData::MapOfIEdgePtr)());
  }

  // TODO: Here we can process edges in order to remove close discrete points.
""",
            ),
            (
"""\
    }
  }

  myFaceIntersectingEdges.Nullify();
  myModel.Nullify(); // Do not hold link to model.
  return true;
}
""",
"""\
    }
  }

  // A fold left after refinement is meshed as it is: it does not make the wire
  // self-intersecting, and the mesher often copes with it.
  myFaceIntersectingEdges.Nullify();
  myFaceFoldingEdges.Nullify();
  myModel.Nullify(); // Do not hold link to model.
  return true;
}
""",
            ),
            (
"""\

bool BRepMesh_ModelHealer::popEdgesToUpdate(IMeshData::MapOfIEdgePtr& theEdgesToUpdate)
{
  IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs::Iterator aFaceIt(*myFaceIntersectingEdges);
  for (; aFaceIt.More(); aFaceIt.Next())
  {
    Handle(IMeshData::MapOfIEdgePtr)& aIntersections = aFaceIt.ChangeValue();
    if (!aIntersections.IsNull())
    {
      NCollection_MapAlgo::Unite(theEdgesToUpdate, *aIntersections);
      aIntersections.Nullify();
    }
  }

""",
"""\

bool BRepMesh_ModelHealer::popEdgesToUpdate(IMeshData::MapOfIEdgePtr& theEdgesToUpdate)
{
  for (const Handle(IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs)& aFaceEdges :
       {myFaceIntersectingEdges, myFaceFoldingEdges})
  {
    IMeshData::DMapOfIFacePtrsMapOfIEdgePtrs::Iterator aFaceIt(*aFaceEdges);
    for (; aFaceIt.More(); aFaceIt.Next())
    {
      Handle(IMeshData::MapOfIEdgePtr)& aEdges = aFaceIt.ChangeValue();
      if (!aEdges.IsNull())
      {
        NCollection_MapAlgo::Unite(theEdgesToUpdate, *aEdges);
        aEdges.Nullify();
      }
    }
  }

""",
            ),
            (
"""\
    Handle(IMeshData::MapOfIEdgePtr)& aIntersections =
      myFaceIntersectingEdges->ChangeFind(theDFace.get());
    aIntersections.Nullify();

    fixFaceBoundaries(theDFace);

    if (!theDFace->IsSet(IMeshData_Failure))
    {
      BRepMesh_FaceChecker aChecker(theDFace, myParameters);
      if (!aChecker.Perform())
      {
#ifdef DEBUG_HEALER
        std::cout << "Failed : #" << aChecker.GetIntersectingEdges()->Size() << std::endl;
""",
"""\
    Handle(IMeshData::MapOfIEdgePtr)& aIntersections =
      myFaceIntersectingEdges->ChangeFind(theDFace.get());
    aIntersections.Nullify();
    Handle(IMeshData::MapOfIEdgePtr)& aFoldings = myFaceFoldingEdges->ChangeFind(theDFace.get());
    aFoldings.Nullify();

    fixFaceBoundaries(theDFace);

    if (!theDFace->IsSet(IMeshData_Failure))
    {
      BRepMesh_FaceChecker aChecker(theDFace, myParameters);
      const bool           isWireValid = aChecker.Perform();
      if (!aChecker.GetFoldingEdges()->IsEmpty())
      {
        aFoldings = aChecker.GetFoldingEdges();
      }

      if (!isWireValid)
      {
#ifdef DEBUG_HEALER
        std::cout << "Failed : #" << aChecker.GetIntersectingEdges()->Size() << std::endl;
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
            print("  OCCT drifted — re-verify the zero-angle fold by hand and")
            print("  reseed the hashes in src/patches/patch_brepmesh_zero_angle_fold.py.")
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
        print("  A wire that folds between two edges gets the longer edge refined.")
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
