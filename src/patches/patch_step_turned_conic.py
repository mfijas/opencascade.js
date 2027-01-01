#!/usr/bin/env python3
"""Idempotently patch TopoDSToStep_MakeStepFace — a face turned from a circle or
an ellipse that crosses the axis is written to STEP so that it reads back.

THE BUG (upstream OCCT, in the pinned b8f597c677, and on master and IR):

GeomToStep_MakeCurve writes a trimmed conic whole, so the file doesn't say where
on it the face is. The reader looks for the poles of a surface of revolution at
the ends of its range only (ShapeAnalysis_Surface::ComputeSingularities), so a
dome whose arc isn't centred on the axis came back with its face lost, and a face
with two poles as the other part of the circle too. A conic that is centred on
the axis the reader restarts at a pole and keeps half of
(StepToGeom::MakeSurfaceOfRevolution), so a face on the other half came back
inside out. The offset of such a face was written as an offset surface of the
whole circle, which is turned inside out on one side of the axis.

THE FIX — the conic is cut to the part the face uses, as a B-spline curve, where
the reader would lose it or take another, and the offset of a turned circle is
written as the turned circle offset. advanced_face allows neither a trimmed
curve (WR6) nor an offset surface (WR1) there. Any other face is written as
before. The tests are in TopoDSToStep_MakeStepFace_Test.cxx, on the
shkeetz-8.0.1 branch of mfijas/OCCT.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before, SHA256 after, (anchor, replacement)
# pairs applied in order, each anchor matching exactly once).
TARGETS = (
    (
        "src/DataExchange/TKDESTEP/TopoDSToStep/TopoDSToStep_MakeStepFace.cxx",
        "479dcd7575bbab5ee8764d8da9f5902229ca829d1652d4b44e21ce542884c26b",
        "c536d03594e057d50dbe1d00675e7632f95f86292612ac9be8228e3b7730977d",
        (
            (
                """\
#include <Bnd_Box2d.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Parabola.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom2dConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ElementarySurface.hxx>
""",
                """\
#include <Bnd_Box2d.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <ElCLib.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Parabola.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom2dConvert.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Conic.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ElementarySurface.hxx>
""",
            ),
            (
                """\
#include <Geom_Surface.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <GeomToStep_MakeCurve.hxx>
#include <GeomToStep_MakeSurface.hxx>
#include <Precision.hxx>
""",
                """\
#include <Geom_Surface.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GeomToStep_MakeCurve.hxx>
#include <GeomToStep_MakeSurface.hxx>
#include <Precision.hxx>
""",
            ),
            (
                """\
#include <TransferBRep_ShapeMapper.hxx>
#include <GeomConvert_Units.hxx>

// Processing of non-manifold topology (ssv; 10.11.2010)

//=================================================================================================

""",
                """\
#include <TransferBRep_ShapeMapper.hxx>
#include <GeomConvert_Units.hxx>

#include <algorithm>
#include <cmath>
#include <vector>

// Processing of non-manifold topology (ssv; 10.11.2010)

namespace
{
//! Returns whether an edge of the face has a pcurve that says where on its surface the face is. One
//! of a degenerated edge, at a pole, doesn't: it says neither which side of it the face is on, nor
//! how far it reaches.
bool hasPCurve(const TopoDS_Face& theFace)
{
  for (TopExp_Explorer anExp(theFace, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());
    double             aFirst, aLast;
    if (!BRep_Tool::Degenerated(anEdge)
        && !BRep_Tool::CurveOnSurface(anEdge, theFace, aFirst, aLast).IsNull())
    {
      return true;
    }
  }
  return false;
}

//! Finds the range, along the circle or ellipse a surface turns, that a face on it uses. It comes
//! from the pcurves, and from the curves in space of the edges that have none. It ends at a pole,
//! where the conic crosses the axis, if the face does within its tolerance: a pcurve may pass the
//! pole a little, or stop short of it. Returns false if the range isn't known.
bool findConicRange(const TopoDS_Face&             theFace,
                    const occ::handle<Geom_Conic>& theConic,
                    const gp_Ax1&                  theAxis,
                    double&                        theV1,
                    double&                        theV2,
                    bool&                          theIsToPole1,
                    bool&                          theIsToPole2)
{
  theIsToPole1 = theIsToPole2 = false;
  if (!hasPCurve(theFace))
  {
    return false;
  }
  double aU1, aU2;
  ShapeAlgo::AlgoContainer()->GetFaceUVBounds(theFace, aU1, aU2, theV1, theV2);

  double                   aTolerance = Precision::Confusion();
  std::vector<TopoDS_Edge> aBareEdges;
  for (TopExp_Explorer anExp(theFace, TopAbs_EDGE); anExp.More(); anExp.Next())
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());
    aTolerance                = std::max(aTolerance, BRep_Tool::Tolerance(anEdge));
    for (TopExp_Explorer aVertices(anEdge, TopAbs_VERTEX); aVertices.More(); aVertices.Next())
    {
      aTolerance = std::max(aTolerance, BRep_Tool::Tolerance(TopoDS::Vertex(aVertices.Current())));
    }
    double aFirst, aLast;
    if (!BRep_Tool::Degenerated(anEdge)
        && BRep_Tool::CurveOnSurface(anEdge, theFace, aFirst, aLast).IsNull())
    {
      aBareEdges.push_back(anEdge);
    }
  }

  // a conic out of the plane of the axis has no poles, and its points aren't found below
  const gp_Dir anAxisDir = theAxis.Direction();
  const gp_Dir aNormal   = theConic->Axis().Direction();
  const gp_Vec aToCenter(theAxis.Location(), theConic->Location());
  const double aSize = std::max(theConic->Location().Distance(theConic->Value(0.)),
                                theConic->Location().Distance(theConic->Value(M_PI_2)));
  if (std::abs(anAxisDir.Dot(aNormal)) * aSize > aTolerance
      || std::abs(aToCenter.Dot(aNormal)) > aTolerance)
  {
    return aBareEdges.empty();
  }

  // The distance from the axis, signed, is aMean + anAmplitude * cos(V - aFarthest).
  const gp_Dir aRadialDir = aNormal.Crossed(anAxisDir);
  const auto   aDistance  = [&](const double theV) {
    return gp_Vec(theAxis.Location(), theConic->Value(theV)).Dot(aRadialDir);
  };
  const double aMean       = aToCenter.Dot(aRadialDir);
  const double aCosPart    = aDistance(0.) - aMean;
  const double aSinPart    = aDistance(M_PI_2) - aMean;
  const double anAmplitude = std::hypot(aCosPart, aSinPart);
  const double aMiddle     = 0.5 * (theV1 + theV2);
  const double aSide       = aDistance(aMiddle) < 0. ? -1. : 1.;
  const bool   hasPoles    = std::abs(aMean) < anAmplitude + aTolerance;
  double       aPole1      = aMiddle - M_PI;
  double       aPole2      = aMiddle + M_PI;
  if (hasPoles)
  {
    // the face is on one side of the axis, on the part of the conic round its farthest point there
    const double aFarthest = std::atan2(aSinPart, aCosPart) + (aSide < 0. ? M_PI : 0.);
    const double aHalf     = std::acos(std::clamp(-aSide * aMean / anAmplitude, -1., 1.));
    const double aCenter   = ElCLib::InPeriod(aFarthest, aMiddle - M_PI, aMiddle + M_PI);
    aPole1                 = aCenter - aHalf;
    aPole2                 = aCenter + aHalf;
  }

  const double aFirstV = theV1;
  const double aLastV  = theV2;
  for (const TopoDS_Edge& anEdge : aBareEdges)
  {
    double                        aFirst, aLast;
    const occ::handle<Geom_Curve> aCurve = BRep_Tool::Curve(anEdge, aFirst, aLast);
    if (aCurve.IsNull())
    {
      return false;
    }
    constexpr int aNbSteps  = 64;
    double        aPrevious = 0., aStep = 0., aMin = aLastV, aMax = aFirstV;
    for (int i = 0; i <= aNbSteps; i++)
    {
      // the point turned about the axis into the plane of the conic, to the side the face is on
      const gp_Pnt aPoint  = aCurve->Value(aFirst + i * (aLast - aFirst) / aNbSteps);
      const double aHeight = gp_Vec(theAxis.Location(), aPoint).Dot(anAxisDir);
      const gp_Pnt aFoot   = theAxis.Location().Translated(gp_Vec(anAxisDir) * aHeight);
      const gp_Pnt aTurned =
        aFoot.Translated(gp_Vec(aRadialDir) * (aSide * aFoot.Distance(aPoint)));
      const GeomAPI_ProjectPointOnCurve aProjection(aTurned, theConic);
      if (aProjection.NbPoints() == 0 || aProjection.LowerDistance() > 2. * aTolerance)
      {
        return false;
      }
      const double aV =
        ElCLib::InPeriod(aProjection.LowerDistanceParameter(), aMiddle - M_PI, aMiddle + M_PI);
      aStep     = i == 0 ? 0. : std::max(aStep, std::abs(aV - aPrevious));
      aPrevious = aV;
      aMin      = std::min(aMin, aV);
      aMax      = std::max(aMax, aV);
    }
    // the edge may reach further between two of the points, by less than they are apart
    theV1 = aMin < aFirstV ? std::min(theV1, aMin - aStep) : theV1;
    theV2 = aMax > aLastV ? std::max(theV2, aMax + aStep) : theV2;
  }

  if (!hasPoles)
  {
    return true;
  }
  // what the steps added may pass a pole by any length, the pcurves only by the tolerance
  const auto isNearPole = [&](const double theV, const double thePole) {
    return theConic->Value(theV).Distance(theConic->Value(thePole)) < aTolerance;
  };
  if ((theV1 < aPole1 && (aFirstV >= aPole1 || isNearPole(aFirstV, aPole1)))
      || isNearPole(theV1, aPole1))
  {
    theV1 = aPole1;
  }
  if ((theV2 > aPole2 && (aLastV <= aPole2 || isNearPole(aLastV, aPole2)))
      || isNearPole(theV2, aPole2))
  {
    theV2 = aPole2;
  }
  theIsToPole1 = theV1 <= aPole1;
  theIsToPole2 = theV2 >= aPole2;
  return true;
}

//! Returns whether StepToGeom::MakeSurfaceOfRevolution changes the conic a surface turns: one
//! centred on the axis, a circle or an ellipse along it, it starts at the pole against the axis,
//! and keeps the half from there to the other pole.
bool isConicRestarted(const occ::handle<Geom_Conic>& theConic, const gp_Ax1& theAxis)
{
  return gp_Lin(theAxis).Distance(theConic->Location()) < Precision::Confusion()
         && theAxis.Direction().IsNormal(theConic->Axis().Direction(), Precision::Angular())
         && (theConic->IsKind(STANDARD_TYPE(Geom_Circle))
             || theAxis.Direction().IsParallel(theConic->XAxis().Direction(),
                                               Precision::Angular()));
}

//! Returns whether the range of a face is in the half of a restarted conic that is kept. The
//! pcurves stay as they are in the file, so with them the range has to be the same there.
bool isInKeptHalf(const occ::handle<Geom_Conic>& theConic,
                  const gp_Ax1&                  theAxis,
                  const double                   theV1,
                  const double                   theV2,
                  const bool                     theWithPCurves)
{
  const gp_Dir aPoleDir = theAxis.Direction().Reversed();
  const double aPole    = std::atan2(aPoleDir.Dot(theConic->YAxis().Direction()),
                                  aPoleDir.Dot(theConic->XAxis().Direction()));
  const double aTol     = Precision::PConfusion();
  const double aFirst   = ElCLib::InPeriod(theV1 - aPole + aTol, 0., 2. * M_PI) - aTol;
  return aFirst + theV2 - theV1 < M_PI + aTol
         && (!theWithPCurves || std::abs(aFirst - theV1) < aTol);
}

//! Returns the offset of a surface turned from a circle as the surface turned from the circle
//! offset, which has the same parameters; returns a null handle for any other offset surface.
//! advanced_face takes no offset_surface (its rule WR1), and one of a whole circle that crosses
//! the axis, as GeomToStep_MakeCurve writes it, is turned inside out on one side of it.
occ::handle<Geom_SurfaceOfRevolution> offsetCircleTurned(
  const TopoDS_Face&                     theFace,
  const occ::handle<Geom_OffsetSurface>& theSurface)
{
  occ::handle<Geom_Surface> aBasis = theSurface->BasisSurface();
  if (aBasis->IsKind(STANDARD_TYPE(Geom_RectangularTrimmedSurface)))
  {
    aBasis = occ::down_cast<Geom_RectangularTrimmedSurface>(aBasis)->BasisSurface();
  }
  const occ::handle<Geom_SurfaceOfRevolution> aRevolution =
    occ::down_cast<Geom_SurfaceOfRevolution>(aBasis);
  if (aRevolution.IsNull())
  {
    return nullptr;
  }
  occ::handle<Geom_Curve> aCurve = aRevolution->BasisCurve();
  if (aCurve->IsKind(STANDARD_TYPE(Geom_TrimmedCurve)))
  {
    aCurve = occ::down_cast<Geom_TrimmedCurve>(aCurve)->BasisCurve();
  }
  const occ::handle<Geom_Circle> aCircle = occ::down_cast<Geom_Circle>(aCurve);
  if (aCircle.IsNull() || !hasPCurve(theFace))
  {
    return nullptr;
  }

  // The normal points out of the circle or into it, by its direction and the side of the axis.
  double aU1, aU2, aV1, aV2;
  ShapeAlgo::AlgoContainer()->GetFaceUVBounds(theFace, aU1, aU2, aV1, aV2);
  if (aV2 - aV1 < Precision::PConfusion())
  {
    return nullptr;
  }
  const double aMiddle = 0.5 * (aV1 + aV2);
  const gp_Pnt aCenter = aCircle->Location();
  const double aGrowth =
    theSurface->Value(0., aMiddle).Distance(aCenter) > aCircle->Radius() ? 1. : -1.;
  const double aRadius = aCircle->Radius() + aGrowth * std::abs(theSurface->Offset());
  if (aRadius < Precision::Confusion())
  {
    return nullptr;
  }
  const occ::handle<Geom_SurfaceOfRevolution> aResult =
    new Geom_SurfaceOfRevolution(new Geom_Circle(aCircle->Position(), aRadius),
                                 aRevolution->Axis());

  // The circle may lie out of the plane of the axis, or the face on both sides of the axis.
  constexpr int aNbSamples = 8;
  for (int i = 0; i < aNbSamples; i++)
  {
    const double aV = aV1 + (i + 0.5) * (aV2 - aV1) / aNbSamples;
    if (theSurface->Value(0., aV).Distance(aResult->Value(0., aV)) > Precision::Confusion())
    {
      return nullptr;
    }
  }
  return aResult;
}

//! Returns the surface of revolution with the circle or ellipse it turns cut to the part the face
//! uses, if the face has a pole inside the range of that conic, as a dome's has where its circle
//! crosses the axis, or if the reader would take another part of the conic; returns a null handle
//! for any other face.
//! GeomToStep_MakeCurve writes a trimmed conic whole, so nothing in the file says where such a pole
//! is, and a reader looking for poles at the ends of the surface's range only (as
//! ShapeAnalysis_Surface does) loses the face. The part is a B-spline curve of the same parameter,
//! since advanced_face takes no trimmed_curve as the swept curve of its surface (its rule WR6).
occ::handle<Geom_SurfaceOfRevolution> conicCutToPoles(
  const TopoDS_Face&                           theFace,
  const occ::handle<Geom_SurfaceOfRevolution>& theSurface,
  const bool                                   theWithPCurves)
{
  occ::handle<Geom_Curve> aBasis = theSurface->BasisCurve();
  if (aBasis->IsKind(STANDARD_TYPE(Geom_TrimmedCurve)))
  {
    aBasis = occ::down_cast<Geom_TrimmedCurve>(aBasis)->BasisCurve();
  }
  // a hyperbola or a parabola has no start for a reader to take for a pole
  if (!aBasis->IsKind(STANDARD_TYPE(Geom_Conic)) || !aBasis->IsPeriodic())
  {
    return nullptr;
  }

  const occ::handle<Geom_Conic> aConic = occ::down_cast<Geom_Conic>(aBasis);
  double                        aV1, aV2;
  bool                          isToPole1, isToPole2;
  if (!findConicRange(theFace, aConic, theSurface->Axis(), aV1, aV2, isToPole1, isToPole2))
  {
    return nullptr;
  }
  const bool isRestarted = isConicRestarted(aConic, theSurface->Axis());
  if (isRestarted && isInKeptHalf(aConic, theSurface->Axis(), aV1, aV2, theWithPCurves))
  {
    return nullptr;
  }

  // a pole where the conic starts is at the end of the surface's range, where a reader looks
  const auto isInside = [&](const double theV) {
    const double aV = ElCLib::InPeriod(theV, 0., 2. * M_PI);
    return aV > Precision::PConfusion() && aV < 2. * M_PI - Precision::PConfusion();
  };
  bool isToCut = isRestarted || (isToPole1 && isInside(aV1)) || (isToPole2 && isInside(aV2));
  for (TopExp_Explorer anExp(theFace, TopAbs_EDGE); anExp.More() && !isToCut; anExp.Next())
  {
    const TopoDS_Edge& anEdge = TopoDS::Edge(anExp.Current());
    double             aFirst, aLast;
    if (BRep_Tool::Degenerated(anEdge))
    {
      const occ::handle<Geom2d_Curve> aPCurve =
        BRep_Tool::CurveOnSurface(anEdge, theFace, aFirst, aLast);
      isToCut = !aPCurve.IsNull() && isInside(aPCurve->Value(0.5 * (aFirst + aLast)).Y());
    }
  }
  if (!isToCut)
  {
    return nullptr;
  }

  if (aV2 - aV1 < Precision::PConfusion() || aV2 - aV1 > aBasis->Period() - Precision::PConfusion())
  {
    return nullptr;
  }
  const occ::handle<Geom_BSplineCurve> aPart =
    ShapeAlgo::AlgoContainer()
      ->ConvertCurveToBSpline(aBasis, aV1, aV2, Precision::Confusion(), GeomAbs_C1, 100, 9);
  if (aPart.IsNull())
  {
    return nullptr;
  }
  // trimming brings the range into the conic's own period, and the pcurves keep theirs
  NCollection_Array1<double> aKnots = aPart->Knots();
  const double               aShift = aV1 - aKnots.First();
  for (double& aKnot : aKnots)
  {
    aKnot += aShift;
  }
  aPart->SetKnots(aKnots);
  return new Geom_SurfaceOfRevolution(aPart, theSurface->Axis());
}
} // namespace

//=================================================================================================

""",
            ),
            (
                """\
    // Surfaces with indirect Axes are already reversed
    aTool.SetSurfaceReversed(false);

    GeomToStep_MakeSurface        MkSurface(Su, theLocalFactors);
    occ::handle<StepGeom_Surface> Spms = MkSurface.Value();

    //%pdn 30 Nov 98: TestRally 9 issue on r1001_ec.stp:
""",
                """\
    // Surfaces with indirect Axes are already reversed
    aTool.SetSurfaceReversed(false);

    occ::handle<Geom_Surface>             aWritten = Su;
    occ::handle<Geom_SurfaceOfRevolution> aRevolution =
      occ::down_cast<Geom_SurfaceOfRevolution>(Su);
    if (Su->IsKind(STANDARD_TYPE(Geom_OffsetSurface)))
    {
      aRevolution = offsetCircleTurned(ForwardFace, occ::down_cast<Geom_OffsetSurface>(Su));
    }
    if (!aRevolution.IsNull())
    {
      const occ::handle<Geom_SurfaceOfRevolution> aCut =
        conicCutToPoles(ForwardFace, aRevolution, aTool.PCurveMode() != 0);
      aWritten = aCut.IsNull() ? aRevolution : aCut;
    }

    GeomToStep_MakeSurface        MkSurface(aWritten, theLocalFactors);
    occ::handle<StepGeom_Surface> Spms = MkSurface.Value();

    //%pdn 30 Nov 98: TestRally 9 issue on r1001_ec.stp:
""",
            ),
            (
                """\
          else
          {
            C2dMapped = GeomConvert_Units::RadianToDegree(C2d,
                                                          Su,
                                                          theLocalFactors.LengthFactor(),
                                                          theLocalFactors.FactorRadianDegree());
          }
""",
                """\
          else
          {
            C2dMapped = GeomConvert_Units::RadianToDegree(C2d,
                                                          aWritten,
                                                          theLocalFactors.LengthFactor(),
                                                          theLocalFactors.FactorRadianDegree());
          }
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
            print("  OCCT drifted — re-verify TopoDSToStep_MakeStepFace by hand and")
            print("  reseed the hashes in src/patches/patch_step_turned_conic.py.")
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
        print("  A face turned from a conic is written to STEP by the part it uses.")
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
