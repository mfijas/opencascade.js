#!/usr/bin/env python3
"""Idempotently patch BRepBndLib.cxx — AddOptimal boxes a face by its own
extremes, not by those of its surface beside it.

THE BUG (upstream OCCT, in the pinned b8f597c677, and on master):

BRepBndLib::AddOptimal boxed a face's surface over the face's parameters, then
moved each side in to the box of the edges if any extremum between the side's
plane and the surface lay outside the face. So a box kept what the surface
reaches beside the face, 5.9 mm too far on shkeetz's toy phone, and lost what
the face reaches inside its edges, by up to 6.7 mm on random faces, where an
interference check that compares boxes first can miss an overlap.

THE FIX — a side is the farther of the edges' box and the face's own extremes
inside its edges: local extremes of a grid over each smooth patch of the
surface, refined within the patch, that lie in the face. The four tests in
BRepBndLib_Test.cxx fail without it.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677).
PRISTINE_SHA256 = "6b4985eb864a1f1a1783d831d7cf6529579530d9a761859a9c3d88e7cc9d7b7f"
PATCHED_SHA256 = "79fd2c4750d8bcfea040cabfd3cf66b8a2283641c236e31e185733ddbe245c28"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <gp_Pnt.hxx>
#include <NCollection_Array1.hxx>
#include <Standard_Integer.hxx>
#include <NCollection_HArray1.hxx>
#include <TopExp_Explorer.hxx>
""",
        """\
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_Array2.hxx>
#include <Standard_Integer.hxx>
#include <NCollection_HArray1.hxx>
#include <TopExp_Explorer.hxx>
""",
    ),
    (
        """\
#include <Bnd_Box2d.hxx>
#include <BndLib_Add2dCurve.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <ElSLib.hxx>
#include <ElCLib.hxx>
#include <Geom_Plane.hxx>
#include <Extrema_ExtSS.hxx>
#include <GeomAdaptor_Surface.hxx>
//
static bool CanUseEdges(const Adaptor3d_Surface& BS);
//
""",
        """\
#include <Bnd_Box2d.hxx>
#include <BndLib_Add2dCurve.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <ElCLib.hxx>

#include <algorithm>
#include <cmath>
//
static bool CanUseEdges(const Adaptor3d_Surface& BS);
//
""",
    ),
    (
        """\
                          Bnd_Box&                   FaceBox,
                          const Bnd_Box&             EdgeBox,
                          const double               Tol);
//
static bool IsModifySize(const BRepAdaptor_Surface&     theBS,
                         const gp_Pln&                  thePln,
                         const gp_Pnt&                  theP,
                         const double                   umin,
                         const double                   umax,
                         const double                   vmin,
                         const double                   vmax,
                         const BRepTopAdaptor_FClass2d& theFClass,
                         const double                   theTolU,
                         const double                   theTolV);

//
//=================================================================================================
""",
        """\
                          Bnd_Box&                   FaceBox,
                          const Bnd_Box&             EdgeBox,
                          const double               Tol);

//
//=================================================================================================
""",
    ),
    (
        """\

//=================================================================================================

inline void Reorder(double& a, double& b)
{
  if (a > b)
  {
    double t = a;
    a        = b;
    b        = t;
  }
}

//=================================================================================================

bool IsModifySize(const BRepAdaptor_Surface&     theBS,
                  const gp_Pln&                  thePln,
                  const gp_Pnt&                  theP,
                  const double                   umin,
                  const double                   umax,
                  const double                   vmin,
                  const double                   vmax,
                  const BRepTopAdaptor_FClass2d& theFClass,
                  const double                   theTolU,
                  const double                   theTolV)
{
  double pu1 = 0, pu2, pv1 = 0, pv2;
  ElSLib::PlaneParameters(thePln.Position(), theP, pu2, pv2);
  Reorder(pu1, pu2);
  Reorder(pv1, pv2);
  occ::handle<Geom_Plane> aPlane = new Geom_Plane(thePln);
  GeomAdaptor_Surface     aGAPln(aPlane, pu1, pu2, pv1, pv2);
  Extrema_ExtSS anExtr(aGAPln, theBS, pu1, pu2, pv1, pv2, umin, umax, vmin, vmax, theTolU, theTolV);
  if (anExtr.IsDone())
  {
    if (anExtr.NbExt() > 0)
    {
      int             i, imin = 0;
      double          dmin  = RealLast();
      double          uextr = 0., vextr = 0.;
      Extrema_POnSurf P1, P2;
      for (i = 1; i <= anExtr.NbExt(); ++i)
      {
        double d = anExtr.SquareDistance(i);
        if (d < dmin)
        {
          imin = i;
          dmin = d;
        }
      }
      if (imin > 0)
      {
        anExtr.Points(imin, P1, P2);
        P2.Parameter(uextr, vextr);
      }
      else
      {
        return false;
      }
      //
      gp_Pnt2d     aP2d(uextr, vextr);
      TopAbs_State aSt = theFClass.Perform(aP2d);
      if (aSt != TopAbs_IN)
      {
        return true;
      }
    }
    else
    {
      return true; // extrema point seems to be out of face UV bounds
    }
  }
  //
  return false;
}

//
""",
        """\

//=================================================================================================

//! Climbs from a point of a surface to a local extreme of one coordinate: a maximum, or with
//! theSign -1 a minimum. The point stays in the range given, so where the extreme lies on the
//! range's border, the climb goes on along it.
//! @return the coordinate there, times theSign
double ClimbToExtreme(const Adaptor3d_Surface& theSurf,
                      const int                theCoord,
                      const double             theSign,
                      const double             theUMin,
                      const double             theUMax,
                      const double             theVMin,
                      const double             theVMax,
                      double&                  theU,
                      double&                  theV)
{
  const double aDU    = theUMax - theUMin;
  const double aDV    = theVMax - theVMin;
  double       aValue = theSign * theSurf.Value(theU, theV).Coord(theCoord);
  // Newton's steps, damped until they climb
  double aDamp = 1.e-6;
  for (int anIter = 0; anIter < 100 && aDamp < 1.e12; ++anIter)
  {
    gp_Pnt aP;
    gp_Vec aD1U, aD1V, aD2U, aD2V, aD2UV;
    theSurf.D2(theU, theV, aP, aD1U, aD1V, aD2U, aD2V, aD2UV);
    // In units of the range
    const double aGU  = theSign * aD1U.Coord(theCoord) * aDU;
    const double aGV  = theSign * aD1V.Coord(theCoord) * aDV;
    double       aHUU = -theSign * aD2U.Coord(theCoord) * aDU * aDU;
    double       aHVV = -theSign * aD2V.Coord(theCoord) * aDV * aDV;
    double       aHUV = -theSign * aD2UV.Coord(theCoord) * aDU * aDV;
    // A parameter on its border that would leave the range stays there
    const bool isFixedU = (theU <= theUMin && aGU <= 0.) || (theU >= theUMax && aGU >= 0.);
    const bool isFixedV = (theV <= theVMin && aGV <= 0.) || (theV >= theVMax && aGV >= 0.);
    if (isFixedU && isFixedV)
    {
      break;
    }
    const double aScale =
      std::max({isFixedU ? 0. : std::abs(aHUU), isFixedV ? 0. : std::abs(aHVV), 1.e-12});
    aHUV = isFixedU || isFixedV ? 0. : aHUV;
    aHUU += aDamp * std::max(aScale, std::abs(aHUV));
    aHVV += aDamp * std::max(aScale, std::abs(aHUV));
    const double aDet = aHUU * aHVV - aHUV * aHUV;
    if ((!isFixedU && aHUU <= 0.) || (!isFixedV && aHVV <= 0.)
        || (!isFixedU && !isFixedV && aDet <= 0.))
    {
      aDamp *= 10.;
      continue;
    }

    double aStepU = 0., aStepV = 0.;
    if (isFixedU)
    {
      aStepV = aGV / aHVV;
    }
    else if (isFixedV)
    {
      aStepU = aGU / aHUU;
    }
    else
    {
      aStepU = (aHVV * aGU - aHUV * aGV) / aDet;
      aStepV = (aHUU * aGV - aHUV * aGU) / aDet;
    }
    const double aNewU     = std::clamp(theU + aDU * aStepU, theUMin, theUMax);
    const double aNewV     = std::clamp(theV + aDV * aStepV, theVMin, theVMax);
    const double aNewValue = theSign * theSurf.Value(aNewU, aNewV).Coord(theCoord);
    if (aNewValue <= aValue)
    {
      aDamp *= 10.;
      continue;
    }
    const bool isSmall = aNewValue - aValue < 1.e-3 * Precision::Confusion();
    theU               = aNewU;
    theV               = aNewV;
    aValue             = aNewValue;
    aDamp              = std::max(aDamp / 10., 1.e-9);
    if (isSmall)
    {
      break;
    }
  }
  return aValue;
}

//
""",
    ),
    (
        """\
    return;
  }

  double fxmin, fymin, fzmin, fxmax, fymax, fzmax;
  double exmin, eymin, ezmin, exmax, eymax, ezmax;
  //
  FaceBox.Get(fxmin, fymin, fzmin, fxmax, fymax, fzmax);
  EdgeBox.Get(exmin, eymin, ezmin, exmax, eymax, ezmax);
  //
  double                  TolU = std::max(BS.UResolution(Tol), Precision::PConfusion());
  double                  TolV = std::max(BS.VResolution(Tol), Precision::PConfusion());
  BRepTopAdaptor_FClass2d FClass(BS.Face(), std::max(TolU, TolV));
  //
  bool isModified = false;
  if (exmin > fxmin)
  {
    //
    gp_Pln pl(gp_Ax3(gp_Pnt(fxmin, fymin, fzmin), gp::DX()));
    gp_Pnt aP(fxmin, fymax, fzmax);
    if (IsModifySize(BS, pl, aP, umin, umax, vmin, vmax, FClass, TolU, TolV))
    {
      fxmin      = exmin;
      isModified = true;
    }
  }
  if (exmax < fxmax)
  {
    //
    gp_Pln pl(gp_Ax3(gp_Pnt(fxmax, fymax, fzmax), gp::DX()));
    gp_Pnt aP(fxmax, fymin, fzmin);
    if (IsModifySize(BS, pl, aP, umin, umax, vmin, vmax, FClass, TolU, TolV))
    {
      fxmax      = exmax;
      isModified = true;
    }
  }
  //
  if (eymin > fymin)
  {
    //
    gp_Pln pl(gp_Ax3(gp_Pnt(fxmin, fymin, fzmin), gp::DY()));
    gp_Pnt aP(fxmax, fymin, fzmax);
    if (IsModifySize(BS, pl, aP, umin, umax, vmin, vmax, FClass, TolU, TolV))
    {
      fymin      = eymin;
      isModified = true;
    }
  }
  if (eymax < fymax)
  {
    //
    gp_Pln pl(gp_Ax3(gp_Pnt(fxmax, fymax, fzmax), gp::DY()));
    gp_Pnt aP(fxmin, fymax, fzmin);
    if (IsModifySize(BS, pl, aP, umin, umax, vmin, vmax, FClass, TolU, TolV))
    {
      fymax      = eymax;
      isModified = true;
    }
  }
  //
  if (ezmin > fzmin)
  {
    //
    gp_Pln pl(gp_Ax3(gp_Pnt(fxmin, fymin, fzmin), gp::DZ()));
    gp_Pnt aP(fxmax, fymax, fzmin);
    if (IsModifySize(BS, pl, aP, umin, umax, vmin, vmax, FClass, TolU, TolV))
    {
      fzmin      = ezmin;
      isModified = true;
    }
  }
  if (ezmax < fzmax)
  {
    //
    gp_Pln pl(gp_Ax3(gp_Pnt(fxmax, fymax, fzmax), gp::DZ()));
    gp_Pnt aP(fxmin, fymin, fzmax);
    if (IsModifySize(BS, pl, aP, umin, umax, vmin, vmax, FClass, TolU, TolV))
    {
      fzmax      = ezmax;
      isModified = true;
    }
  }
  //
  if (isModified)
  {
    FaceBox.SetVoid();
    FaceBox.Update(fxmin, fymin, fzmin, fxmax, fymax, fzmax);
  }
}
""",
        """\
    return;
  }

  double exmin, eymin, ezmin, exmax, eymax, ezmax;
  //
  EdgeBox.Get(exmin, eymin, ezmin, exmax, eymax, ezmax);
  //
  double                  TolU = std::max(BS.UResolution(Tol), Precision::PConfusion());
  double                  TolV = std::max(BS.VResolution(Tol), Precision::PConfusion());
  BRepTopAdaptor_FClass2d FClass(BS.Face(), std::max(TolU, TolV));
  //
  // The edges' box is what the face reaches at least. Off its edges, a face reaches its extreme
  // of a coordinate where both derivatives of the coordinate vanish, or on a crease of the
  // surface. So the surface is cut into its smooth patches, every local extreme of a grid over
  // each is refined within the patch, and it counts if it lies in the face, whatever the surface
  // does outside the face. The surface's box isn't taken for a bound: it can miss a crease.
  if (umax - umin < Precision::PConfusion() || vmax - vmin < Precision::PConfusion())
  {
    return;
  }
  double aSide[6] = {exmin, eymin, ezmin, exmax, eymax, ezmax};

  const occ::handle<Adaptor3d_Surface> aSurf =
    BS.UTrim(umin, umax, Precision::PConfusion())->VTrim(vmin, vmax, Precision::PConfusion());
  const int                  aNbPatchesU = aSurf->NbUIntervals(GeomAbs_C1);
  const int                  aNbPatchesV = aSurf->NbVIntervals(GeomAbs_C1);
  NCollection_Array1<double> aPatchesU(1, aNbPatchesU + 1), aPatchesV(1, aNbPatchesV + 1);
  aSurf->UIntervals(aPatchesU, GeomAbs_C1);
  aSurf->VIntervals(aPatchesV, GeomAbs_C1);

  const bool isBSpline  = BS.GetType() == GeomAbs_BSplineSurface;
  const auto aNbSamples = [](const int theNbPatches, const int theNbSpans, const int theDegree) {
    return std::clamp(2 * (theDegree + 1) * theNbSpans, std::max(32 / theNbPatches, 8), 100);
  };
  for (int iPatchU = 1; iPatchU <= aNbPatchesU; ++iPatchU)
  {
    const double                         aU1 = aPatchesU(iPatchU), aU2 = aPatchesU(iPatchU + 1);
    const occ::handle<Adaptor3d_Surface> aStrip = aSurf->UTrim(aU1, aU2, Precision::PConfusion());
    const int                            aNbU   = isBSpline
                                                    ? aNbSamples(aNbPatchesU, aStrip->NbUIntervals(GeomAbs_CN), BS.UDegree())
                                                    : aNbSamples(aNbPatchesU, 0, 0);
    const double                         aDU    = (aU2 - aU1) / aNbU;
    for (int iPatchV = 1; iPatchV <= aNbPatchesV; ++iPatchV)
    {
      const double                         aV1 = aPatchesV(iPatchV), aV2 = aPatchesV(iPatchV + 1);
      const occ::handle<Adaptor3d_Surface> aPatch =
        aStrip->VTrim(aV1, aV2, Precision::PConfusion());
      const int    aNbV = isBSpline
                            ? aNbSamples(aNbPatchesV, aPatch->NbVIntervals(GeomAbs_CN), BS.VDegree())
                            : aNbSamples(aNbPatchesV, 0, 0);
      const double aDV  = (aV2 - aV1) / aNbV;

      NCollection_Array2<gp_Pnt> aGrid(0, aNbU, 0, aNbV);
      for (int i = 0; i <= aNbU; ++i)
      {
        for (int j = 0; j <= aNbV; ++j)
        {
          aGrid(i, j) = aPatch->Value(aU1 + i * aDU, aV1 + j * aDV);
        }
      }

      for (int k = 0; k < 6; ++k)
      {
        const int    aCoord  = k % 3 + 1;
        const double aSign   = k < 3 ? -1. : 1.;
        const auto   isLocal = [&](const int theI, const int theJ) {
          for (int i = std::max(theI - 1, 0); i <= std::min(theI + 1, aNbU); ++i)
          {
            for (int j = std::max(theJ - 1, 0); j <= std::min(theJ + 1, aNbV); ++j)
            {
              if (aSign * aGrid(i, j).Coord(aCoord) > aSign * aGrid(theI, theJ).Coord(aCoord))
              {
                return false;
              }
            }
          }
          return true;
        };
        for (int i = 0; i <= aNbU; ++i)
        {
          for (int j = 0; j <= aNbV; ++j)
          {
            if (!isLocal(i, j))
            {
              continue;
            }
            // Refined in the cells round it
            double       aU = aU1 + i * aDU, aV = aV1 + j * aDV;
            const double aValue = ClimbToExtreme(*aPatch,
                                                 aCoord,
                                                 aSign,
                                                 std::max(aU - aDU, aU1),
                                                 std::min(aU + aDU, aU2),
                                                 std::max(aV - aDV, aV1),
                                                 std::min(aV + aDV, aV2),
                                                 aU,
                                                 aV)
                                  + Tol;
            if (aValue > aSign * aSide[k] && FClass.Perform(gp_Pnt2d(aU, aV)) != TopAbs_OUT)
            {
              aSide[k] = aSign * aValue;
            }
          }
        }
      }
    }
  }
  FaceBox.SetVoid();
  FaceBox.Update(aSide[0], aSide[1], aSide[2], aSide[3], aSide[4], aSide[5]);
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
        print("  OCCT drifted — re-verify the changed functions by hand and reseed")
        print("  both hashes in src/patches/patch_face_box_own_extremes.py.")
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
    print("  AddOptimal boxes a face by its own extremes.")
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
        "TKTopAlgo",
        "BRepBndLib",
        "BRepBndLib.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
