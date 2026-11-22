#!/usr/bin/env python3
"""Idempotently patch ChFi3d_Builder_0.cxx — parametrize a fillet's guide
curve (elspine) by arc length when the spine's edge curves are not.

THE BUG (upstream OCCT, in the pinned b8f597c677):

ChFi3d_PerformElSpine concatenates the spine's edge curves and maps their
knots linearly onto the spine's abscissa range:

    BSpline = Concat.BSplineCurve();
    NCollection_Array1<double> BSNoeuds(BSpline->Knots());
    BSplCLib::Reparametrize(Wrefdeb, Wreffin, BSNoeuds);

The walking takes the guide point at W for the section at spine abscissa W,
so this is only right if the edge curves run at a near-constant parametric
speed. Edges from surface intersection often do not: the closed edges where
shkeetz's lofted tubes meet the Gutter run at 211 at t=0, 11.7 midway and
25 at the end, and normalized parameter and normalized abscissa drift
apart by 2 to 9 mm on a 19.44 mm loop. The guide then runs ahead of the
spine (10.9 times too fast, 4 mm ahead by W=0.46) and stalls; the walk stops
there, short of the end and off any restriction, crawls on at a step of
5e-4 (37,296 points) and is found twisted (ChFiDS_TwistedSurface), or fails
outright (ChFiDS_Error). Each loop starts at its tube side's seam, so the bad
stretch is where the walk starts.

THE FIX — after the extensions past the stripe's ends are made, check the
spine's part of the curve: if its parameter drifts from its arc length by
more than 1% of the length (200 samples), replace the whole curve,
extensions included, with an Approx_CurvilinearParameter approximation (C2,
tolerance tolesp, degree <= 14) whose parameter is scaled so that the
spine's ends keep their places. Doing it after the extensions keeps their
shape, which GeomLib::ExtendCurveToPoint takes from the end derivatives:
reparametrizing before them moved a 25 mm extension 15 mm off the spine's
tangent where it was 9 mm, and a fillet round a drafted ellipse ending at a
tab then failed in its corner. Lines, circles and evenly parametrized
curves are untouched. All four R0.8 blends of Turlacz Support then build
(2.74 to 2.92 mm3 each), and OCCT's 7,275 GTests pass.

Stacks on patch_chfi3d_inttraces_recadre.py, which edits the same file and
runs first: its patched file is this patch's starting point.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the file as patch_chfi3d_inttraces_recadre.py leaves it
# (OCCT b8f597c677 plus the IntTraces fix).
PRISTINE_SHA256 = "fdf71e0ae2f0698a36d6322997595be204e601c0f6627b115e05f6656921af99"
PATCHED_SHA256 = "7f19a0744ca21cbf2ecca3440116d6c2725a5ae8162c30bd836587ef66ae44f2"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
#include <Approx_SameParameter.hxx>
""",
        """\
#include <Approx_SameParameter.hxx>
#include <Approx_CurvilinearParameter.hxx>
#include <GCPnts_AbscissaPoint.hxx>
""",
    ),
    (
        """\
//=================================================================================================

Standard_EXPORT void ChFi3d_PerformElSpine(""",
        """\
//=======================================================================
// function : ChFi3d_ArcLengthElSpine
// purpose  : The parameter of an elspine has to follow the abscissa of the
//            spine: PerformElSpine maps the knots of the concatenated edge
//            curves linearly onto the spine's abscissa range, so the guide
//            point at W is only near the spine point at abscissa W if the
//            curves are parametrized nearly proportionally to arc length.
//            Curves from surface intersection often are not (the parametric
//            speed of a closed intersection edge can vary 20 times along
//            it), and the walking then follows a guide which runs ahead of,
//            then stalls behind, the spine by millimetres, and fails
//            (TwistedSurface after an endless crawl, or Error).
//            If the parameter of theCurve on [theWFirst, theWLast] (the
//            spine's part) drifts from its arc length by more than 1% of
//            that length, theCurve, extensions included, is replaced by an
//            approximation parametrized by its arc length, scaled so that
//            theWFirst and theWLast keep their places, and theFirst and
//            theLast (parameters on theCurve) are moved to the same points
//            on the new curve. Returns false if theCurve is kept.
//            It runs after the extensions are made, so that their shape,
//            which depends on the derivatives at the ends, stays as it was.
//=======================================================================
static bool ChFi3d_ArcLengthElSpine(occ::handle<Geom_BSplineCurve>& theCurve,
                                    const double                    theWFirst,
                                    const double                    theWLast,
                                    double&                         theFirst,
                                    double&                         theLast,
                                    const double                    theTol)
{
  if (theWLast - theWFirst <= gp::Resolution())
  {
    return false;
  }
  GeomAdaptor_Curve aGAC(theCurve);
  // Largest distance between the normalized parameter and the normalized
  // abscissa on the spine's part, sampled on a grid.
  const int                  aNbSamples = 200;
  NCollection_Array1<double> anAbscissa(0, aNbSamples);
  anAbscissa(0) = 0.;
  for (int i = 1; i <= aNbSamples; ++i)
  {
    const double aT0 = theWFirst + (theWLast - theWFirst) * (i - 1) / aNbSamples;
    const double aT1 = theWFirst + (theWLast - theWFirst) * i / aNbSamples;
    anAbscissa(i)    = anAbscissa(i - 1) + GCPnts_AbscissaPoint::Length(aGAC, aT0, aT1);
  }
  const double aLength = anAbscissa(aNbSamples);
  if (aLength <= theTol)
  {
    return false;
  }
  double aDrift = 0.;
  for (int i = 1; i < aNbSamples; ++i)
  {
    aDrift = std::max(aDrift, std::abs(anAbscissa(i) / aLength - double(i) / aNbSamples));
  }
  if (aDrift < 0.01)
  {
    return false;
  }

  occ::handle<GeomAdaptor_Curve> aHCurve = new GeomAdaptor_Curve(theCurve);
  Approx_CurvilinearParameter    anApprox(aHCurve, theTol, GeomAbs_C2, 14, 1000);
  if (!anApprox.IsDone() || !anApprox.HasResult())
  {
    return false;
  }
  occ::handle<Geom_BSplineCurve> aNew = anApprox.Curve3d();

  // The new parameter of a point at abscissa s from the curve's start is
  // theWFirst + aScale * (s - s(theWFirst)), aScale making theWLast land at
  // theWLast.
  const double aC0     = theCurve->FirstParameter();
  const double aS0     = GCPnts_AbscissaPoint::Length(aGAC, aC0, theWFirst);
  const double aTotal  = GCPnts_AbscissaPoint::Length(aGAC, aC0, theCurve->LastParameter());
  const double aScale  = (theWLast - theWFirst) / aLength;
  const double aSFirst = GCPnts_AbscissaPoint::Length(aGAC, aC0, theFirst);
  const double aSLast  = GCPnts_AbscissaPoint::Length(aGAC, aC0, theLast);

  NCollection_Array1<double> aKnots(aNew->Knots());
  BSplCLib::Reparametrize(theWFirst - aScale * aS0, theWFirst + aScale * (aTotal - aS0), aKnots);
  aNew->SetKnots(aKnots);
  theFirst = theWFirst + aScale * (aSFirst - aS0);
  theLast  = theWFirst + aScale * (aSLast - aS0);
  theCurve = aNew;
  return true;
}

//=================================================================================================

Standard_EXPORT void ChFi3d_PerformElSpine(""",
    ),
    (
        """\
  // Reparametrisation et segmentation sur le domaine de la Spine.
""",
        """\
  // Parametrization by arc length, if the edge curves are far from it.
  if (ChFi3d_ArcLengthElSpine(BSpline, Wrefdeb, Wreffin, WF, WL, tol))
  {
    LocalWF = BSpline->FirstParameter();
    LocalWL = BSpline->LastParameter();
    caredeb = carefin = 0;
  }
  //
  // Reparametrisation et segmentation sur le domaine de la Spine.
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
        print("  OCCT drifted — re-verify the elspine arc-length defect")
        print("  by hand and reseed both hashes in src/patches/"
              "patch_chfi3d_elspine_arclength.py.")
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
    print("  ChFi3d_PerformElSpine parametrizes the guide curve by arc length.")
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
        "TKFillet",
        "ChFi3d",
        "ChFi3d_Builder_0.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
