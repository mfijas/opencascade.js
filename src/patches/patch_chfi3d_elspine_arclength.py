#!/usr/bin/env python3
"""Idempotently patch ChFi3d_Builder_0.cxx and ChFiDS_ElSpine.hxx/.cxx — make
a fillet's guide curve (elspine) follow the spine's abscissa exactly, by
length, when the spine's edge curves are far from it, and stop the guide's
knot removal from folding it into a near cusp.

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
spine and stalls; the walk stops there, crawls on (37,296 points) and is
found twisted (ChFiDS_TwistedSurface), or fails (ChFiDS_Error).

Then, to make the guide C2 (or C4) in its own parameter, PerformElSpine
removes knots with a tolerance of a tenth of the spine's length. Where the
parametric speed drops fast (12 times within one knot span, where two
intersection edges meet) that can only be done by folding the curve: one
tube's guide got a near cusp of curvature 1.26e5 (0.42 at most before),
within a micron of the edge, and the walk stalled on it.

THE FIX:

1. ChFiDS_ElSpine::SetLengthParametrization: the elspine keeps its curve,
   exactly, and maps its parameter W to the curve parameter by length: the
   signed length is tabulated at >= 256 parameters (8-point Gauss between
   them) and inverted by safeguarded Newton; D1..D3 follow by the chain rule;
   Intervals, Resolution, Trim, SetOrigin and GetType (OtherCurve) follow
   the map. Only the spine's part of a non-periodic curve is mapped; beyond
   it (the extensions past the stripe's ends) W stays proportional to the
   curve parameter, joined C1, as the corner code is sensitive to the
   extensions' parametrization. A periodic curve is mapped whole.
2. PerformElSpine applies it when, on the spine's part, the parameter drifts
   from the length by more than 1% of it (200 samples), and then checks
   each knot removal: it is undone if the curve is tangent continuous at
   the knot and the removal makes the curvature near it more than 10 times
   its largest value. Removals that smooth a real tangent kink are kept
   (blend bfuseblend B7 has a 37 degree kink at its guide's seam). Curves
   below the threshold go exactly as before.
3. ChFi3d_FilBuilder::SplitSurf cuts a fillet where its section shrinks to
   a point, at the minima of the distance between its boundary isos. It
   took any root of that distance's derivative (ChFi3d_SearchSing, ~1e-16
   at every minimum) as such a point, so on a fillet of constant section
   it cut at the round-off "minima" of the distance. It runs only when the
   blend function's smallest distance, over all its evaluations including
   the solver's trial points, is <= 100 tolapp3d, which is chance: the
   draft-ellipse-tab fillet at R0.4 is at 0.0113 against 0.01 unpatched, at
   9e-5 with 1 and 2, and was cut in 7, its first piece degenerate, and the
   corner failed ("OneCorner : bouchon non ecrit"). It now cuts only where
   the distance itself is below tolapp3d.

An earlier version (approximating the guide by Approx_CurvilinearParameter)
broke 8 cases of OCCT's DRAW tests through its approximation error. This one,
on tests/blend, tests/chamfer and 65 fillet/chamfer cases from other groups
(819 cases) with the 7.9.0 dataset: 0 regressions, 2 improvements
(bugs modalg_7 bug25206, chamfer dist_angle A1). All four R0.8 blends of
Turlacz Support build (2.73 to 2.92 mm3 each); OCCT's 7,275 GTests pass.

Stacks on patch_chfi3d_inttraces_recadre.py, which edits ChFi3d_Builder_0.cxx
too and runs first: its patched file is this patch's starting point.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before, SHA256 after, (anchor, replacement)
# pairs applied in order, each anchor matching exactly once).
# ChFi3d_Builder_0.cxx starts as patch_chfi3d_inttraces_recadre.py leaves it;
# the other files are pristine (OCCT b8f597c677).
TARGETS = (
    (
        'src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_Builder_0.cxx',
        'fdf71e0ae2f0698a36d6322997595be204e601c0f6627b115e05f6656921af99',
        'b9acf68a4a73da4943eb882238feae6bf98f8cc311f9331757fd4189346ab115',
        (
            (
"""\

#include <AppParCurves_MultiBSpCurve.hxx>
#include <Approx_SameParameter.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_HVertex.hxx>
""",
"""\

#include <AppParCurves_MultiBSpCurve.hxx>
#include <Approx_SameParameter.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_HVertex.hxx>
""",
            ),
            (
"""\
  return true;
}

//=================================================================================================

Standard_EXPORT void ChFi3d_PerformElSpine(occ::handle<ChFiDS_ElSpine>& HES,
""",
"""\
  return true;
}

//=======================================================================
// function : ChFi3d_MaxCurvature
// purpose  : Largest curvature of theCurve, sampled in each knot span on
//            the knot spans from theFirstKnot to theLastKnot (indices,
//            clamped), each sampled from inside so as to see both sides of
//            each knot. Used to tell whether a knot removal has made the
//            curve fold on itself.
//=======================================================================
static double ChFi3d_MaxCurvature(const occ::handle<Geom_BSplineCurve>& theCurve,
                                  const int                             theFirstKnot,
                                  const int                             theLastKnot)
{
  const int    aNbSamples = 200;
  const int    aK0        = std::max(theFirstKnot, theCurve->FirstUKnotIndex());
  const int    aK1        = std::min(theLastKnot, theCurve->LastUKnotIndex());
  double       aMax       = 0.;
  gp_Pnt       aP;
  gp_Vec       aD1, aD2;
  for (int k = aK0; k < aK1; ++k)
  {
    const double a = theCurve->Knot(k), b = theCurve->Knot(k + 1);
    for (int i = 0; i < aNbSamples; ++i)
    {
      theCurve->D2(a + (b - a) * (i + 0.5) / aNbSamples, aP, aD1, aD2);
      const double aV = aD1.Magnitude();
      if (aV <= gp::Resolution())
      {
        return Precision::Infinite();
      }
      aMax = std::max(aMax, aD1.Crossed(aD2).Magnitude() / (aV * aV * aV));
    }
  }
  return aMax;
}

//=======================================================================
// function : ChFi3d_RemoveKnot
// purpose  : BSpline->RemoveKnot(theIndex, theMult, theTol), except that,
//            when theIsChecked, the removal is undone if the curve is
//            smooth (tangent continuous) at the knot and the removal makes
//            the curvature near it more than 10 times its largest value.
//            Removing a knot to make a curve C2 in its parameter, where the
//            parametric speed changes fast (as where intersection edges
//            meet), can only be done by folding the curve into a near cusp
//            (seen: curvature 1e5 on a curve of curvature 0.4 at most,
//            within 1 micron of it); smoothing a real tangent kink, which
//            the walking cannot follow, is kept.
//=======================================================================
static void ChFi3d_RemoveKnot(occ::handle<Geom_BSplineCurve>& theCurve,
                              const int                       theIndex,
                              const int                       theMult,
                              const double                    theTol,
                              const bool                      theIsChecked)
{
  if (!theIsChecked)
  {
    theCurve->RemoveKnot(theIndex, theMult, theTol);
    return;
  }
  // The poles a removal moves are within degree spans of the knot.
  const int    aDeg  = theCurve->Degree();
  const int    aK0   = theIndex - aDeg - 1;
  const int    aK1   = theIndex + aDeg + 1;
  const double aU    = theCurve->Knot(theIndex);
  const double aEps  = 1.e-9 * std::max(1., std::abs(aU));
  bool         isKink = false;
  if (theIndex > theCurve->FirstUKnotIndex() || theCurve->IsPeriodic())
  {
    gp_Pnt aP;
    gp_Vec aLeft, aRight;
    theCurve->D1(aU - aEps, aP, aLeft);
    theCurve->D1(aU + aEps, aP, aRight);
    isKink = aLeft.Magnitude() > gp::Resolution() && aRight.Magnitude() > gp::Resolution()
             && aLeft.Angle(aRight) > 1.e-3;
  }
  occ::handle<Geom_BSplineCurve> aCopy = occ::down_cast<Geom_BSplineCurve>(theCurve->Copy());
  if (!aCopy->RemoveKnot(theIndex, theMult, theTol))
  {
    return;
  }
  if (!isKink)
  {
    const double aBefore = ChFi3d_MaxCurvature(theCurve, aK0, aK1);
    const double aAfter  = ChFi3d_MaxCurvature(aCopy, aK0, aK1);
    if (aAfter > 10. * aBefore)
    {
      return;
    }
  }
  theCurve = aCopy;
}

//=======================================================================
// function : ChFi3d_IsFarFromLength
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
//            Returns true if the parameter of theCurve on [theWFirst,
//            theWLast] (the spine's part) drifts from its arc length by more
//            than 1% of that length; theWPerLength is then the length of
//            [theWFirst, theWLast] divided by the length of the curve on it.
//            The elspine is then parametrized by length (exactly: the curve
//            is kept), the first ends of the two ranges matching.
//=======================================================================
static bool ChFi3d_IsFarFromLength(const occ::handle<Geom_BSplineCurve>& theCurve,
                                   const double                          theWFirst,
                                   const double                          theWLast,
                                   const double                          theTol,
                                   double&                               theWPerLength)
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
  theWPerLength = (theWLast - theWFirst) / aLength;
  return aDrift >= 0.01;
}

//=================================================================================================

Standard_EXPORT void ChFi3d_PerformElSpine(occ::handle<ChFiDS_ElSpine>& HES,
""",
            ),
            (
"""\
    }
  }
  //
  int fk, lk, MultMax, ii;
  // Deformation eventuelle pour rendre la spine C2.
  // ou C3 pour des approx C2
""",
"""\
    }
  }
  //
  // If the parameter of the curve is far from its arc length, the elspine
  // is parametrized by length at the end, and the knot removals below are
  // checked (see ChFi3d_RemoveKnot).
  double     aWPerLength = 1.;
  const bool isFarFromLength =
    ChFi3d_IsFarFromLength(BSpline, Wrefdeb, Wreffin, tol, aWPerLength);
  //
  int fk, lk, MultMax, ii;
  // Deformation eventuelle pour rendre la spine C2.
  // ou C3 pour des approx C2
""",
            ),
            (
"""\
  {
    if (BSpline->Multiplicity(ii) > MultMax)
    {
      Bof = BSpline->RemoveKnot(ii, MultMax, std::abs(WL - WF) / 10);
    }
    // See C4
    if (BSpline->Multiplicity(ii) > MultMin)
    {
      Bof = BSpline->RemoveKnot(ii, MultMin, std::abs(WL - WF) * 1.e-4);
    }
  }
  // elspine periodic => BSpline Periodic
""",
"""\
  {
    if (BSpline->Multiplicity(ii) > MultMax)
    {
      ChFi3d_RemoveKnot(BSpline, ii, MultMax, std::abs(WL - WF) / 10, isFarFromLength);
    }
    // See C4
    if (BSpline->Multiplicity(ii) > MultMin)
    {
      ChFi3d_RemoveKnot(BSpline, ii, MultMin, std::abs(WL - WF) * 1.e-4, isFarFromLength);
    }
  }
  // elspine periodic => BSpline Periodic
""",
            ),
            (
"""\
      // modified by NIZNHY-PKV Fri Dec 10 12:20:22 2010ft
      if (iToApproxByC2)
      {
        Bof = BSpline->RemoveKnot(1, MultMax, std::abs(WL - WF) / 10);
      }
      // Bof = BSpline->RemoveKnot(1, MultMax, std::abs(WL-WF)/10);
      // modified by NIZNHY-PKV Mon Dec 13 14:12:54 2010t
""",
"""\
      // modified by NIZNHY-PKV Fri Dec 10 12:20:22 2010ft
      if (iToApproxByC2)
      {
        ChFi3d_RemoveKnot(BSpline, 1, MultMax, std::abs(WL - WF) / 10, isFarFromLength);
      }
      // Bof = BSpline->RemoveKnot(1, MultMax, std::abs(WL-WF)/10);
      // modified by NIZNHY-PKV Mon Dec 13 14:12:54 2010t
""",
            ),
            (
"""\
  // Le Resultat
  ES.SetCurve(BSpline);

  // Temporary
  // gp_Pnt ptgui;
  // gp_Vec d1gui;
""",
"""\
  // Le Resultat
  ES.SetCurve(BSpline);

  // Parametrization by arc length, if the edge curves are far from it.
  if (isFarFromLength)
  {
    // The knot removals and AdjustExtremity have changed the curve: the
    // length is measured again.
    ChFi3d_IsFarFromLength(BSpline, Wrefdeb, Wreffin, tol, aWPerLength);
    const double aUFirst = ES.FirstParameter(), aULast = ES.LastParameter();
    ES.SetLengthParametrization(Wrefdeb, Wrefdeb, aWPerLength, Wrefdeb, Wreffin);
    if (ES.IsLengthParametrized() && !ES.IsPeriodic())
    {
      // The ends stay at the same points.
      ES.FirstParameter(ES.ParameterFromCurve(aUFirst));
      ES.LastParameter(ES.ParameterFromCurve(aULast));
    }
  }

  // Temporary
  // gp_Pnt ptgui;
  // gp_Vec d1gui;
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d_FilBuilder.cxx',
        '67cc3872041aaa944ffc64361ebcbe569f49b43a6a4b3329b071c75d7ae8cbd3',
        'f0be8d887afa09ea9bc0359c67bbc50720771d05e6af5f3666b733e29cdccffe',
        (
            (
"""\
                              50);
      if (Resol.IsDone())
      {
        double Val, racine = Resol.Root();

        Fonc.Value(Resol.Root(), Val);
        if (Val < tolapp3d)
        {
          // the solution (avoiding the risks of confusion)
          if (LesVi.Length() == 0)
""",
"""\
                              50);
      if (Resol.IsDone())
      {
        const double racine = Resol.Root();
        // The root is a minimum of the distance between the iso curves at
        // the boundaries (Fonc is the derivative of half its square, so it
        // vanishes at any minimum): the iso v = racine is punctual only if
        // that distance itself vanishes.
        if (Courbe1->Value(racine).Distance(Courbe2->Value(racine)) < tolapp3d)
        {
          // the solution (avoiding the risks of confusion)
          if (LesVi.Length() == 0)
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKFillet/ChFiDS/ChFiDS_ElSpine.cxx',
        'a6bd4e6c9b71b3ef82cebe8cc52e829d2ded41624ad7d4a9cc4f16f9e5e14fad',
        '070cec93af2ad1908e20bc3bbeb16df520330115edbac9387e1b9a08cce75c16',
        (
            (
"""\
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <Precision.hxx>

IMPLEMENT_STANDARD_RTTIEXT(ChFiDS_ElSpine, Adaptor3d_Curve)

""",
"""\
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#include <Precision.hxx>
#include <gp.hxx>

#include <cmath>

namespace
{
// 8-point Gauss-Legendre rule on [-1, 1].
constexpr int    THE_NB_GAUSS               = 8;
constexpr double THE_GAUSS_X[THE_NB_GAUSS] = {-0.9602898564975363,
                                              -0.7966664774136267,
                                              -0.5255324099163290,
                                              -0.1834346424956498,
                                              0.1834346424956498,
                                              0.5255324099163290,
                                              0.7966664774136267,
                                              0.9602898564975363};
constexpr double THE_GAUSS_W[THE_NB_GAUSS] = {0.1012285362903763,
                                              0.2223810344533745,
                                              0.3137066458778873,
                                              0.3626837833783620,
                                              0.3626837833783620,
                                              0.3137066458778873,
                                              0.2223810344533745,
                                              0.1012285362903763};
// Minimal number of tabulated parameters of a length parametrization.
constexpr int THE_NB_TAB_MIN = 256;
} // namespace

IMPLEMENT_STANDARD_RTTIEXT(ChFiDS_ElSpine, Adaptor3d_Curve)

""",
            ),
            (
"""\
  aCopy->periodic             = periodic;
  aCopy->pfirstsav            = pfirstsav;
  aCopy->plastsav             = plastsav;

  return aCopy;
}
""",
"""\
  aCopy->periodic             = periodic;
  aCopy->pfirstsav            = pfirstsav;
  aCopy->plastsav             = plastsav;
  aCopy->myTabU               = myTabU;
  aCopy->myTabS               = myTabS;
  aCopy->myWRef               = myWRef;
  aCopy->mySRef               = mySRef;
  aCopy->myWPerLength         = myWPerLength;
  aCopy->myUPeriod            = myUPeriod;
  aCopy->myUFirst             = myUFirst;
  aCopy->myULast              = myULast;
  aCopy->myWFirst             = myWFirst;
  aCopy->myWLast              = myWLast;
  aCopy->myDUFirst            = myDUFirst;
  aCopy->myDULast             = myDULast;
  aCopy->myByLength           = myByLength;

  return aCopy;
}
""",
            ),
            (
"""\

int ChFiDS_ElSpine::NbIntervals(const GeomAbs_Shape S) const
{
  return curve.NbIntervals(S);
}

//=================================================================================================

void ChFiDS_ElSpine::Intervals(NCollection_Array1<double>& T, const GeomAbs_Shape S) const
{
  curve.Intervals(T, S);
}

//=================================================================================================
""",
"""\

int ChFiDS_ElSpine::NbIntervals(const GeomAbs_Shape S) const
{
  if (!myByLength)
  {
    return curve.NbIntervals(S);
  }
  NCollection_Sequence<double> aBreaks;
  breaks(S, aBreaks);
  return aBreaks.Length() - 1;
}

//=================================================================================================

void ChFiDS_ElSpine::Intervals(NCollection_Array1<double>& T, const GeomAbs_Shape S) const
{
  if (!myByLength)
  {
    curve.Intervals(T, S);
    return;
  }
  NCollection_Sequence<double> aBreaks;
  breaks(S, aBreaks);
  for (int i = 1; i <= aBreaks.Length(); ++i)
  {
    T(T.Lower() + i - 1) = aBreaks(i);
  }
}

//=================================================================================================
""",
            ),
            (
"""\
                                                  const double Last,
                                                  const double Tol) const
{
  return curve.Trim(First, Last, Tol);
}

""",
"""\
                                                  const double Last,
                                                  const double Tol) const
{
  if (myByLength)
  {
    occ::handle<ChFiDS_ElSpine> aCopy = occ::down_cast<ChFiDS_ElSpine>(ShallowCopy());
    aCopy->pfirst                     = First;
    aCopy->plast                      = Last;
    return aCopy;
  }
  return curve.Trim(First, Last, Tol);
}

""",
            ),
            (
"""\

double ChFiDS_ElSpine::Resolution(const double R3d) const
{
  return curve.Resolution(R3d);
}

""",
"""\

double ChFiDS_ElSpine::Resolution(const double R3d) const
{
  if (myByLength)
  {
    // The speed is 1 / myWPerLength everywhere.
    return R3d * myWPerLength;
  }
  return curve.Resolution(R3d);
}

""",
            ),
            (
"""\

GeomAbs_CurveType ChFiDS_ElSpine::GetType() const
{
  return curve.GetType();
}

""",
"""\

GeomAbs_CurveType ChFiDS_ElSpine::GetType() const
{
  if (myByLength)
  {
    // Line(), BSpline() etc. give the curve in its own parameter.
    return GeomAbs_OtherCurve;
  }
  return curve.GetType();
}

""",
            ),
            (
"""\

gp_Pnt ChFiDS_ElSpine::EvalD0(const double theAbsC) const
{
  return curve.EvalD0(theAbsC);
}

//=================================================================================================

Geom_Curve::ResD1 ChFiDS_ElSpine::EvalD1(const double theAbsC) const
{
  return curve.EvalD1(theAbsC);
}

//=================================================================================================

Geom_Curve::ResD2 ChFiDS_ElSpine::EvalD2(const double theAbsC) const
{
  return curve.EvalD2(theAbsC);
}

//=================================================================================================

Geom_Curve::ResD3 ChFiDS_ElSpine::EvalD3(const double theAbsC) const
{
  return curve.EvalD3(theAbsC);
}

//=================================================================================================
""",
"""\

gp_Pnt ChFiDS_ElSpine::EvalD0(const double theAbsC) const
{
  if (!myByLength)
  {
    return curve.EvalD0(theAbsC);
  }
  double aDU = 0.0;
  return curve.EvalD0(toCurve(theAbsC, aDU));
}

//=================================================================================================

// For the point of the elspine at W, of parameter u(W) on the curve C, with
// v = |C'| and q = 1 / myWPerLength = ds/dW:
//   u'   = q / v
//   u''  = -q^2 (C'.C'') / v^4
//   u''' = -q^2 [(C''.C'' + C'.C''') / v^4 - 4 (C'.C'')^2 / v^6] u'

Geom_Curve::ResD1 ChFiDS_ElSpine::EvalD1(const double theAbsC) const
{
  if (!myByLength)
  {
    return curve.EvalD1(theAbsC);
  }
  double            aDU  = 0.0;
  Geom_Curve::ResD1 aRes = curve.EvalD1(toCurve(theAbsC, aDU));
  const double      aV   = aRes.D1.Magnitude();
  if (aDU > 0.0)
  {
    aRes.D1 *= aDU;
  }
  else if (aV > gp::Resolution())
  {
    aRes.D1 *= 1.0 / (myWPerLength * aV);
  }
  return aRes;
}

//=================================================================================================

Geom_Curve::ResD2 ChFiDS_ElSpine::EvalD2(const double theAbsC) const
{
  if (!myByLength)
  {
    return curve.EvalD2(theAbsC);
  }
  double            aDU  = 0.0;
  Geom_Curve::ResD2 aRes = curve.EvalD2(toCurve(theAbsC, aDU));
  const double      aV   = aRes.D1.Magnitude();
  if (aDU > 0.0)
  {
    aRes.D1 *= aDU;
    aRes.D2 *= aDU * aDU;
  }
  else if (aV > gp::Resolution())
  {
    const double aQ  = 1.0 / myWPerLength;
    const double aU1 = aQ / aV;
    const double aU2 = -aQ * aQ * aRes.D1.Dot(aRes.D2) / (aV * aV * aV * aV);
    const gp_Vec aC1 = aRes.D1;
    aRes.D1          = aC1 * aU1;
    aRes.D2          = aRes.D2 * (aU1 * aU1) + aC1 * aU2;
  }
  return aRes;
}

//=================================================================================================

Geom_Curve::ResD3 ChFiDS_ElSpine::EvalD3(const double theAbsC) const
{
  if (!myByLength)
  {
    return curve.EvalD3(theAbsC);
  }
  double            aDU  = 0.0;
  Geom_Curve::ResD3 aRes = curve.EvalD3(toCurve(theAbsC, aDU));
  const double      aV   = aRes.D1.Magnitude();
  if (aDU > 0.0)
  {
    aRes.D1 *= aDU;
    aRes.D2 *= aDU * aDU;
    aRes.D3 *= aDU * aDU * aDU;
  }
  else if (aV > gp::Resolution())
  {
    const double aQ   = 1.0 / myWPerLength;
    const double aV2  = aV * aV;
    const double aV4  = aV2 * aV2;
    const double aDot = aRes.D1.Dot(aRes.D2);
    const double aU1  = aQ / aV;
    const double aU2  = -aQ * aQ * aDot / aV4;
    const double aU3 =
      -aQ * aQ
      * ((aRes.D2.Dot(aRes.D2) + aRes.D1.Dot(aRes.D3)) / aV4 - 4.0 * aDot * aDot / (aV4 * aV2))
      * aU1;
    const gp_Vec aC1 = aRes.D1;
    const gp_Vec aC2 = aRes.D2;
    aRes.D1          = aC1 * aU1;
    aRes.D2          = aC2 * (aU1 * aU1) + aC1 * aU2;
    aRes.D3          = aRes.D3 * (aU1 * aU1 * aU1) + aC2 * (3.0 * aU1 * aU2) + aC1 * aU3;
  }
  return aRes;
}

//=================================================================================================
""",
            ),
            (
"""\
  occ::handle<Geom_BSplineCurve> bs = occ::down_cast<Geom_BSplineCurve>(curve.Curve());
  if (!bs.IsNull())
  {
    bs->SetOrigin(O, Precision::PConfusion());
    curve.Load(bs);
  }
}
""",
"""\
  occ::handle<Geom_BSplineCurve> bs = occ::down_cast<Geom_BSplineCurve>(curve.Curve());
  if (!bs.IsNull())
  {
    // A length parametrization is unchanged: its table does not depend on
    // the origin, as the periodic curve keeps its point at each parameter.
    bs->SetOrigin(CurveParameter(O), Precision::PConfusion());
    curve.Load(bs);
  }
}
""",
            ),
            (
"""\
void ChFiDS_ElSpine::SetCurve(const occ::handle<Geom_Curve>& C)
{
  curve.Load(C);
}

//=================================================================================================
""",
"""\
void ChFiDS_ElSpine::SetCurve(const occ::handle<Geom_Curve>& C)
{
  curve.Load(C);
  myByLength = false;
}

//=================================================================================================

void ChFiDS_ElSpine::SetLengthParametrization(const double theURef,
                                              const double theWRef,
                                              const double theWPerLength,
                                              const double theUFirst,
                                              const double theULast)
{
  myByLength = false;
  if (theWPerLength <= 0.0)
  {
    return;
  }
  const double aUFirst = curve.FirstParameter();
  myUPeriod            = curve.IsPeriodic() ? curve.Period() : 0.0;
  const double aULast  = curve.IsPeriodic() ? aUFirst + myUPeriod : curve.LastParameter();
  if (aULast - aUFirst <= Precision::PConfusion())
  {
    return;
  }

  // Tabulate the parameters at the breaks of the curve, each span divided
  // evenly so that there are at least THE_NB_TAB_MIN of them.
  const int                  aNbSpans = curve.NbIntervals(GeomAbs_CN);
  NCollection_Array1<double> aBreaks(1, aNbSpans + 1);
  curve.Intervals(aBreaks, GeomAbs_CN);
  aBreaks(1)            = aUFirst;
  aBreaks(aNbSpans + 1) = aULast;
  const int aNbSub      = std::max(2, (THE_NB_TAB_MIN + aNbSpans - 1) / aNbSpans);
  myTabU.Resize(1, aNbSpans * aNbSub + 1, false);
  myTabS.Resize(1, aNbSpans * aNbSub + 1, false);
  int aK = 1;
  for (int i = 1; i <= aNbSpans; ++i)
  {
    for (int j = 0; j < aNbSub; ++j)
    {
      myTabU(aK++) = aBreaks(i) + (aBreaks(i + 1) - aBreaks(i)) * j / aNbSub;
    }
  }
  myTabU(aK) = aULast;
  myTabS(1)  = 0.0;
  for (int i = 2; i <= myTabU.Upper(); ++i)
  {
    myTabS(i) = lengthFrom(i - 1, myTabU(i));
  }
  if (myTabS(myTabS.Upper()) <= Precision::Confusion())
  {
    return;
  }
  myWRef       = theWRef;
  myWPerLength = theWPerLength;
  mySRef       = lengthOf(theURef);
  myDUFirst = myDULast = 0.0;
  myUFirst = myULast = 0.0;
  myByLength         = true;
  if (myUPeriod <= 0.0)
  {
    // Limits strictly inside the curve, at a regular point, else none.
    if (theUFirst > aUFirst && theUFirst < aULast)
    {
      const double aV = curve.EvalD1(theUFirst).D1.Magnitude();
      if (aV > gp::Resolution())
      {
        myUFirst  = theUFirst;
        myWFirst  = ParameterFromCurve(theUFirst);
        myDUFirst = 1.0 / (theWPerLength * aV);
      }
    }
    if (theULast < aULast && theULast > aUFirst)
    {
      const double aV = curve.EvalD1(theULast).D1.Magnitude();
      if (aV > gp::Resolution())
      {
        myULast  = theULast;
        myWLast  = ParameterFromCurve(theULast);
        myDULast = 1.0 / (theWPerLength * aV);
      }
    }
  }
}

//=================================================================================================

double ChFiDS_ElSpine::toCurve(const double theW, double& theDU) const
{
  theDU = 0.0;
  if (myDUFirst > 0.0 && theW < myWFirst)
  {
    theDU = myDUFirst;
    return myUFirst + (theW - myWFirst) * myDUFirst;
  }
  if (myDULast > 0.0 && theW > myWLast)
  {
    theDU = myDULast;
    return myULast + (theW - myWLast) * myDULast;
  }
  return CurveParameter(theW);
}

//=================================================================================================

void ChFiDS_ElSpine::breaks(const GeomAbs_Shape theS, NCollection_Sequence<double>& theBreaks) const
{
  // The length parametrization of a regular curve is as smooth as the
  // curve, so the breaks are those of the curve, reparametrized, plus the
  // limits of the length parametrization, where W is only C1 in U.
  const int                  aNb = curve.NbIntervals(theS);
  NCollection_Array1<double> aT(1, aNb + 1);
  curve.Intervals(aT, theS);
  const bool isC2 = theS >= GeomAbs_C2;
  for (int i = 1; i <= aNb + 1; ++i)
  {
    const double aW = ParameterFromCurve(aT(i));
    if (isC2 && myDUFirst > 0.0 && i > 1 && theBreaks.Last() < myWFirst && aW > myWFirst)
    {
      theBreaks.Append(myWFirst);
    }
    if (isC2 && myDULast > 0.0 && i > 1 && theBreaks.Last() < myWLast && aW > myWLast)
    {
      theBreaks.Append(myWLast);
    }
    theBreaks.Append(aW);
  }
}

//=================================================================================================

bool ChFiDS_ElSpine::IsLengthParametrized() const
{
  return myByLength;
}

//=================================================================================================

double ChFiDS_ElSpine::lengthFrom(const int theIndex, const double theU) const
{
  // myTabS(theIndex) plus the signed length from myTabU(theIndex) to theU.
  const double aU0   = myTabU(theIndex);
  const double aHalf = 0.5 * (theU - aU0);
  const double aMid  = aU0 + aHalf;
  double       aSum  = 0.0;
  for (int i = 0; i < THE_NB_GAUSS; ++i)
  {
    aSum += THE_GAUSS_W[i] * curve.EvalD1(aMid + aHalf * THE_GAUSS_X[i]).D1.Magnitude();
  }
  return myTabS(theIndex) + aHalf * aSum;
}

//=================================================================================================

double ChFiDS_ElSpine::lengthOf(const double theU) const
{
  const int aLow = myTabU.Lower(), aUp = myTabU.Upper();
  double    aU = theU, aShift = 0.0;
  if (myUPeriod > 0.0)
  {
    const double aNb = std::floor((theU - myTabU(aLow)) / myUPeriod);
    aU               = theU - aNb * myUPeriod;
    aShift           = aNb * myTabS(aUp);
  }
  // Last tabulated parameter not above aU, among all but the last one.
  int i0 = aLow, i1 = aUp - 1;
  while (i0 < i1)
  {
    const int aMid = (i0 + i1 + 1) / 2;
    if (myTabU(aMid) <= aU)
    {
      i0 = aMid;
    }
    else
    {
      i1 = aMid - 1;
    }
  }
  return aShift + lengthFrom(i0, aU);
}

//=================================================================================================

double ChFiDS_ElSpine::ParameterFromCurve(const double theU) const
{
  if (!myByLength)
  {
    return theU;
  }
  if (myDUFirst > 0.0 && theU < myUFirst)
  {
    return myWFirst + (theU - myUFirst) / myDUFirst;
  }
  if (myDULast > 0.0 && theU > myULast)
  {
    return myWLast + (theU - myULast) / myDULast;
  }
  return myWRef + (lengthOf(theU) - mySRef) * myWPerLength;
}

//=================================================================================================

double ChFiDS_ElSpine::CurveParameter(const double theW) const
{
  if (!myByLength)
  {
    return theW;
  }
  if (myDUFirst > 0.0 && theW < myWFirst)
  {
    return myUFirst + (theW - myWFirst) * myDUFirst;
  }
  if (myDULast > 0.0 && theW > myWLast)
  {
    return myULast + (theW - myWLast) * myDULast;
  }
  const int aLow = myTabS.Lower(), aUp = myTabS.Upper();
  double    aS = mySRef + (theW - myWRef) / myWPerLength, aShift = 0.0;
  if (myUPeriod > 0.0)
  {
    const double aNb = std::floor(aS / myTabS(aUp));
    aS -= aNb * myTabS(aUp);
    aShift = aNb * myUPeriod;
  }
  // Last tabulated length not above aS, among all but the last one.
  int i0 = aLow, i1 = aUp - 1;
  while (i0 < i1)
  {
    const int aMid = (i0 + i1 + 1) / 2;
    if (myTabS(aMid) <= aS)
    {
      i0 = aMid;
    }
    else
    {
      i1 = aMid - 1;
    }
  }
  // Newton from the linear interpolation; when aS is within the table, the
  // root is kept inside its bracket (bisecting if a step leaves it).
  const double aUa = myTabU(i0), aUb = myTabU(i0 + 1);
  const double aSa = myTabS(i0), aSb = myTabS(i0 + 1);
  const bool   isInside = aS >= aSa && aS <= aSb;
  const double aTolS    = 1.e-14 * std::max(1.0, myTabS(aUp));
  double       aU       = aUa + (aUb - aUa) * (aS - aSa) / (aSb - aSa);
  double       aLo = aUa, aHi = aUb;
  for (int anIter = 0; anIter < 50; ++anIter)
  {
    const double aF = lengthFrom(i0, aU) - aS;
    if (std::abs(aF) <= aTolS)
    {
      break;
    }
    if (isInside)
    {
      (aF > 0.0 ? aHi : aLo) = aU;
    }
    const double aV    = curve.EvalD1(aU).D1.Magnitude();
    double       aNext = aV > gp::Resolution() ? aU - aF / aV : 0.5 * (aLo + aHi);
    if (isInside && (aNext <= aLo || aNext >= aHi))
    {
      aNext = 0.5 * (aLo + aHi);
    }
    const bool isConverged = std::abs(aNext - aU) <= 1.e-15 * (1.0 + std::abs(aU));
    aU                     = aNext;
    if (isConverged)
    {
      break;
    }
  }
  return aU + aShift;
}

//=================================================================================================
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKFillet/ChFiDS/ChFiDS_ElSpine.hxx',
        '23ff4e333b27635cf07207bf44108987199f1a8dba7048c316d85ecfb170ba22',
        '4d41e95785fed0bf0728430b8bd6e2fd0b5b7242e2667a34b5dc37398168e254',
        (
            (
"""\

  Standard_EXPORT void AddVertexWithTangent(const gp_Ax1& anAx1);

  Standard_EXPORT void SetCurve(const occ::handle<Geom_Curve>& C);

  Standard_EXPORT const occ::handle<ChFiDS_SurfData>& Previous() const;

  Standard_EXPORT occ::handle<ChFiDS_SurfData>& ChangePrevious();
""",
"""\

  Standard_EXPORT void AddVertexWithTangent(const gp_Ax1& anAx1);

  //! Sets the curve; the parameter of the elspine is then the parameter of C.
  Standard_EXPORT void SetCurve(const occ::handle<Geom_Curve>& C);

  //! Makes the parameter of the elspine follow the length along its curve,
  //! the curve itself being kept as it is: the point at parameter W is the
  //! point of the curve whose signed length from the point at curve
  //! parameter theURef is (W - theWRef) / theWPerLength. Derivatives are
  //! those of the curve so reparametrized. A periodic curve stays periodic,
  //! its period in W being its length times theWPerLength.
  //! On a curve which is not periodic, the parametrization by length is
  //! limited to the curve parameters [theUFirst, theULast]: beyond them W
  //! stays proportional to the curve parameter, with the derivative it has
  //! at theUFirst or theULast, so that W is C1 in the curve parameter.
  //! SetCurve() cancels it.
  Standard_EXPORT void SetLengthParametrization(const double theURef,
                                                const double theWRef,
                                                const double theWPerLength,
                                                const double theUFirst,
                                                const double theULast);

  //! Returns true if SetLengthParametrization() is in effect.
  Standard_EXPORT bool IsLengthParametrized() const;

  //! Returns the parameter of the elspine at the point of parameter theU on
  //! its curve (theU itself if the elspine is not length parametrized).
  Standard_EXPORT double ParameterFromCurve(const double theU) const;

  //! Returns the parameter on the curve of the point of parameter theW of the
  //! elspine (theW itself if the elspine is not length parametrized).
  Standard_EXPORT double CurveParameter(const double theW) const;

  Standard_EXPORT const occ::handle<ChFiDS_SurfData>& Previous() const;

  Standard_EXPORT occ::handle<ChFiDS_SurfData>& ChangePrevious();
""",
            ),
            (
"""\
  bool                         periodic;
  double                       pfirstsav;
  double                       plastsav;
};

#endif // _ChFiDS_ElSpine_HeaderFile
""",
"""\
  bool                         periodic;
  double                       pfirstsav;
  double                       plastsav;

  // Length parametrization: the signed length from myTabU(1) is tabulated at
  // the parameters myTabU (as myTabS) and integrated by Gauss between them.
  double lengthFrom(const int theIndex, const double theU) const;
  double lengthOf(const double theU) const;
  // Parameter on the curve of theW; theDU is dU/dW where it is constant
  // (beyond the limits of the length parametrization), 0 elsewhere.
  double toCurve(const double theW, double& theDU) const;
  // Breaks of continuity theS, in W.
  void   breaks(const GeomAbs_Shape theS, NCollection_Sequence<double>& theBreaks) const;

  NCollection_Array1<double> myTabU;
  NCollection_Array1<double> myTabS;
  double                     myWRef       = 0.0;
  double                     mySRef       = 0.0;
  double                     myWPerLength = 1.0;
  double                     myUPeriod    = 0.0;
  // Limits of the length parametrization (curve and elspine parameters)
  // and dU/dW beyond them.
  double                     myUFirst     = 0.0;
  double                     myULast      = 0.0;
  double                     myWFirst     = 0.0;
  double                     myWLast      = 0.0;
  double                     myDUFirst    = 0.0;
  double                     myDULast     = 0.0;
  bool                       myByLength   = false;
};

#endif // _ChFiDS_ElSpine_HeaderFile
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
            print("  OCCT drifted — re-verify the elspine defects by hand and")
            print("  reseed the hashes in src/patches/patch_chfi3d_elspine_arclength.py.")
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
        print("  The elspine follows the spine's abscissa by length, exactly.")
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
