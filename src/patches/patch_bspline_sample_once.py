#!/usr/bin/env python3
"""Idempotently patch Adaptor3d_TopolTool, GeomGridEval_BSplineSurface and
IntCurveSurface_TheHCurveTool — B-spline samplers evaluate each point once,
and a grid shares each span's cache between its U parameters.

THE WASTE (upstream OCCT, in the pinned b8f597c677):

Three samplers of B-spline geometry evaluated the same points many times,
and a B-spline adaptor caches one span, so jumping between points rebuilt
the cache over and over:

- Adaptor3d_TopolTool::BSplSamplePnts tests each run of grid points against
  the line through its ends, and for each new end evaluated again every
  point before it, along each row and then each column.
- IntCurveSurface_TheHCurveTool::SamplePars did the same along a curve, with
  Geom_BSplineCurve::Value, which has no cache at all.
- GeomGridEval_BSplineSurface's cached grid evaluation walked the grid U by
  U and built the cache again at each V span of each U parameter.

Master 4dbfdcc448 already evaluates each point once along each isoline in
BSplSamplePnts (#1640) and groups a grid's parameters by span (#1511);
SamplePars there is as in 8.0.1.

THE FIX — each grid point and curve sample point is evaluated once, when
first needed, and kept; the grid is filled run of V parameters by run, and
its cache is rebuilt only when the spans BuildCache would locate change. The
value at a point doesn't depend on which span was cached before, so results
are the same to the bit: shkeetz's Gutter against its Support (fillet
surfaces of degree 14, 3 x 483 poles) gives the same general fuse, file for
file, with 12.7 % fewer instructions in the pave filler and the fuse. The
GTest MultiSpanSurface_GridEqualsItsRows checks a grid against its rows
evaluated alone, bit for bit.

The DRAW groups boolean, blend, hlr and offset (6744 cases) give the same
results with and without it; all 7278 GTests pass.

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
        'src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_TheHCurveTool.cxx',
        '7b4c871570bc9cfce6639915449e0a6f664ee5e2a6c0d7b8c90855282a37982c',
        '6644a9d38542e69128a563283a0fdd12b565248dc5107b39c189b422ec90a0b6',
        (
            (
"""\
  double tol    = std::max(0.01 * aDefl2, 1.e-9);
  int    l;

  int NbSamples = 2;
  aFlg(1)       = true;
  aFlg(nbsu)    = true;
""",
"""\
  double tol    = std::max(0.01 * aDefl2, 1.e-9);
  int    l;

  // The analysis visits each sample point many times: evaluate each once, when first needed.
  NCollection_Array1<gp_Pnt> aPnts(1, nbsu);
  NCollection_Array1<bool>   aDone(1, nbsu);
  aDone.Init(false);
  const auto aValue = [&](const int theI) -> const gp_Pnt& {
    if (!aDone(theI))
    {
      aPnts(theI) = aBC->Value(aPars(theI));
      aDone(theI) = true;
    }
    return aPnts(theI);
  };

  int NbSamples = 2;
  aFlg(1)       = true;
  aFlg(nbsu)    = true;
""",
            ),
            (
"""\
      continue;
    }

    t2        = aPars(j);
    gp_Pnt p1 = aBC->Value(t2);
    for (k = j + 2; k <= nbsu; ++k)
    {
      t2        = aPars(k);
      gp_Pnt p2 = aBC->Value(t2);

      if (p1.SquareDistance(p2) <= tol)
      {
""",
"""\
      continue;
    }

    const gp_Pnt& p1 = aValue(j);
    for (k = j + 2; k <= nbsu; ++k)
    {
      const gp_Pnt& p2 = aValue(k);

      if (p1.SquareDistance(p2) <= tol)
      {
""",
            ),
            (
"""\
          break;
        }

        gp_Pnt pp = aBC->Value(aPars(l));
        double d  = lin.SquareDistance(pp);

        if (d <= aDefl2)
""",
"""\
          break;
        }

        const gp_Pnt& pp = aValue(l);
        double d  = lin.SquareDistance(pp);

        if (d <= aDefl2)
""",
            ),
        ),
    ),
    (
        'src/ModelingData/TKG3d/Adaptor3d/Adaptor3d_TopolTool.cxx',
        '7f341ccf5cea400584b85b3506bcd3fc871f629594c94450aa680fb360a49777',
        'b65e6f412a4b0785d9fb96f6a02ee1df222eb68cca13c4d610d8a4df305f8420',
        (
            (
"""\

  // Analysis of deflection

  double aDefl2 = std::max(theDefl * theDefl, 1.e-9);
  double tol    = std::max(0.01 * aDefl2, 1.e-9);
  int    l;
""",
"""\

  // Analysis of deflection

  // The analysis visits each grid point many times, and a B-spline adaptor caches one span,
  // which jumping between points rebuilds. The value at a point doesn't depend on which span
  // is cached, so each point is evaluated once, when first needed, and kept.
  NCollection_Array2<gp_Pnt> aGridPnts(1, nbsu, 1, nbsv);
  NCollection_Array2<bool>   aGridDone(1, nbsu, 1, nbsv);
  aGridDone.Init(false);
  const auto aGridValue = [&](const int theIU, const int theIV) -> const gp_Pnt& {
    if (!aGridDone(theIU, theIV))
    {
      aGridPnts(theIU, theIV) = myS->Value(anUPars(theIU), aVPars(theIV));
      aGridDone(theIU, theIV) = true;
    }
    return aGridPnts(theIU, theIV);
  };

  double aDefl2 = std::max(theDefl * theDefl, 1.e-9);
  double tol    = std::max(0.01 * aDefl2, 1.e-9);
  int    l;
""",
            ),
            (
"""\
  // myNbSamplesU = 2;
  for (i = 1; i <= nbsv; ++i)
  {
    t1         = aVPars(i);
    j          = 1;
    bool bCont = true;
    while (j < nbsu - 1 && bCont)
""",
"""\
  // myNbSamplesU = 2;
  for (i = 1; i <= nbsv; ++i)
  {
    j          = 1;
    bool bCont = true;
    while (j < nbsu - 1 && bCont)
""",
            ),
            (
"""\
        continue;
      }

      t2        = anUPars(j);
      gp_Pnt p1 = myS->Value(t2, t1);
      for (k = j + 2; k <= nbsu; ++k)
      {
        t2        = anUPars(k);
        gp_Pnt p2 = myS->Value(t2, t1);
        // gce_MakeLin MkLin(p1, p2);
        // const gp_Lin& lin = MkLin.Value();

""",
"""\
        continue;
      }

      const gp_Pnt& p1 = aGridValue(j, i);
      for (k = j + 2; k <= nbsu; ++k)
      {
        const gp_Pnt& p2 = aGridValue(k, i);
        // gce_MakeLin MkLin(p1, p2);
        // const gp_Lin& lin = MkLin.Value();

""",
            ),
            (
"""\
            break;
          }

          gp_Pnt pp = myS->Value(anUPars(l), t1);
          double d  = lin.SquareDistance(pp);

          if (d <= aDefl2)
""",
"""\
            break;
          }

          const gp_Pnt& pp = aGridValue(l, i);
          double d  = lin.SquareDistance(pp);

          if (d <= aDefl2)
""",
            ),
            (
"""\
  // myNbSamplesV = 2;
  for (i = 1; i <= nbsu; ++i)
  {
    t1         = anUPars(i);
    j          = 1;
    bool bCont = true;
    while (j < nbsv - 1 && bCont)
""",
"""\
  // myNbSamplesV = 2;
  for (i = 1; i <= nbsu; ++i)
  {
    j          = 1;
    bool bCont = true;
    while (j < nbsv - 1 && bCont)
""",
            ),
            (
"""\
        continue;
      }

      t2        = aVPars(j);
      gp_Pnt p1 = myS->Value(t1, t2);
      for (k = j + 2; k <= nbsv; ++k)
      {
        t2        = aVPars(k);
        gp_Pnt p2 = myS->Value(t1, t2);

        if (p1.SquareDistance(p2) <= tol)
        {
""",
"""\
        continue;
      }

      const gp_Pnt& p1 = aGridValue(i, j);
      for (k = j + 2; k <= nbsv; ++k)
      {
        const gp_Pnt& p2 = aGridValue(i, k);

        if (p1.SquareDistance(p2) <= tol)
        {
""",
            ),
            (
"""\
            break;
          }

          gp_Pnt pp = myS->Value(t1, aVPars(l));
          double d  = lin.SquareDistance(pp);

          if (d <= aDefl2)
""",
"""\
            break;
          }

          const gp_Pnt& pp = aGridValue(i, l);
          double d  = lin.SquareDistance(pp);

          if (d <= aDefl2)
""",
            ),
        ),
    ),
    (
        'src/ModelingData/TKG3d/GTests/GeomGridEval_BSplineSurface_Test.cxx',
        'd788bb6518f54d6442c03b3496386776a2431688d29fca2bd8095244c6fc1669',
        'cabc299d5b8de8320bfe179c7d1ce1ff8680a8c1553d9b7c33fe424f4bd93e19',
        (
            (
"""\
  }
}

TEST(GeomGridEval_BSplineSurfaceTest, HigherDegree)
{
  NCollection_Array2<gp_Pnt> aPoles(1, 4, 1, 4);
""",
"""\
  }
}

// A grid shares each span's cache between its U parameters: every value must be the same, to the
// bit, as when each row is evaluated alone.
TEST(GeomGridEval_BSplineSurfaceTest, MultiSpanSurface_GridEqualsItsRows)
{
  occ::handle<Geom_BSplineSurface> aSurf = CreateMultiSpanBSplineSurface();
  GeomGridEval_BSplineSurface      anEval(aSurf);

  NCollection_Array1<double> aUParams = CreateUniformParams(0.0, 1.0, 21);
  NCollection_Array1<double> aVParams = CreateUniformParams(0.0, 1.0, 21);

  NCollection_Array2<gp_Pnt>               aGrid   = anEval.EvaluateGrid(aUParams, aVParams);
  NCollection_Array2<GeomGridEval::SurfD1> aGridD1 = anEval.EvaluateGridD1(aUParams, aVParams);

  const auto isSame = [](const gp_XYZ& theA, const gp_XYZ& theB) {
    return theA.X() == theB.X() && theA.Y() == theB.Y() && theA.Z() == theB.Z();
  };
  for (int iU = 1; iU <= 21; ++iU)
  {
    NCollection_Array1<double> aRowU(1, 1);
    aRowU.SetValue(1, aUParams.Value(iU));
    NCollection_Array2<gp_Pnt>               aRow   = anEval.EvaluateGrid(aRowU, aVParams);
    NCollection_Array2<GeomGridEval::SurfD1> aRowD1 = anEval.EvaluateGridD1(aRowU, aVParams);
    for (int iV = 1; iV <= 21; ++iV)
    {
      EXPECT_TRUE(isSame(aGrid.Value(iU, iV).XYZ(), aRow.Value(1, iV).XYZ()));
      EXPECT_TRUE(isSame(aGridD1.Value(iU, iV).Point.XYZ(), aRowD1.Value(1, iV).Point.XYZ()));
      EXPECT_TRUE(isSame(aGridD1.Value(iU, iV).D1U.XYZ(), aRowD1.Value(1, iV).D1U.XYZ()));
      EXPECT_TRUE(isSame(aGridD1.Value(iU, iV).D1V.XYZ(), aRowD1.Value(1, iV).D1V.XYZ()));
    }
  }
}

TEST(GeomGridEval_BSplineSurfaceTest, HigherDegree)
{
  NCollection_Array2<gp_Pnt> aPoles(1, 4, 1, 4);
""",
            ),
        ),
    ),
    (
        'src/ModelingData/TKG3d/GeomGridEval/GeomGridEval_BSplineSurface.cxx',
        '83b6f4e8aa61e9bc2cac8bdcdcf6706410864fded1062037199b408731f828c1',
        '48fd972cef605882b5a777cc63f3a5aa34fa905ba2413efc585d29217bae6fd6',
        (
            (
"""\
#include <GeomGridEval_BSplineSurface.hxx>

#include <BSplCLib.hxx>
#include <BSplSLib.hxx>
#include <gp_Pnt.hxx>
#include <NCollection_Array1.hxx>
""",
"""\
#include <GeomGridEval_BSplineSurface.hxx>

#include <BSplCLib.hxx>
#include <BSplCLib_CacheParams.hxx>
#include <BSplSLib.hxx>
#include <gp_Pnt.hxx>
#include <NCollection_Array1.hxx>
""",
            ),
            (
"""\
                                                          *theData.VFlatKnots,
                                                          theData.Weights);

  int    aPrevUSpan    = -1;
  int    aUSpanSize    = 0;
  double aUSpanMid     = 0.0;
  double aUSpanHalfLen = 1.0;
  double aUSpanEnd     = 0.0; // upper flat-knot boundary of current U span

  for (int ui = 0; ui < aNbU; ++ui)
  {
    const double aU     = theUParams.Value(aLowU + ui);
    double       aAdjU  = aU;
    int          aUSpan = 0;

    // Skip locateSpan when parameter is still within current U span.
    if (!theData.IsUPeriodic && aPrevUSpan >= 0 && aU < aUSpanEnd)
    {
      aAdjU  = aU;
      aUSpan = aPrevUSpan;
    }
    else
    {
      locateSpan(aU, *theData.UFlatKnots, theData.UDegree, theData.IsUPeriodic, aAdjU, aUSpan);
    }

    if (aUSpan != aPrevUSpan)
    {
      aPrevUSpan = aUSpan;
      aUSpanEnd  = theData.UFlatKnots->Value(aUSpan + 1);
      aUSpanSize = countSpanSize(theUParams,
                                 *theData.UFlatKnots,
                                 theData.UDegree,
                                 theData.IsUPeriodic,
                                 ui,
                                 aUSpan);
      computeSpanCoeffs(*theData.UFlatKnots, aUSpan, aUSpanMid, aUSpanHalfLen);
    }

    int    aPrevVSpan    = -1;
    int    aVSpanSize    = 0;
    double aVSpanMid     = 0.0;
    double aVSpanHalfLen = 1.0;
    bool   aUseCache     = false;
    double aVSpanEnd     = 0.0; // upper flat-knot boundary of current V span

    for (int vi = 0; vi < aNbV; ++vi)
    {
      const double aV     = theVParams.Value(aLowV + vi);
      double       aAdjV  = aV;
      int          aVSpan = 0;

      // Skip locateSpan when parameter is still within current V span.
      if (!theData.IsVPeriodic && aPrevVSpan >= 0 && aV < aVSpanEnd)
      {
        aAdjV  = aV;
        aVSpan = aPrevVSpan;
      }
      else
      {
        locateSpan(aV, *theData.VFlatKnots, theData.VDegree, theData.IsVPeriodic, aAdjV, aVSpan);
      }

      if (aVSpan != aPrevVSpan)
      {
        aPrevVSpan = aVSpan;
        aVSpanEnd  = theData.VFlatKnots->Value(aVSpan + 1);
        aVSpanSize = countSpanSize(theVParams,
                                   *theData.VFlatKnots,
                                   theData.VDegree,
                                   theData.IsVPeriodic,
                                   vi,
                                   aVSpan);
        computeSpanCoeffs(*theData.VFlatKnots, aVSpan, aVSpanMid, aVSpanHalfLen);

        aUseCache = (aUSpanSize * aVSpanSize >= THE_CACHE_THRESHOLD);
        if (aUseCache)
        {
          aCache->BuildCache(aAdjU,
                             aAdjV,
                             *theData.UFlatKnots,
                             *theData.VFlatKnots,
                             *theData.Poles,
                             theData.Weights);
        }
      }

      ResultT aResult;
      if (aUseCache)
      {
        const double aLocalU = (aAdjU - aUSpanMid) / aUSpanHalfLen;
        const double aLocalV = (aAdjV - aVSpanMid) / aVSpanHalfLen;
        theCacheEval(aCache, aLocalU, aLocalV, aResult);
      }
      else
      {
        theDirectEval(theData, aAdjU, aAdjV, aUSpan, aVSpan, aResult);
      }
      aGrid.SetValue(ui + 1, vi + 1, aResult);
    }
  }

  return aGrid;
""",
"""\
                                                          *theData.VFlatKnots,
                                                          theData.Weights);

  // A cache holds one pair of spans, and building it is the costly part. Each U parameter's span
  // data and each run of V parameters in one span are worked out first, then the grid is filled
  // run by run, so U parameters in one span share a cache instead of building it again for each.
  // The cache is rebuilt whenever the spans it would be built for change, from the same
  // parameters as before, and its content depends only on those spans: every value is the same.
  struct ParamSpan
  {
    double Adjusted; // parameter as located in its span
    int    Span;     // span used for local coordinates
    int    SpanSize; // number of parameters counted in the span from its first one
    double Mid;      // middle of the span
    double HalfLen;  // half of the span's length
    int    CacheKey; // span the cache locates for this parameter
  };

  BSplCLib_CacheParams aCacheParamsU(theData.UDegree, theData.IsUPeriodic, *theData.UFlatKnots);
  BSplCLib_CacheParams aCacheParamsV(theData.VDegree, theData.IsVPeriodic, *theData.VFlatKnots);
  const auto cacheSpan = [](BSplCLib_CacheParams&             theParams,
                            const NCollection_Array1<double>& theFlatKnots,
                            const double                      theParam) {
    double aParam = theParams.PeriodicNormalization(theParam);
    theParams.LocateParameter(aParam, theFlatKnots);
    return theParams.SpanIndex;
  };

  // Spans of the parameters in one direction, as the row-by-row walk located them.
  const auto locateAll = [&](const NCollection_Array1<double>& theParams,
                             const NCollection_Array1<double>& theFlatKnots,
                             const int                         theDegree,
                             const bool                        theIsPeriodic,
                             NCollection_Array1<ParamSpan>&    theSpans,
                             NCollection_Array1<bool>&         theIsRunStart) {
    const int aLow      = theParams.Lower();
    int       aPrevSpan = -1;
    int       aSpanSize = 0;
    double    aMid = 0.0, aHalfLen = 1.0, aSpanEnd = 0.0;
    for (int i = 0; i < theParams.Length(); ++i)
    {
      const double aParam = theParams.Value(aLow + i);
      double       aAdj   = aParam;
      int          aSpan  = 0;
      // Skip locateSpan when parameter is still within current span.
      if (!theIsPeriodic && aPrevSpan >= 0 && aParam < aSpanEnd)
      {
        aSpan = aPrevSpan;
      }
      else
      {
        locateSpan(aParam, theFlatKnots, theDegree, theIsPeriodic, aAdj, aSpan);
      }
      theIsRunStart(i) = (aSpan != aPrevSpan);
      if (aSpan != aPrevSpan)
      {
        aPrevSpan = aSpan;
        aSpanEnd  = theFlatKnots.Value(aSpan + 1);
        aSpanSize = countSpanSize(theParams, theFlatKnots, theDegree, theIsPeriodic, i, aSpan);
        computeSpanCoeffs(theFlatKnots, aSpan, aMid, aHalfLen);
      }
      theSpans(i) = {aAdj, aSpan, aSpanSize, aMid, aHalfLen, 0};
    }
  };

  NCollection_Array1<ParamSpan> aUSpans(0, aNbU - 1), aVSpans(0, aNbV - 1);
  NCollection_Array1<bool>      aUIsRunStart(0, aNbU - 1), aVIsRunStart(0, aNbV - 1);
  locateAll(theUParams,
            *theData.UFlatKnots,
            theData.UDegree,
            theData.IsUPeriodic,
            aUSpans,
            aUIsRunStart);
  locateAll(theVParams,
            *theData.VFlatKnots,
            theData.VDegree,
            theData.IsVPeriodic,
            aVSpans,
            aVIsRunStart);
  for (int ui = 0; ui < aNbU; ++ui)
  {
    aUSpans(ui).CacheKey = cacheSpan(aCacheParamsU, *theData.UFlatKnots, aUSpans(ui).Adjusted);
  }

  int aCachedUKey = -1, aCachedVKey = -1;
  for (int aRunStart = 0; aRunStart < aNbV;)
  {
    int aRunEnd = aRunStart + 1;
    while (aRunEnd < aNbV && !aVIsRunStart(aRunEnd))
    {
      ++aRunEnd;
    }
    const ParamSpan& aRun  = aVSpans(aRunStart);
    const int        aVKey = cacheSpan(aCacheParamsV, *theData.VFlatKnots, aRun.Adjusted);

    for (int ui = 0; ui < aNbU; ++ui)
    {
      const ParamSpan& aU        = aUSpans(ui);
      const bool       aUseCache = (aU.SpanSize * aRun.SpanSize >= THE_CACHE_THRESHOLD);
      if (aUseCache && (aU.CacheKey != aCachedUKey || aVKey != aCachedVKey))
      {
        aCache->BuildCache(aU.Adjusted,
                           aRun.Adjusted,
                           *theData.UFlatKnots,
                           *theData.VFlatKnots,
                           *theData.Poles,
                           theData.Weights);
        aCachedUKey = aU.CacheKey;
        aCachedVKey = aVKey;
      }
      for (int vi = aRunStart; vi < aRunEnd; ++vi)
      {
        const ParamSpan& aV = aVSpans(vi);
        ResultT          aResult;
        if (aUseCache)
        {
          const double aLocalU = (aU.Adjusted - aU.Mid) / aU.HalfLen;
          const double aLocalV = (aV.Adjusted - aV.Mid) / aV.HalfLen;
          theCacheEval(aCache, aLocalU, aLocalV, aResult);
        }
        else
        {
          theDirectEval(theData, aU.Adjusted, aV.Adjusted, aU.Span, aV.Span, aResult);
        }
        aGrid.SetValue(ui + 1, vi + 1, aResult);
      }
    }
    aRunStart = aRunEnd;
  }

  return aGrid;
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
            print("  OCCT drifted — re-verify the sampling by hand and")
            print("  reseed the hashes in src/patches/patch_bspline_sample_once.py.")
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
        print("  B-spline samplers evaluate each point once.")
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
