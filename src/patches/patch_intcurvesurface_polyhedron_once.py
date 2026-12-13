#!/usr/bin/env python3
"""Idempotently patch IntCurveSurface_HInter and IntCurveSurface_Inter.pxx — a
curve-surface intersection samples the surface into its polyhedron once per
surface interval, not once per C2 interval of the curve.

THE WASTE (upstream OCCT, in the pinned b8f597c677; master 4dbfdcc448 has
the same loop, in files changed since):

IntCurveSurface_HInter::Perform splits the surface into intervals and, for a
B-spline curve with several C2 intervals, intersects it one interval at a
time against each. For every curve interval, InternalPerformPolygonBounds
built the surface's polyhedron anew (Adaptor3d_TopolTool::BSplSamplePnts,
then evaluating the surface on the sample grid), though the polyhedron
depends on the surface and its bounds alone: n x m polyhedra for a curve of
n intervals against a surface of m, instead of m.

IntTools_BeanFaceIntersector::ComputeAroundExactIntersection meets this in
every edge-face interference of a boolean. Where two solids are built to
touch (shkeetz's Gutter and Support, an interference check that finds
nothing), an edge lying on the other solid's face, a B-spline of degree 6 to
8 with 33 C2 intervals from an earlier intersection, against a fillet of
3 x 483 poles in 32 intervals, took 0.6 to 0.9 s per edge-face pair.

THE FIX — HInter::Perform over one surface interval builds the polyhedron
on the first curve interval and passes it to the others, through the
existing InternalPerform overload that takes one. The interference is the
same code on the same polyhedron, so results are identical: the common of
the Gutter and the Support finds the same points in each of its 84
edge-face pairs, with edge-face work 4.2 s -> 1.2 s and the whole
intersection 10.3 s -> 7.9 s natively (in wasm, 8.1 s -> 5.1 s). The
polyhedron's construction moves into MakePolyhedron in the .pxx, which
InternalPerformPolygonBounds uses as before, so HLRBRep_InterCSurf, the
other user of the .pxx, behaves the same (its object is rebuilt).

The DRAW groups boolean, blend, hlr and offset (6744 cases) give the same
results with and without it.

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
        'src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_HInter.cxx',
        'b885a994d271deb29126149381abdea7254beced56096d8ac264f712f4f6f28f',
        '6c8aa93108a98493b69d4b73f10ce02f989a6f1aeb3773948b3f2620fd44362a',
        (
            (
"""\
#include <IntCurveSurface_TheQuadCurvExactHInter.hxx>
#include <IntCurveSurface_TheQuadCurvFuncOfTheQuadCurvExactHInter.hxx>

#include "IntCurveSurface_Inter.pxx"
""",
"""\
#include <IntCurveSurface_TheQuadCurvExactHInter.hxx>
#include <IntCurveSurface_TheQuadCurvFuncOfTheQuadCurvExactHInter.hxx>

#include <memory>

#include "IntCurveSurface_Inter.pxx"
""",
            ),
            (
"""\
                                     const double      V2)
{
  IntCurveSurface_InterImpl::
    PerformBounds<TheCurve, TheCurveTool, TheSurface, TheSurfaceTool, ThePolygon>(
""",
"""\
                                     const double      V2)
{
  // A curve with several C2 intervals is intersected one interval at a time, each against the
  // same UV bounds of the surface: sample the surface into its polyhedron once.
  std::unique_ptr<ThePolyhedron> aPolyhedron;
  IntCurveSurface_InterImpl::
    PerformBounds<TheCurve, TheCurveTool, TheSurface, TheSurfaceTool, ThePolygon>(
""",
            ),
            (
"""\
             double            u2,
             double            v2) { this->PerformConicSurf(conic, c, s, u1, v1, u2, v2); },
      [this](const TheCurve&   c,
             const ThePolygon& p,
             const TheSurface& s,
             double            u1,
             double            v1,
             double            u2,
             double            v2) { this->InternalPerform(c, p, s, u1, v1, u2, v2); },
      [this](const TheCurve& c, const TheSurface& s) { this->InternalPerformCurveQuadric(c, s); });
}
""",
"""\
             double            u2,
             double            v2) { this->PerformConicSurf(conic, c, s, u1, v1, u2, v2); },
      [this, &aPolyhedron](const TheCurve&   c,
                           const ThePolygon& p,
                           const TheSurface& s,
                           double            u1,
                           double            v1,
                           double            u2,
                           double            v2) {
        const GeomAbs_SurfaceType aType = TheSurfaceTool::GetType(s);
        if (aType == GeomAbs_Plane || aType == GeomAbs_Cylinder || aType == GeomAbs_Cone
            || aType == GeomAbs_Sphere)
        {
          this->InternalPerform(c, p, s, u1, v1, u2, v2);
          return;
        }
        if (!aPolyhedron)
        {
          aPolyhedron = IntCurveSurface_InterImpl::
            MakePolyhedron<TheSurface, TheSurfaceTool, ThePolyhedron>(s, u1, v1, u2, v2);
        }
        this->InternalPerform(c, p, s, *aPolyhedron, u1, v1, u2, v2);
      },
      [this](const TheCurve& c, const TheSurface& s) { this->InternalPerformCurveQuadric(c, s); });
}
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_Inter.pxx',
        '6348b465998f73b886167b7d4b9c4ea80d75827f1f813c56a4c70626886ce40f',
        '00712a416d8a69e36ee6c675272d5076864cc0eb673f3e630d163303a406a52b',
        (
            (
"""\
#include <NCollection_Array1.hxx>
#include <NCollection_HArray1.hxx>

#include "IntCurveSurface_InterUtils.pxx"
""",
"""\
#include <NCollection_Array1.hxx>
#include <NCollection_HArray1.hxx>

#include <memory>

#include "IntCurveSurface_InterUtils.pxx"
""",
            ),
            (
"""\
}

//! Internal perform with polygon and UV bounds, creating polyhedron as needed.
template <typename CurveType,
""",
"""\
}

//! Samples a non-quadric surface within the given UV bounds into a polyhedron: a B-spline at
//! its own sample points, any other surface on a grid of at most 40 x 40. A caller intersecting
//! several polygons with the same bounds can build it once.
template <typename SurfaceType, typename SurfaceTool, typename PolyhedronType>
std::unique_ptr<PolyhedronType> MakePolyhedron(const SurfaceType& theSurface,
                                               const double       theU1,
                                               const double       theV1,
                                               const double       theU2,
                                               const double       theV2)
{
  if (SurfaceTool::GetType(theSurface) != GeomAbs_BSplineSurface)
  {
    int nbsu = SurfaceTool::NbSamplesU(theSurface, theU1, theU2);
    int nbsv = SurfaceTool::NbSamplesV(theSurface, theV1, theV2);
    if (nbsu > 40)
    {
      nbsu = 40;
    }
    if (nbsv > 40)
    {
      nbsv = 40;
    }
    return std::make_unique<PolyhedronType>(theSurface, nbsu, nbsv, theU1, theV1, theU2, theV2);
  }
  occ::handle<Adaptor3d_Surface> aS = SurfaceTool::UTrim(theSurface, theU1, theU2, 1.e-9);
  aS                                = aS->VTrim(theV1, theV2, 1.e-9);
  occ::handle<Adaptor3d_TopolTool> aTopTool = new Adaptor3d_TopolTool(aS);
  double                           defl     = 0.1;
  aTopTool->SamplePnts(defl, 10, 10);

  int                        nbpu = aTopTool->NbSamplesU();
  int                        nbpv = aTopTool->NbSamplesV();
  NCollection_Array1<double> Upars(1, nbpu), Vpars(1, nbpv);
  aTopTool->UParameters(Upars);
  aTopTool->VParameters(Vpars);
  return std::make_unique<PolyhedronType>(theSurface, Upars, Vpars);
}

//! Internal perform with polygon and UV bounds, creating polyhedron as needed.
template <typename CurveType,
""",
            ),
            (
"""\
      && (aSurfaceType != GeomAbs_Cone) && (aSurfaceType != GeomAbs_Sphere))
  {
    if (aSurfaceType != GeomAbs_BSplineSurface)
    {
      int nbsu = SurfaceTool::NbSamplesU(theSurface, theU1, theU2);
      int nbsv = SurfaceTool::NbSamplesV(theSurface, theV1, theV2);
      if (nbsu > 40)
      {
        nbsu = 40;
      }
      if (nbsv > 40)
      {
        nbsv = 40;
      }
      PolyhedronType polyhedron(theSurface, nbsu, nbsv, theU1, theV1, theU2, theV2);
      theInternalPerformPoly(theCurve,
                             thePolygon,
                             theSurface,
                             polyhedron,
                             theU1,
                             theV1,
                             theU2,
                             theV2);
    }
    else
    {
      occ::handle<Adaptor3d_Surface> aS = SurfaceTool::UTrim(theSurface, theU1, theU2, 1.e-9);
      aS                                = aS->VTrim(theV1, theV2, 1.e-9);
      occ::handle<Adaptor3d_TopolTool> aTopTool = new Adaptor3d_TopolTool(aS);
      double                           defl     = 0.1;
      aTopTool->SamplePnts(defl, 10, 10);

      int                        nbpu = aTopTool->NbSamplesU();
      int                        nbpv = aTopTool->NbSamplesV();
      NCollection_Array1<double> Upars(1, nbpu), Vpars(1, nbpv);
      aTopTool->UParameters(Upars);
      aTopTool->VParameters(Vpars);

      PolyhedronType polyhedron(theSurface, Upars, Vpars);
      theInternalPerformPoly(theCurve,
                             thePolygon,
                             theSurface,
                             polyhedron,
                             theU1,
                             theV1,
                             theU2,
                             theV2);
    }
  }
  else
""",
"""\
      && (aSurfaceType != GeomAbs_Cone) && (aSurfaceType != GeomAbs_Sphere))
  {
    std::unique_ptr<PolyhedronType> aPolyhedron =
      MakePolyhedron<SurfaceType, SurfaceTool, PolyhedronType>(theSurface,
                                                               theU1,
                                                               theV1,
                                                               theU2,
                                                               theV2);
    theInternalPerformPoly(theCurve,
                           thePolygon,
                           theSurface,
                           *aPolyhedron,
                           theU1,
                           theV1,
                           theU2,
                           theV2);
  }
  else
""",
            ),
        ),
    ),
)

# The files once later patches to them have run on top of this one, also
# "already patched" here (patch_face_polyhedra_once.py).
LATER_PATCHED_SHA256 = (
    "c6c9f61ada327dba2edc4755c5863be6149253ac284b7c355e8f1c11fd106011",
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
            print("  OCCT drifted — re-verify the polyhedron reuse by hand and")
            print("  reseed the hashes in src/patches/patch_intcurvesurface_polyhedron_once.py.")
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
        print("  A curve-surface intersection samples the surface once per surface interval.")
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
