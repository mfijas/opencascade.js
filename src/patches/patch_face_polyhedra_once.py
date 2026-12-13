#!/usr/bin/env python3
"""Idempotently patch IntCurveSurface_HInter and IntTools_Context — a boolean
samples a face into polyhedra once, for all the edges intersected with it.
Applies on top of patch_intcurvesurface_polyhedron_once.py.

THE WASTE (upstream OCCT, in the pinned b8f597c677): a curve-surface
intersection samples the surface into a polyhedron for each of its C2
intervals, and a boolean's edge x face work did it again for each edge
against the same face, 33 polyhedra an edge on a fillet's surface. They
depend on the surface and the bounds alone.

THE FIX — IntCurveSurface_PolyhedronCache keeps them by their bounds, and
IntTools_Context holds one for each face. IntTools_Context grows by a member
at its end, so the objects that allocate one are rebuilt. Results are the
same to the bit (GTest SharedPolyhedra_SamePoints). With the spans' caches
(patch_surface_span_caches.py), shkeetz's glue-gap cut takes 12.4 s in wasm,
from 15.3. The DRAW groups boolean, blend, hlr and offset (6744 cases, of
which 4594 ran) give the same results with and without the two.

Reversible via `git checkout` in the OCCT tree (and deleting the files added).
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before (None for a file the patch adds), SHA256 after,
# (anchor, replacement) pairs applied in order, each anchor matching exactly once).
TARGETS = (
    (
        'src/ModelingAlgorithms/TKBO/IntTools/IntTools_BeanFaceIntersector.cxx',
        '585ed9079978c0be48ed2e9a0924e430ae1090a8c04003f4991609365d6599ae',
        '750e38331cf6a0bc2981e651de699879a0b3747d0bbba294fcba024f3c682028',
        (
            (
"""\
#include <IntAna_QuadQuadGeo.hxx>
#include <IntCurveSurface_HInter.hxx>
#include <IntCurveSurface_IntersectionPoint.hxx>
#include <IntCurveSurface_IntersectionSegment.hxx>
#include <IntTools_Context.hxx>
#include <IntTools_CurveRangeLocalizeData.hxx>
""",
"""\
#include <IntAna_QuadQuadGeo.hxx>
#include <IntCurveSurface_HInter.hxx>
#include <IntCurveSurface_IntersectionPoint.hxx>
#include <IntCurveSurface_PolyhedronCache.hxx>
#include <IntCurveSurface_IntersectionSegment.hxx>
#include <IntTools_Context.hxx>
#include <IntTools_CurveRangeLocalizeData.hxx>
""",
            ),
            (
"""\
  occ::handle<BRepAdaptor_Curve>   aCurve   = new BRepAdaptor_Curve(myCurve);
  occ::handle<BRepAdaptor_Surface> aSurface = new BRepAdaptor_Surface(mySurface);

  anExactIntersector.Perform(aCurve, aSurface);

  if (anExactIntersector.IsDone())
  {
""",
"""\
  occ::handle<BRepAdaptor_Curve>   aCurve   = new BRepAdaptor_Curve(myCurve);
  occ::handle<BRepAdaptor_Surface> aSurface = new BRepAdaptor_Surface(mySurface);

  anExactIntersector.Perform(aCurve, aSurface, myContext->SurfacePolyhedra(mySurface.Face()));

  if (anExactIntersector.IsDone())
  {
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKBO/IntTools/IntTools_Context.cxx',
        '71e93e4fcce80342ed933ffae072c5c6bb9f87cb5dc3c9169faebbd94a2e3064',
        '0f06452ee8c83297ce9a591990a6b04a9ea92907e16d702adaccb70c572e9193',
        (
            (
"""\
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <IntTools_Context.hxx>
#include <IntTools_FClass2d.hxx>
#include <IntTools_SurfaceRangeLocalizeData.hxx>
""",
"""\
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <IntCurveSurface_PolyhedronCache.hxx>
#include <IntTools_Context.hxx>
#include <IntTools_FClass2d.hxx>
#include <IntTools_SurfaceRangeLocalizeData.hxx>
""",
            ),
            (
"""\
      mySurfAdaptorMap(100, myAllocator),
      myOBBMap(100, myAllocator),
      myCreateFlag(0),
      myPOnSTolerance(1.e-12)
{
}

""",
"""\
      mySurfAdaptorMap(100, myAllocator),
      myOBBMap(100, myAllocator),
      myCreateFlag(0),
      myPOnSTolerance(1.e-12),
      myPolyhedraMap(100, myAllocator)
{
}

""",
            ),
            (
"""\
      mySurfAdaptorMap(100, myAllocator),
      myOBBMap(100, myAllocator),
      myCreateFlag(1),
      myPOnSTolerance(1.e-12)
{
}

""",
"""\
      mySurfAdaptorMap(100, myAllocator),
      myOBBMap(100, myAllocator),
      myCreateFlag(1),
      myPOnSTolerance(1.e-12),
      myPolyhedraMap(100, myAllocator)
{
}

""",
            ),
            (
"""\
    myAllocator->Free(pOBB);
  }
  myOBBMap.Clear();
}

//=================================================================================================
""",
"""\
    myAllocator->Free(pOBB);
  }
  myOBBMap.Clear();

  for (NCollection_DataMap<TopoDS_Shape,
                           IntCurveSurface_PolyhedronCache*,
                           TopTools_ShapeMapHasher>::Iterator anIt(myPolyhedraMap);
       anIt.More();
       anIt.Next())
  {
    IntCurveSurface_PolyhedronCache* pPolyhedra = anIt.Value();
    (*pPolyhedra).~IntCurveSurface_PolyhedronCache();
    myAllocator->Free(pPolyhedra);
  }
  myPolyhedraMap.Clear();
}

//=================================================================================================
""",
            ),
            (
"""\
    mySurfAdaptorMap.Bind(theFace, pBAS);
  }
  return *pBAS;
}

//=================================================================================================
""",
"""\
    mySurfAdaptorMap.Bind(theFace, pBAS);
  }
  return *pBAS;
}

//=================================================================================================

IntCurveSurface_PolyhedronCache& IntTools_Context::SurfacePolyhedra(const TopoDS_Face& theFace)
{
  IntCurveSurface_PolyhedronCache* pPolyhedra = nullptr;
  if (!myPolyhedraMap.Find(theFace, pPolyhedra))
  {
    pPolyhedra = (IntCurveSurface_PolyhedronCache*)myAllocator->Allocate(
      sizeof(IntCurveSurface_PolyhedronCache));
    new (pPolyhedra) IntCurveSurface_PolyhedronCache();
    //
    myPolyhedraMap.Bind(theFace, pPolyhedra);
  }
  return *pPolyhedra;
}

//=================================================================================================
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKBO/IntTools/IntTools_Context.hxx',
        '68745b61c1697f603ab4c59f2ae39a6ebc10bd05341f4a032cbe8805992c8591',
        '6a35c1f57c5a5dc4020e24b958fc07ba7b7661abbee2dc5752affab639a741c3',
        (
            (
"""\
class TopoDS_Edge;
class Geom_Curve;
class IntTools_SurfaceRangeLocalizeData;
class BRepClass3d_SolidClassifier;
class TopoDS_Solid;
class Geom2dHatch_Hatcher;
""",
"""\
class TopoDS_Edge;
class Geom_Curve;
class IntTools_SurfaceRangeLocalizeData;
class IntCurveSurface_PolyhedronCache;
class BRepClass3d_SolidClassifier;
class TopoDS_Solid;
class Geom2dHatch_Hatcher;
""",
            ),
            (
"""\
  //! Returns a reference to surface localization data
  //! for given face
  Standard_EXPORT IntTools_SurfaceRangeLocalizeData& SurfaceData(const TopoDS_Face& aF);

  //! Returns a reference to solid classifier
  //! for given solid
""",
"""\
  //! Returns a reference to surface localization data
  //! for given face
  Standard_EXPORT IntTools_SurfaceRangeLocalizeData& SurfaceData(const TopoDS_Face& aF);

  //! Returns a reference to the polyhedra the surface of the given face is sampled
  //! into to intersect it with curves
  Standard_EXPORT IntCurveSurface_PolyhedronCache& SurfacePolyhedra(const TopoDS_Face& aF);

  //! Returns a reference to solid classifier
  //! for given solid
""",
            ),
            (
"""\
  // clang-format on
  int    myCreateFlag;
  double myPOnSTolerance;

private:
  //! Clears map of already cached projectors.
""",
"""\
  // clang-format on
  int    myCreateFlag;
  double myPOnSTolerance;
  NCollection_DataMap<TopoDS_Shape, IntCurveSurface_PolyhedronCache*, TopTools_ShapeMapHasher>
    myPolyhedraMap;

private:
  //! Clears map of already cached projectors.
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/FILES.cmake',
        '27d63a9e3a4f170ce184b2e046e0fb5fc04a2cc8a1266851ff0e4c72755f8af1',
        'f932844d1590a68e03fceeccfdb456c81163ebba2b1692201b3bd20a66840e62',
        (
            (
"""\
  IntCurveSurface_IntersectionSegment.hxx
  IntCurveSurface_InterUtils.pxx
  IntCurveSurface_PolygonUtils.pxx
  IntCurveSurface_PolyhedronUtils.pxx
  IntCurveSurface_QuadricCurveExactInterUtils.pxx

""",
"""\
  IntCurveSurface_IntersectionSegment.hxx
  IntCurveSurface_InterUtils.pxx
  IntCurveSurface_PolygonUtils.pxx
  IntCurveSurface_PolyhedronCache.hxx
  IntCurveSurface_PolyhedronUtils.pxx
  IntCurveSurface_QuadricCurveExactInterUtils.pxx

""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_HInter.cxx',
        '6c8aa93108a98493b69d4b73f10ce02f989a6f1aeb3773948b3f2620fd44362a',
        'c6c9f61ada327dba2edc4755c5863be6149253ac284b7c355e8f1c11fd106011',
        (
            (
"""\
#include <gp_Lin.hxx>
#include <gp_Parab.hxx>
#include <IntAna_IntConicQuad.hxx>
#include <IntCurveSurface_TheCSFunctionOfHInter.hxx>
#include <IntCurveSurface_TheExactHInter.hxx>
#include <IntCurveSurface_TheHCurveTool.hxx>
""",
"""\
#include <gp_Lin.hxx>
#include <gp_Parab.hxx>
#include <IntAna_IntConicQuad.hxx>
#include <IntCurveSurface_PolyhedronCache.hxx>
#include <IntCurveSurface_TheCSFunctionOfHInter.hxx>
#include <IntCurveSurface_TheExactHInter.hxx>
#include <IntCurveSurface_TheHCurveTool.hxx>
""",
            ),
            (
"""\

void IntCurveSurface_HInter::Perform(const TheCurve& curve, const TheSurface& surface)
{
  IntCurveSurface_InterImpl::Perform<TheCurve, TheCurveTool, TheSurface, TheSurfaceTool>(
    curve,
    surface,
    done,
    [this]() { this->ResetFields(); },
    [this](const TheCurve& c, const TheSurface& s, double u0, double v0, double u1, double v1) {
      this->Perform(c, s, u0, v0, u1, v1);
    });
}

//=================================================================================================
""",
"""\

void IntCurveSurface_HInter::Perform(const TheCurve& curve, const TheSurface& surface)
{
  IntCurveSurface_PolyhedronCache aPolyhedra;
  Perform(curve, surface, aPolyhedra);
}

//=================================================================================================

void IntCurveSurface_HInter::Perform(const TheCurve&                  curve,
                                     const TheSurface&                surface,
                                     IntCurveSurface_PolyhedronCache& polyhedra)
{
  IntCurveSurface_InterImpl::Perform<TheCurve, TheCurveTool, TheSurface, TheSurfaceTool>(
    curve,
    surface,
    done,
    [this]() { this->ResetFields(); },
    [this, &polyhedra](const TheCurve&   c,
                       const TheSurface& s,
                       double            u0,
                       double            v0,
                       double            u1,
                       double            v1) { this->Perform(c, s, u0, v0, u1, v1, polyhedra); });
}

//=================================================================================================
""",
            ),
            (
"""\
                                     const double      U2,
                                     const double      V2)
{
  // A curve with several C2 intervals is intersected one interval at a time, each against the
  // same UV bounds of the surface: sample the surface into its polyhedron once.
  std::unique_ptr<ThePolyhedron> aPolyhedron;
  IntCurveSurface_InterImpl::
    PerformBounds<TheCurve, TheCurveTool, TheSurface, TheSurfaceTool, ThePolygon>(
      curve,
""",
"""\
                                     const double      U2,
                                     const double      V2)
{
  IntCurveSurface_PolyhedronCache aPolyhedra;
  Perform(curve, surface, U1, V1, U2, V2, aPolyhedra);
}

//=================================================================================================

void IntCurveSurface_HInter::Perform(const TheCurve&                  curve,
                                     const TheSurface&                surface,
                                     const double                     U1,
                                     const double                     V1,
                                     const double                     U2,
                                     const double                     V2,
                                     IntCurveSurface_PolyhedronCache& polyhedra)
{
  IntCurveSurface_InterImpl::
    PerformBounds<TheCurve, TheCurveTool, TheSurface, TheSurfaceTool, ThePolygon>(
      curve,
""",
            ),
            (
"""\
             double            v1,
             double            u2,
             double            v2) { this->PerformConicSurf(conic, c, s, u1, v1, u2, v2); },
      [this, &aPolyhedron](const TheCurve&   c,
                           const ThePolygon& p,
                           const TheSurface& s,
                           double            u1,
""",
"""\
             double            v1,
             double            u2,
             double            v2) { this->PerformConicSurf(conic, c, s, u1, v1, u2, v2); },
      [this, &polyhedra](const TheCurve&   c,
                           const ThePolygon& p,
                           const TheSurface& s,
                           double            u1,
""",
            ),
            (
"""\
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
""",
"""\
          this->InternalPerform(c, p, s, u1, v1, u2, v2);
          return;
        }
        // A curve with several C2 intervals is intersected one interval at a time, each against
        // the same UV bounds of the surface: sample the surface into its polyhedron once.
        const ThePolyhedron* aPolyhedron = polyhedra.Find(u1, v1, u2, v2);
        if (aPolyhedron == nullptr)
        {
          aPolyhedron = &polyhedra.Add(
            u1,
            v1,
            u2,
            v2,
            IntCurveSurface_InterImpl::MakePolyhedron<TheSurface, TheSurfaceTool, ThePolyhedron>(
              s, u1, v1, u2, v2));
        }
        this->InternalPerform(c, p, s, *aPolyhedron, u1, v1, u2, v2);
      },
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_HInter.hxx',
        '156327fbc89f7944ef78d92f04004f54e84737d854d696a2c2a3abfc661ddd03',
        '8c90f7c26813ab0a374e47b05d1e172fbfb2f43b4475afa302e06d93ee690c4c',
        (
            (
"""\
#include <NCollection_Array2.hxx>
#include <NCollection_Array1.hxx>

class IntCurveSurface_TheHCurveTool;
class Adaptor3d_HSurfaceTool;
class IntCurveSurface_ThePolygonOfHInter;
""",
"""\
#include <NCollection_Array2.hxx>
#include <NCollection_Array1.hxx>

class IntCurveSurface_PolyhedronCache;
class IntCurveSurface_TheHCurveTool;
class Adaptor3d_HSurfaceTool;
class IntCurveSurface_ThePolygonOfHInter;
""",
            ),
            (
"""\
                               const occ::handle<Adaptor3d_Surface>&        Surface,
                               const IntCurveSurface_ThePolyhedronOfHInter& Polyhedron);

protected:
  //! Compute the Intersection between the curve and the
  //! surface
""",
"""\
                               const occ::handle<Adaptor3d_Surface>&        Surface,
                               const IntCurveSurface_ThePolyhedronOfHInter& Polyhedron);

  //! Compute the Intersection between the curve and the surface, as
  //! Perform(Curve, Surface) does, taking the polyhedra the surface is
  //! sampled into from the cache, and adding those it doesn't have.
  //! The cache must only be used with this surface.
  Standard_EXPORT void Perform(const occ::handle<Adaptor3d_Curve>&   Curve,
                               const occ::handle<Adaptor3d_Surface>& Surface,
                               IntCurveSurface_PolyhedronCache&      Polyhedra);

protected:
  //! Compute the Intersection between the curve and the
  //! surface
""",
            ),
            (
"""\
                               const double                          V0,
                               const double                          U1,
                               const double                          V1);

  Standard_EXPORT void InternalPerformCurveQuadric(const occ::handle<Adaptor3d_Curve>&   Curve,
                                                   const occ::handle<Adaptor3d_Surface>& Surface);
""",
"""\
                               const double                          V0,
                               const double                          U1,
                               const double                          V1);

  //! Compute the Intersection between the curve and the surface within the
  //! given bounds, with the polyhedra of the cache
  Standard_EXPORT void Perform(const occ::handle<Adaptor3d_Curve>&   Curve,
                               const occ::handle<Adaptor3d_Surface>& Surface,
                               const double                          U0,
                               const double                          V0,
                               const double                          U1,
                               const double                          V1,
                               IntCurveSurface_PolyhedronCache&      Polyhedra);

  Standard_EXPORT void InternalPerformCurveQuadric(const occ::handle<Adaptor3d_Curve>&   Curve,
                                                   const occ::handle<Adaptor3d_Surface>& Surface);
""",
            ),
        ),
    ),
    (
        'src/ModelingAlgorithms/TKGeomAlgo/IntCurveSurface/IntCurveSurface_PolyhedronCache.hxx',
        None,
        '2a72620900ec45790141953e246f1cb4eaff375db2cc62828425d3af221d84b5',
        (("", """\
// Copyright (c) 2026 OPEN CASCADE SAS
//
// This file is part of Open CASCADE Technology software library.
//
// This library is free software; you can redistribute it and/or modify it under
// the terms of the GNU Lesser General Public License version 2.1 as published
// by the Free Software Foundation, with special exception defined in the file
// OCCT_LGPL_EXCEPTION.txt. Consult the file LICENSE_LGPL_21.txt included in OCCT
// distribution for complete text of the license and disclaimer of any warranty.
//
// Alternatively, this file may be used under the terms of Open CASCADE
// commercial license or contractual agreement.

#ifndef _IntCurveSurface_PolyhedronCache_HeaderFile
#define _IntCurveSurface_PolyhedronCache_HeaderFile

#include <IntCurveSurface_ThePolyhedronOfHInter.hxx>
#include <NCollection_DynamicArray.hxx>

#include <memory>

//! The polyhedra one surface was sampled into, by the UV bounds they cover.
//! Intersecting several curves with a surface samples the surface the same way each time:
//! a caller that keeps the cache for the surface has each polyhedron built once.
class IntCurveSurface_PolyhedronCache
{
public:
  DEFINE_STANDARD_ALLOC

  //! Returns the polyhedron of exactly the given bounds, or null.
  const IntCurveSurface_ThePolyhedronOfHInter* Find(const double theU1,
                                                    const double theV1,
                                                    const double theU2,
                                                    const double theV2) const
  {
    for (const Entry& anEntry : myEntries)
    {
      if (anEntry.U1 == theU1 && anEntry.V1 == theV1 && anEntry.U2 == theU2 && anEntry.V2 == theV2)
      {
        return anEntry.Polyhedron.get();
      }
    }
    return nullptr;
  }

  //! Keeps the polyhedron of the given bounds.
  const IntCurveSurface_ThePolyhedronOfHInter& Add(
    const double                                                  theU1,
    const double                                                  theV1,
    const double                                                  theU2,
    const double                                                  theV2,
    const std::shared_ptr<IntCurveSurface_ThePolyhedronOfHInter>& thePolyhedron)
  {
    myEntries.Append(Entry{theU1, theV1, theU2, theV2, thePolyhedron});
    return *thePolyhedron;
  }

private:
  struct Entry
  {
    double                                                 U1 = 0.0;
    double                                                 V1 = 0.0;
    double                                                 U2 = 0.0;
    double                                                 V2 = 0.0;
    std::shared_ptr<IntCurveSurface_ThePolyhedronOfHInter> Polyhedron;
  };

  NCollection_DynamicArray<Entry> myEntries;
};

#endif // _IntCurveSurface_PolyhedronCache_HeaderFile
"""),),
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
        if pristine is None and not os.path.isfile(path):
            # A file the patch adds
            pending.append((path, replacements[0][1]))
            continue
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
            print("  OCCT drifted — re-verify the reuse by hand and")
            print("  reseed the hashes in src/patches/patch_face_polyhedra_once.py.")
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
        print("  A boolean samples a face into polyhedra once for all its edges.")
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
