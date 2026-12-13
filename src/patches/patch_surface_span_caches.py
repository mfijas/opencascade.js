#!/usr/bin/env python3
"""Idempotently patch GeomAdaptor_Surface.cxx — a B-spline surface's adaptor
keeps the caches of its recent spans, not of the last one alone.

THE WASTE (upstream OCCT, in the pinned b8f597c677): points taken in
scattered order rebuilt the adaptor's one-span cache at nearly every step.
The particle swarms of Extrema_GenExtCS and the triangle deflections of
IntPolyh do that, in every edge-face and face-face interference of a
boolean, on a fillet's surface of 33 spans.

THE FIX — the adaptor's cache heads a list of up to 40, the most recently
used first. No header changes. A parameter is valid in one span alone, so a
value doesn't depend on the points evaluated before it, and results are the
same to the bit (GTest BSpline_ValueDoesNotDependOnPointsBefore).

Reversible via `git checkout` in the OCCT tree (and deleting the files added).
"""

import hashlib
import os
import sys

# (path in the OCCT tree, SHA256 before (None for a file the patch adds), SHA256 after,
# (anchor, replacement) pairs applied in order, each anchor matching exactly once).
TARGETS = (
    (
        'src/ModelingData/TKG3d/GeomAdaptor/GeomAdaptor_Surface.cxx',
        '8b04435c1702dd1ae9763a0585206cc635dfe630bf0041ea6cc541315ecbcef2',
        '84d4364e65ee35cd409c1fc52d1cc3cf4c2c76567f2418b73593a56b159dd103',
        (
            (
"""\
  return mySurface->VPeriod();
}

//=================================================================================================

void GeomAdaptor_Surface::RebuildCache(const double theU, const double theV) const
""",
"""\
  return mySurface->VPeriod();
}

namespace
{
//! Number of spans of a B-spline surface whose caches an adaptor keeps.
constexpr int THE_MAX_SPAN_CACHES = 40;

//! The cache of one span of a B-spline surface, linked to those of the spans used before it.
//! An adaptor's cache is the head of such a list, the most recently used span first, so points
//! taken in any order don't rebuild the cache of a span they come back to.
class SpanCache : public BSplSLib_Cache
{
public:
  using BSplSLib_Cache::BSplSLib_Cache;

  occ::handle<SpanCache> Next;
};
} // namespace

//=================================================================================================

void GeomAdaptor_Surface::RebuildCache(const double theU, const double theV) const
""",
            ),
            (
"""\
    // Create cache for B-spline
    auto&       aBSplData = std::get<BSplineData>(mySurfaceData);
    const auto& aBSpl     = aBSplData.Surface;
    if (aBSplData.Cache.IsNull())
    {
      aBSplData.Cache = new BSplSLib_Cache(aBSpl->UDegree(),
                                           aBSpl->IsUPeriodic(),
                                           aBSpl->UKnotSequence(),
                                           aBSpl->VDegree(),
                                           aBSpl->IsVPeriodic(),
                                           aBSpl->VKnotSequence(),
                                           aBSpl->Weights());
    }
    aBSplData.Cache->BuildCache(theU,
                                theV,
""",
"""\
    // Create cache for B-spline
    auto&       aBSplData = std::get<BSplineData>(mySurfaceData);
    const auto& aBSpl     = aBSplData.Surface;

    // Look for the span among those already cached, remembering the last one and its predecessor
    SpanCache* aHead     = static_cast<SpanCache*>(aBSplData.Cache.get());
    SpanCache* aPrevious = nullptr;
    SpanCache* aCurrent  = aHead;
    int        aNbCaches = aHead != nullptr ? 1 : 0;
    bool       isFound   = false;
    while (aCurrent != nullptr)
    {
      isFound = aCurrent->IsCacheValid(theU, theV);
      if (isFound || aCurrent->Next.IsNull())
      {
        break;
      }
      aPrevious = aCurrent;
      aCurrent  = aCurrent->Next.get();
      ++aNbCaches;
    }

    if (isFound || aNbCaches >= THE_MAX_SPAN_CACHES)
    {
      // Move the span's cache, or the least recently used one, to the head
      if (aPrevious != nullptr)
      {
        const occ::handle<SpanCache> aMoved = aPrevious->Next;
        aPrevious->Next                     = aMoved->Next;
        aMoved->Next                        = aHead;
        aBSplData.Cache                     = aMoved;
      }
      if (isFound)
      {
        return;
      }
    }
    else
    {
      const occ::handle<SpanCache> aNew = new SpanCache(aBSpl->UDegree(),
                                                        aBSpl->IsUPeriodic(),
                                                        aBSpl->UKnotSequence(),
                                                        aBSpl->VDegree(),
                                                        aBSpl->IsVPeriodic(),
                                                        aBSpl->VKnotSequence(),
                                                        aBSpl->Weights());
      aNew->Next                        = aHead;
      aBSplData.Cache                   = aNew;
    }
    aBSplData.Cache->BuildCache(theU,
                                theV,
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
            print("  reseed the hashes in src/patches/patch_surface_span_caches.py.")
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
        print("  A B-spline surface's adaptor keeps the caches of its recent spans.")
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
