#!/usr/bin/env python3
"""Idempotently patch Geom_OffsetSurfaceUtils.pxx — at a regular point, the D2 of
an offset surface no longer evaluates basis derivatives it never reads.

THE WASTE (upstream OCCT, in the pinned b8f597c677 and in master 4dbfdcc448):

EvaluateD2 gets the basis surface's derivatives up to order 3 (D3) and, at a
point where the normal is defined (MaxOrder 0), fills the derivatives of
dS/du ^ dS/dv through ComputeDerivatives. That fills them for i, j <= 2,
which takes the basis derivatives up to (3, 3): six EvalDN calls of orders 4
to 6. CSLib::Normal and CSLib::DNNormal then read only those with i + j <= 2,
which need the basis derivatives up to order 3, already there. It then fetches
D2U, D2V and D2UV again with three more EvalDN calls, though D3 returned them.
D0 and D1 already have a fast path for the regular point; D2 had none.

EvalDN on a B-spline is uncached (BSplSLib::DN), so on an offset of a
high-degree rational B-spline this dominated the offset's D2. shkeetz's grown
Charger (an offset of a rational 6 x 10 B-spline, fused with two other grown
pieces) fuses in 2.05 s instead of 2.34 s natively, with the same solid
(37 faces, 56 497.986 mm3, valid); all 7,275 OCCT GTests pass.

THE FIX — at MaxOrder 0, fill only the derivatives of the normal with
i + j <= 2, from the D3 at hand, and take D2U, D2V, D2UV from it. The first
part gives bit-identical results; the second may differ in the last bits,
since D3 and EvalDN compute the same derivatives by different paths.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677, blob 9ec0e2b247).
PRISTINE_SHA256 = "c5847a0ab9eda72b2f8d7f13b5ea1cd7f7bae9d94db908fd5cea1b7acd175362"
PATCHED_SHA256 = "bd0a8e966913d3f4cdda81a79e5f0019b62f46cd98150763285a3fd4116ac692"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
    aDerSurf.SetValue(0, 3, aD3V);

    // Use ComputeDerivatives to populate DerNUV
    if (aOscInfo.HasOsculating() && !aOscSurf.IsNull())
    {
      if (!ComputeDerivatives(aMaxOrder,
                              3,
""",
        """\
    aDerSurf.SetValue(0, 3, aD3V);

    // Use ComputeDerivatives to populate DerNUV
    if (aMaxOrder == 0)
    {
      // Regular point: below, CSLib::Normal and CSLib::DNNormal read the derivatives of
      // dS/du ^ dS/dv up to order 2 only, and those take the basis derivatives up to order 3,
      // all set above. ComputeDerivatives would also evaluate orders 4 to 6 of the basis,
      // which nothing reads.
      for (int i = 0; i <= 2; ++i)
      {
        for (int j = 0; i + j <= 2; ++j)
        {
          aDerNUV.SetValue(i, j, CSLib::DNNUV(i, j, aDerSurf));
        }
      }
    }
    else if (aOscInfo.HasOsculating() && !aOscSurf.IsNull())
    {
      if (!ComputeDerivatives(aMaxOrder,
                              3,
""",
    ),
    (
        """\
        aDerSurf(0, 1).Added(CSLib::DNNormal(0, 1, aDerNUV, aOrderU, aOrderV).Multiplied(aSign));

      // For D2, re-fetch from basis surface
      gp_Vec aDN20 = theBasisSurf->EvalDN(theU, theV, 2, 0);
      gp_Vec aDN02 = theBasisSurf->EvalDN(theU, theV, 0, 2);
      gp_Vec aDN11 = theBasisSurf->EvalDN(theU, theV, 1, 1);
      theD2U       = aDN20;
      theD2V       = aDN02;
      theD2UV      = aDN11;

      // Add offset corrections using CSLib::DNNormal
      theD2U.Add(CSLib::DNNormal(2, 0, aDerNUV, aOrderU, aOrderV).Multiplied(aSign));
""",
        """\
        aDerSurf(0, 1).Added(CSLib::DNNormal(0, 1, aDerNUV, aOrderU, aOrderV).Multiplied(aSign));

      // For D2, re-fetch from basis surface
      theD2U  = aDerSurf(2, 0);
      theD2V  = aDerSurf(0, 2);
      theD2UV = aDerSurf(1, 1);

      // Add offset corrections using CSLib::DNNormal
      theD2U.Add(CSLib::DNNormal(2, 0, aDerNUV, aOrderU, aOrderV).Multiplied(aSign));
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
        print("  OCCT drifted — re-verify the offset D2 waste by hand and reseed")
        print("  both hashes in src/patches/patch_offset_surface_d2_regular.py.")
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
    print("  Offset surface D2 skips basis derivatives it never reads at regular points.")
    return True


def main():
    occt_root = os.environ.get("OCCT_ROOT", "")
    if not occt_root:
        print("ERROR: OCCT_ROOT not set")
        sys.exit(1)

    target = os.path.join(
        occt_root,
        "src",
        "ModelingData",
        "TKG3d",
        "Geom",
        "Geom_OffsetSurfaceUtils.pxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
