#!/usr/bin/env python3
"""Idempotently patch ChFi3d_Builder_0.cxx — bring the second trace's parameter
into range in ChFi3d_IntTraces, as the first one's already is.

THE BUG (upstream OCCT, in the pinned b8f597c677 and in master 4dbfdcc448):

Where two fillet stripes meet on a face they share, ChFi3d_IntTraces
intersects their traces on that face. When both traces are periodic (circles)
and a later intersection point lies nearer the reference parameter, it takes
that point:

    pp1 = recadre(pp1, pref1, sens1, first1, last1);
    if ((std::abs(pp1 - pref1) < std::abs(p1 - pref1)))
    {
      p1  = pp1;
      p2  = int2d.ParamOnSecond();   // raw, in [0, 2*pi)
      p2d = int2d.Value();
    }

p1 is brought into range with `recadre`; p2 is not, so it stays in [0, 2*pi)
while the second stripe's range runs across 0. A round of seven edges round a
pocket's foot (R0.7, past a 0.51 mm arc) got the range [6.2264, 1.2870]
instead of [-0.0568, 1.3438] for its R3.5 arc whenever that arc's stripe was
the second of the pair; ChFi3d_StripeEdgeInter then threw
Standard_ConstructionError (Geom2dAdaptor_Curve with first > last). Which
stripe is second follows the order the edges were added, so the same fillet
built in 1 of 8 orders. With the fix every order builds, and the volume
matches Onshape's (627.013 mm3).

THE FIX — `recadre` p2 when its trace is periodic, as the code before this
branch does when it first sets p2.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677, blob 2fe42a0028).
PRISTINE_SHA256 = "2d7e273dd053c3108030659866e3277c568766a27ac584c26608de77d4125f25"
PATCHED_SHA256 = "fdf71e0ae2f0698a36d6322997595be204e601c0f6627b115e05f6656921af99"
# The file once later patches to it have run on top of this one, also
# "already patched" here (patch_chfi3d_elspine_arclength.py).
LATER_PATCHED_SHA256 = (
    "7f19a0744ca21cbf2ecca3440116d6c2725a5ae8162c30bd836587ef66ae44f2",
    "b9acf68a4a73da4943eb882238feae6bf98f8cc311f9331757fd4189346ab115",
)

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
              p1  = pp1;
              p2  = int2d.ParamOnSecond();
              p2d = int2d.Value();
""",
        """\
              p1 = pp1;
              p2 = int2d.ParamOnSecond();
              if (isper2)
              {
                p2 = recadre(p2, pref2, sens2, first2, last2);
              }
              p2d = int2d.Value();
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
    if actual == PATCHED_SHA256 or actual in LATER_PATCHED_SHA256:
        print(f"Already patched: {filepath}")
        return True
    if actual != PRISTINE_SHA256:
        print(f"ERROR: unexpected source for {filepath}")
        print(f"  expected pristine: {PRISTINE_SHA256}")
        print(f"  or already patched: {PATCHED_SHA256}")
        print(f"  actual:            {actual}")
        print("  OCCT drifted — re-verify the ChFi3d_IntTraces `recadre` defect")
        print("  by hand and reseed both hashes in src/patches/"
              "patch_chfi3d_inttraces_recadre.py.")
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
    print("  ChFi3d_IntTraces brings the second periodic trace's parameter into range.")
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
