#!/usr/bin/env python3
"""Idempotently patch BOPAlgo_PaveFiller_6.cxx — a section edge that gives way
to an edge already there leaves that edge on both faces.

THE BUG (upstream OCCT, in the pinned b8f597c677):

MakeBlocks drops a piece of a section curve that coincides with an edge already
on one of the two faces, and puts that edge on the other face instead. Where
the two share a vertex, only their middles are compared, and the edge gets the
tolerance found there. UpdateExistingPaveBlocks then checks the edge against
the other face over its whole length and refuses it if it leaves the tolerance
anywhere. The face then has neither edge, its boundary has a gap, and the
solids never connect: the boolean takes them as apart.

It takes a face that leaves the edge's plane tangentially. In shkeetz's
bracket a rod's seam lies in a block's flat, which runs into a round, and a
drum crosses the seam 5e-3 past the round's start, 3.4e-6 from it. The piece
between, 5e-3 long, was 3.4e-6 off at the end for a tolerance of 2.2e-6, and
cutting with the rod and the drum together removed nothing. With the crossing
2e-3 to 8e-3 past the round's start it always failed.

THE FIX — the distance at the ends is measured too, as far as the shared
vertex covers it, and the edge gets the largest. The GTest
SectionPieceReplacedBySeamThatLeavesTheFace fails without it.

Applies on top of patch_section_curve_end_on_edge.py, in the same file.
Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the file with patch_section_curve_end_on_edge.py applied.
PRISTINE_SHA256 = "f4eff21e9351dffba08223b358d1bc7249ee7859ed432fdf3414b25d8599e06a"
PATCHED_SHA256 = "902eba466d477bfd346b170c7ae3b595b3e295f9959f7432dc4e1f58fb30e1b5"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
              aTolNew = aNC.Tolerance(); // use real tolerance of intersection
            }
""",
        """\
              aTolNew = aNC.Tolerance(); // use real tolerance of intersection
            }
            // Where the edge shares a vertex with the curve, its distance to the curve has not been
            // measured: the vertex covers it. The edge has to lie on the other face over its whole
            // length, or UpdateExistingPaveBlocks() refuses it, and the face is left without both
            // the section edge and the existing one.
            GeomAPI_ProjectPointOnCurve& aProjector = myContext->ProjPC(aE);
            const double                 aTEnds[2]  = {aT1, aT2};
            const TopoDS_Vertex*         aVEnds[2]  = {&aV1, &aV2};
            for (int iEnd = 0; iEnd < 2; ++iEnd)
            {
              aProjector.Perform(aIC.Curve()->Value(aTEnds[iEnd]));
              if (aProjector.NbPoints() == 0)
              {
                continue;
              }
              const double aDistEnd = aProjector.LowerDistance();
              if (aDistEnd > aTolNew && aDistEnd <= BRep_Tool::Tolerance(*aVEnds[iEnd]))
              {
                aTolNew = aDistEnd;
              }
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
        print(f"  expected:          {PRISTINE_SHA256}")
        print(f"  or already patched: {PATCHED_SHA256}")
        print(f"  actual:            {actual}")
        print("  OCCT drifted — re-verify MakeBlocks by hand and reseed")
        print("  both hashes in src/patches/patch_existing_edge_on_both_faces.py.")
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
    print("  An edge that replaces a section edge reaches both faces.")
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
        "TKBO",
        "BOPAlgo",
        "BOPAlgo_PaveFiller_6.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
