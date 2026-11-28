#!/usr/bin/env python3
"""Idempotently patch Extrema_ExtCC.cxx — two circles on different axes at a
constant distance no longer raise StdFail_NotDone.

THE BUG (upstream OCCT, in the pinned b8f597c677 and in master 4dbfdcc448):

The generic curve-curve extrema rightly finds two circles parallel when
their distance is constant. Circles on different axes can be: one centred
on the other, in the plane normal to it there, has every point at the
other's radius from it. PrepareParallelResult's circle-circle branch then
assumes they are coaxial and projects a point of one onto the other, which
lands on its centre: Extrema_ExtPElC is not done, and NbExt raises
StdFail_NotDone. BRepExtrema_DistShapeShape between shkeetz's LEGO box Base
(an R0.3 round) and its closed Lid (the knuckle's R3 edge) failed so;
native DRAW's distmini fails the same way.

THE FIX — run the circle-circle analysis only when the axes are parallel,
either way, and on one line; otherwise keep the generic result (parallel,
at that distance), as for curves other than lines and circles. DRAW: no
regressions in the lowalgos grid and the 134 bugs cases that measure
distances (482 cases); the new lowalgos/extcc/bug_parallel_circles_off_axis
fails without it. A first version tested gp_Ax1::IsCoaxial, which misses
opposite axes and broke bug29712_37.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677, blob 135a99b244).
PRISTINE_SHA256 = "4a4184ac49987cd2bf8c3b5e586b9412bcff0526d04d27acf48e735d52a25bdf"
PATCHED_SHA256 = "be4ca133db6b81cc758f04751f18eeb909493e391a59659e0dbe55802528b71d"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
    // Circle - Circle
    myIsParallel = false;
""",
        """\
    // Circle - Circle

    // The analysis below projects points of one circle onto the other, which holds for
    // coaxial circles only, their axes pointing either way. The generic algorithm also
    // finds a constant distance between circles on different axes: a circle centred on
    // the other one, in the plane normal to it there. Its every point is then at the
    // circle's radius from the other one, and a point of the other circle projects onto
    // its centre, where the projection is not done. Keep the generic result for those,
    // as for curves other than lines and circles.
    const gp_Ax1 anAx1 = myC[0]->Circle().Axis();
    const gp_Ax1 anAx2 = myC[1]->Circle().Axis();
    if (!anAx1.IsParallel(anAx2, Precision::Angular())
        || gp_Lin(anAx1).Distance(anAx2.Location()) > Precision::Confusion())
    {
      mySqDist.Append(theSqDist);
      myDone       = true;
      myIsParallel = true;
      return;
    }

    myIsParallel = false;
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
        print("  OCCT drifted — re-verify the circle-circle parallel case by hand and reseed")
        print("  both hashes in src/patches/patch_extrema_parallel_circles.py.")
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
    print("  Extrema_ExtCC analyses parallel circles as coaxial only when they are.")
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
        "TKGeomBase",
        "Extrema",
        "Extrema_ExtCC.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
