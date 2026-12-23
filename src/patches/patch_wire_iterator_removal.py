#!/usr/bin/env python3
"""Idempotently patch TopOpeBRepBuild_Merge.cxx — removing an edge from a wire
no longer breaks the iterator going over it.

THE BUG (upstream OCCT, in the pinned b8f597c677):

CorrectUnclosedWire() removes a wire's edges that have fewer than two vertices
while a TopoDS_Iterator goes over that wire. BRep_Builder::Remove() releases the
list node the iterator stands on, and Next() then reads it: a use after free. A
fillet whose rounding runs out at a tangent gets there: in wasm it stopped with
"memory access out of bounds", in a native build with a segfault.

THE FIX — the iterator moves on before the edge is removed, and the edge is kept
as a copy. This is upstream's own, bd877e2b74 (#1787), as it is on master: drop
this carrier once the pinned OCCT has it.

It stops the crash only. The solid such a fillet makes can still be invalid.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677).
PRISTINE_SHA256 = "863d29192ac8e78813dc3f140af9b818543f8413fe4f4bed8ae1eccce06e0428"
PATCHED_SHA256 = "4ab8891b5eb899081ddbc3a004ce2fa5d58bbac1ffe1e66b0ed8c8725334cfdc"

# Must match exactly once.
ANCHOR = """\
  BRep_Builder    BB;
  TopoDS_Iterator tdi(aWire, false, false);
  for (; tdi.More(); tdi.Next())
  {
    const TopoDS_Shape& ed  = tdi.Value();
    int                 nbv = ed.NbChildren();
    if (nbv <= 1)
    {
      //      std::cout << "Remove bad edge" << std::endl;
      BB.Remove(aWire, ed);
    }
  }
"""

REPLACEMENT = """\
  BRep_Builder BB;
  for (TopoDS_Iterator anIter(aWire, false, false); anIter.More();)
  {
    const TopoDS_Shape anEdge = anIter.Value();
    // Move past the child before Remove releases its list node.
    anIter.Next();
    if (anEdge.NbChildren() <= 1)
    {
      BB.Remove(aWire, anEdge);
    }
  }
"""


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
        print("  OCCT drifted — if CorrectUnclosedWire has upstream's fix, drop this")
        print("  carrier, else reseed both hashes in")
        print("  src/patches/patch_wire_iterator_removal.py.")
        return False

    found = content.count(ANCHOR)
    if found != 1:
        print(f"ERROR: expected exactly 1 occurrence of the anchor, found {found}")
        return False
    patched = content.replace(ANCHOR, REPLACEMENT, 1)

    result = hashlib.sha256(patched.encode("utf-8")).hexdigest()
    if result != PATCHED_SHA256:
        print("ERROR: post-patch SHA256 mismatch.")
        print(f"  expected: {PATCHED_SHA256}")
        print(f"  actual:   {result}")
        return False

    with open(filepath, "w", encoding="utf-8") as f:
        f.write(patched)

    print(f"Patched: {filepath}")
    print("  Removing an edge from a wire no longer breaks the iterator over it.")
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
        "TKBool",
        "TopOpeBRepBuild",
        "TopOpeBRepBuild_Merge.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
