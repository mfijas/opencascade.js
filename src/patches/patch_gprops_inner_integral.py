#!/usr/bin/env python3
"""Idempotently patch BRepGProp_Gauss.cxx — mass properties computed to a
tolerance refine the integral across each face, and count its error.

THE BUG (upstream OCCT, in the pinned b8f597c677 and in master 4dbfdcc448,
the same since 6.5.0):

BRepGProp_Gauss::Compute with a tolerance integrates a face along its
boundary (L) and, at each boundary point, across the face (U), each with a
Gauss rule and a smaller one to estimate the error. Three things keep the
U integral at its first subdivision whatever the tolerance:
- its tolerance EpsU starts at 0 and is only set inside the loop that
  refining would run, so that loop never runs;
- ErrorU, the U loop's error, is updated on its first pass only;
- ErrUL, the U error carried into the L error, is reset at every boundary
  point and wiped by the second L rule's pass, so the face's error never
  includes it.
A face whose U range has no knots inside, as the side of a prism over a
whole ellipse (one closed edge), gets 5 points over the full period at
1e-7: the prism's volume came 2.1e-5 high and the side's area 0.65 % low,
with a relative error of 1e-16 reported. Cylinders and tori pass, since
their U range is cut in 3.

THE FIX — set EpsU from the face's tolerance as the existing relation
Eps = 10 * EpsU * |(u2 - u1) * Dul| gives it, update ErrorU on every pass,
reset ErrUL once per boundary interval and keep its largest value, and
refine U on the second L rule's pass too, so the two L rules differ only by
the boundary's rule. The elliptic prism is then exact within 1e-15 at 1e-5,
1e-7 and 1e-9, 3 to 8 times faster than the default rule (no tolerance,
61 points). New GTest BRepGPropTest.Tolerance_EllipticPrismConverges and
DRAW case bugs/modalg_8/bug_gprops_elliptic_prism.

Reversible via `git checkout` in the OCCT tree.
"""

import hashlib
import os
import sys

# SHA256 of the pristine upstream file (OCCT b8f597c677, blob 853f746f75).
PRISTINE_SHA256 = "9b0aac2a33c12aa7cb701c5249c175329956e3aebb1ff3d79fd4e3e1b7eeb1d5"
PATCHED_SHA256 = "efbcfe1b2bad71556b2894c55f39a01f39190b14e9ae4ca4320ac6b132ab564b"

# (anchor, replacement) — every anchor must match exactly once.
REPLACEMENTS = (
    (
        """\
            lr  = 0.5 * (L2->Value(iLS) - L1->Value(iLS));

            CIx = CIy = CIz = CIxy = CIxz = CIyz = 0.0;

            for (iGL = 0; iGL < iGLEnd; ++iGL)
            {
""",
        """\
            lr  = 0.5 * (L2->Value(iLS) - L1->Value(iLS));

            CIx = CIy = CIz = CIxy = CIxz = CIyz = 0.0;
            ErrUL->Value(iLS) = 0.0;

            for (iGL = 0; iGL < iGLEnd; ++iGL)
            {
""",
    ),
    (
        """\
                  }
                }

                ErrUL->Value(iLS) = 0.0;
                kUEnd             = 1;
                JU                = 0;

""",
        """\
                  }
                }

                kUEnd             = 1;
                JU                = 0;

""",
    ),
    (
        """\
                  continue;
                }

                NCollection_Handle<math_Vector> aDummy;
                iUSubEnd =
                  FillIntervalBounds(u1, u2, UKnots, NumSubs, anInertiaU, U1, U2, ErrU, aDummy);
""",
        """\
                  continue;
                }

                // The inner integral's tolerance: its share of the face's, as Eps = 10 * EpsU *
                // |(u2 - u1) * Dul| below gives it. Zero on the first pass along the boundary,
                // before Eps is known, which keeps the inner integral at its first subdivision.
                EpsU = isVerifyComputation && Eps > 0.0 ? 0.1 * Eps / std::abs((u2 - u1) * Dul) : 0.0;

                NCollection_Handle<math_Vector> aDummy;
                iUSubEnd =
                  FillIntervalBounds(u1, u2, UKnots, NumSubs, anInertiaU, U1, U2, ErrU, aDummy);
""",
    ),
    (
        """\
                      BRepGProp_Gauss::Inertia aLocal[2];

                      int       iUS     = URange[kU];
                      const int aLength = iGLEnd - iGL;

                      const double um = 0.5 * (U2->Value(iUS) + U1->Value(iUS));
                      const double ur = 0.5 * (U2->Value(iUS) - U1->Value(iUS));
""",
        """\
                      BRepGProp_Gauss::Inertia aLocal[2];

                      int       iUS     = URange[kU];
                      // Both rules on both passes along the boundary: the second pass refines
                      // the inner integral as the first does, so the two passes differ only by
                      // the boundary's rule.
                      const int aLength = iGLEnd;

                      const double um = 0.5 * (U2->Value(iUS) + U1->Value(iUS));
                      const double ur = 0.5 * (U2->Value(iUS) - U1->Value(iUS));
""",
    ),
    (
        """\
                        anUI.Izz = mult(aLocal[0].Izz, ur);
                      }

                      if (iGL > 0)
                      {
                        continue;
                      }

                      double aDMass = std::abs(aLocal[1].Mass - aLocal[0].Mass);

                      if (myType == Vinert)
""",
        """\
                        anUI.Izz = mult(aLocal[0].Izz, ur);
                      }

                      double aDMass = std::abs(aLocal[1].Mass - aLocal[0].Mass);

                      if (myType == Vinert)
""",
    ),
    (
        """\

                  if (JU == iUSubEnd)
                  {
                    kUEnd  = 2;
                    ErrorU = ErrU->Value(ErrU->Max());
                  }
                } while ((ErrorU - EpsU > 0.0 && EpsU != 0.0) || kUEnd == 1);
""",
        """\

                  if (JU == iUSubEnd)
                  {
                    kUEnd = 2;
                  }
                  if (kUEnd == 2)
                  {
                    ErrorU = ErrU->Value(ErrU->Max());
                  }
                } while ((ErrorU - EpsU > 0.0 && EpsU != 0.0) || kUEnd == 1);
""",
    ),
    (
        """\
                  continue;
                }

                ErrUL->Value(iLS) = ErrorU * std::abs((u2 - u1) * Dul);

                for (i = 1; i <= JU; ++i)
                {
""",
        """\
                  continue;
                }

                // The largest inner error along this part of the boundary, which the outer
                // integral's error takes in.
                ErrUL->Value(iLS) = std::max(ErrUL->Value(iLS), ErrorU * std::abs((u2 - u1) * Dul));

                for (i = 1; i <= JU; ++i)
                {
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
        print("  OCCT drifted — re-verify the elliptic prism's properties by hand and reseed")
        print("  both hashes in src/patches/patch_gprops_inner_integral.py.")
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
    print("  BRepGProp_Gauss refines the integral across each face to the tolerance.")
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
        "TKTopAlgo",
        "BRepGProp",
        "BRepGProp_Gauss.cxx",
    )
    if not os.path.isfile(target):
        print(f"ERROR: {target} not found")
        sys.exit(1)

    if not patch(target):
        sys.exit(1)


if __name__ == "__main__":
    main()
