# Upstream-bound patches

Fixes for defects in vendored dependencies that belong upstream, staged here
until they are submitted and land.

Each entry is a pair:

- `<slug>.patch` — a `git am`-able patch against the dependency's default
  branch, with the commit message the upstream project should receive.
- `<slug>.md` — the issue write-up: minimal repro, evidence, and the current
  submission status.

Everything here is also carried locally, because a submitted fix does not help
a build until it ships. The local carrier for each patch is named in its `.md`.
Delete the pair once the upstream release that contains the fix is pinned and
the local carrier is removed.

| Patch | Upstream | Status |
| --- | --- | --- |
| [`occt-chfi3d-inttraces-periodic-param`](occt-chfi3d-inttraces-periodic-param.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Submitted: [#1952](https://github.com/Open-Cascade-SAS/OCCT/issues/1952), PR [#1953](https://github.com/Open-Cascade-SAS/OCCT/pull/1953) |
| [`occt-geom2dgcc-circ2dtancengeo-uninitialised-index`](occt-geom2dgcc-circ2dtancengeo-uninitialised-index.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Prepared, not submitted |
| [`occt-chfi3d-elspine-arclength`](occt-chfi3d-elspine-arclength.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Prepared, not submitted |
| [`occt-extrema-parallel-circles`](occt-extrema-parallel-circles.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Prepared, not submitted |
| [`occt-gprops-inner-integral`](occt-gprops-inner-integral.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Prepared, not submitted |
| [`occt-brepmesh-zero-angle-fold`](occt-brepmesh-zero-angle-fold.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Prepared, not submitted |
| [`occt-intcurvesurface-polyhedron-once`](occt-intcurvesurface-polyhedron-once.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Prepared, not submitted |
| [`occt-intcurvesurface-samplepars-once`](occt-intcurvesurface-samplepars-once.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Prepared, not submitted |
| [`occt-chfi3d-splitsurf`](occt-chfi3d-splitsurf.md) | [Open-Cascade-SAS/OCCT](https://github.com/Open-Cascade-SAS/OCCT) | Fixed upstream on master (#1620), not in 8.0.1 |
