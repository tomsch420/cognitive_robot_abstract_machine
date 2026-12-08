## krrollywood-repository (plan krrollywood), cram2/krrollywood#1

Plan:
- Import #472's head 6d82f41c7a (not ecdf83325: owner added cb73a3e2d9, 916852ad2f) as krrollywood: module, distribution, KRROLLYWOOD_CACHE; narrator extra kept.
- Port imports to released semantic_digital_twin/krrood 26.11.0 (no semantic_digital_twin.spatial_types there).
- CI: GitHub Actions, uv, Python 3.12, pytest.

Done:
- cram2/krrollywood main = LICENSE (LGPL-3.0) only, agreed with the user; draft PR #1 from claude/krrollywood-repository.

Next:
- Import commit, port, CI, run tests locally and in CI.

Open, carried over from #472:
- Upstream cram2#742: tomsch420's re-review; how a timeline scene is modelled.
- submission.py thread stays open until the limits land in experiments/video (#429).
- Fork threads waiting on the owner: AxisAlignedBox as Bounds, tuples, presentation library, Framing box, InsetStill/FootageScene names, test literals, SemDT depth/width, cache constants, LICENSE, voices str, Video vs Film.
