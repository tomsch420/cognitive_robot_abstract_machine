## krrollywood-repository (plan krrollywood), cram2/krrollywood#1 (draft)

Plan:
- Import #472's head 6d82f41c7a as krrollywood, port to released semantic_digital_twin/krrood 26.11.0, CI.

Done:
- cram2/krrollywood main = LICENSE (LGPL-3.0) only, agreed with the user.
- Import (989a443, unchanged), rename (3731272: module, distribution, KRROLLYWOOD_CACHE), port (179c277, db0cdf2), CI (3bae118). CI green: 152 passed.
- Decisions in the PR: start at 6d82f41c7a, not ecdf83325 (owner's later commits kept); krrood_synchronization and physics_simulators from git @896524d512 (unpublished on PyPI); krrollywood.frame.red_green_blue_bytes until krrood_image's Color.
- API changes posted on #471 (issuecomment-7513296644).

Next:
- Review of cram2/krrollywood#1; then krrollywood-on-krrimage replaces SemDT Color/PlanarBoundingBox and red_green_blue_bytes.
- Publish krrood_synchronization and physics_simulators to PyPI (monorepo) so a plain pip install resolves.

Open, carried over from #472:
- Upstream cram2#742: tomsch420's re-review; how a timeline scene is modelled.
- submission.py thread stays open until the limits land in experiments/video (#429).
- Fork threads waiting on the owner: AxisAlignedBox as Bounds, tuples, presentation library, Framing box, InsetStill/FootageScene names, test literals, SemDT depth/width, cache constants, LICENSE, voices str, Video vs Film.
