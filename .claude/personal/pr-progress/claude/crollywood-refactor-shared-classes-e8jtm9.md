PR cram2#1132 (ready, promoted from the fork branch): krrood_image domain model with Color moved out of SemDT; plan item krrollywood / krrimage.

Plan
- Answer Luca's review (2026-12-03) as the user directed in the threads.
- Then: CI on cram2#1132 and the ROS dependent tests (robokudo, giskardpy, MuJoCo), not checked locally.

Done
- f1a9fe719e (2026-12-04): NamedColor is a StrEnum of CSS keywords with `.color` (webcolors, now a krrood_image dependency); fixes shared mutable members, Liskov break, PINK aliasing MAGENTA. GREEN is CSS green, bright green is LIME, GREY dropped, BEIGE is CSS beige. cv2.rectangle gets inclusive corners (filled box was one pixel too big). Pixel renamed PixelLocation, docstrings tie it to ColorImage.pixels.
- Replied to and resolved the five threads; PR description updated.
- Local at f1a9fe719e: krrood_image 356, workspace 89, SemDT 444 passed (31 failures only from missing iai_objects, iai_kitchen, psycopg2, sapien); pre-commit clean.

Next
- Read CI on cram2#1132 at f1a9fe719e; merge probe against main not rerun since b614d43b63.
- Luca's CHANGES_REQUESTED review needs his re-review.
- /home/tom_sch/cram-krrood-image has staged edits removing `from __future__ import annotations` from two files (not mine); the user restores the 8 files I touched there.
