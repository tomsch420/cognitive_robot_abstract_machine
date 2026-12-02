PR #61 (draft, fork): krrood_image domain model with Color moved out of SemDT, plan item krrollywood / krrimage.

Plan
- Merge origin/main (which now holds #527 / cram2#1019) into the branch; keep main's side wherever the branch only carried an older krrspatial state.
- Port krrood_image onto the merged krrood_spatial_math: Point[vector], frame axes; ImageVector, ImagePoint, ImageBox generic over the coordinate type, test first.
- Run krrood_image, SemDT colour and robokudo tests; krrood check; push with maintenance push; update the description.

Done
- Stack pass: #61 retargeted from claude/krrspatial-interfaces (landed in main) to main.

Next
- Merge main and resolve the 58 conflicting paths.
