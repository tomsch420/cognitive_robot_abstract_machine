Plan
- Structure-only judging on PartNet-Mobility (user's option 1): learn and judge the part structure, take geometry from real training objects (local scratch branch scratch-partnet-worlds, not pushed).

Done
- 32924de991: structure circuits truncated on the positions and cached; 20-object JPT draw 357 s -> 188 s on neem-4 (structure step 261 -> 87 s).
- d626a299c0: RealGeometry (experiments partnet_mobility/real_geometry.py); 26 tests pass on neem-4 furn-tree at d626a299c0.
- Applied to the part-pieces run's drawn objects: /root/runs/partnet-real-geometry (sheets, results.json). Exact training structures: held out 64 %, JPT per category 43 %, RAT-SPN per category 40 %, RAT-SPN one circuit 2 %.
- Run A finished: JPT chained draw 130,592 s.

Next
- Structure errors are now visible (chairs without seats): decide with the user how to improve the structure model.
- Remaining draw time: RelationalGrounding.ground 93 s (condition_on_point deep copies).
