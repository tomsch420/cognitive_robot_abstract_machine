Plan:
- Standalone Jupyter Book in krrood/krrood-probabilistic-models/doc-learning-path-poc: root, distributions, likelihood on the cup-sightings example; learning_path Sphinx extension; one krrollywood video.

Done:
- Book, extension, both videos (distributions 38 s, likelihood 35 s; shared parts in videos/lesson_video.py) at 8f183eaddc. 7 tests pass, krrood check --all-lines clean, jupyter-book build -W passes, and a misordered ToC fails the build.
- Found: an animated scene's last line runs 0.1 s into a dissolve; the PoC cuts between scenes instead (for krrollywood-pm-scenes).

Next:
- The user reviews the local build at _build/html/intro.html; their feedback decides the format for docs-groundwork.
