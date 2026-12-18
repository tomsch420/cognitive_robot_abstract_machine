# Probabilistic-model docs as a learning path

- The audience knows none of this; following prerequisites from the root page teaches every concept a page relies on, and a page explains only its own idea.
- Pages are short: one idea, about three minutes of reading, one small runnable example. A topic that grows is split into pages, never written as a wall of text.
- Every page has one short video (two minutes or less) made with krrollywood, its storyboard in videos/<page>.py next to the docs. The user uploads it to YouTube; Claude never uploads. The page embeds it, and its PR stays a draft until the link is in.
- Every page lists `prerequisites:` in its front matter; the ToC is a topological order of them, and the build fails when it is not.
- One running example dataset is used in every page and video.
- One PR per page, final when merged: text, place in the ToC and video. A page's PR depends only on its prerequisites' PRs.
- Docs live in krrood/krrood-probabilistic-models/doc; every cell executes under raise_on_error.
- Every learning method gets its own page in later plans, once this format has proven itself; causal structure learning is out of scope for now.
