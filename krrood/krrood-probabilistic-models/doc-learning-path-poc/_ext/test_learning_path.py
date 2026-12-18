"""
Tests of the learning path: its order check and the graph it draws.
"""

from __future__ import annotations

import pytest

from learning_path import (
    LearningPage,
    LearningPath,
    PrerequisiteAfterPageError,
    UnknownPrerequisiteError,
)

# %% pages


ROOT = LearningPage(document_name="intro", title="Start here", prerequisites=())
DISTRIBUTIONS = LearningPage(
    document_name="distributions",
    title="Probability distributions",
    prerequisites=("intro",),
)
LIKELIHOOD = LearningPage(
    document_name="likelihood", title="Likelihood", prerequisites=("distributions",)
)


# %% order check


def test_path_in_prerequisite_order_passes():
    """
    A path that keeps every prerequisite first passes the check.
    """
    LearningPath(pages=(ROOT, DISTRIBUTIONS, LIKELIHOOD)).check_order()


def test_page_before_its_prerequisite_is_refused():
    """
    A page before its prerequisite fails, naming both.
    """
    path = LearningPath(pages=(ROOT, LIKELIHOOD, DISTRIBUTIONS))
    with pytest.raises(PrerequisiteAfterPageError) as raised:
        path.check_order()
    assert raised.value.page == LIKELIHOOD
    assert raised.value.prerequisite == DISTRIBUTIONS


def test_unknown_prerequisite_is_refused():
    """
    A prerequisite that is no page fails, naming it.
    """
    path = LearningPath(
        pages=(
            ROOT,
            LearningPage(
                document_name="likelihood",
                title="Likelihood",
                prerequisites=("random_variables",),
            ),
        )
    )
    with pytest.raises(UnknownPrerequisiteError) as raised:
        path.check_order()
    assert raised.value.prerequisite_name == "random_variables"


def test_page_naming_itself_is_refused():
    """
    A page that names itself as its prerequisite fails.
    """
    itself = LearningPage(
        document_name="likelihood", title="Likelihood", prerequisites=("likelihood",)
    )
    with pytest.raises(PrerequisiteAfterPageError):
        LearningPath(pages=(ROOT, itself)).check_order()


def test_prerequisites_are_looked_up_as_pages():
    """
    A page's prerequisites are found as the pages they name.
    """
    path = LearningPath(pages=(ROOT, DISTRIBUTIONS, LIKELIHOOD))
    assert path.prerequisite_pages(page=LIKELIHOOD) == (DISTRIBUTIONS,)


# %% graph


def test_graph_has_one_edge_per_prerequisite_with_links():
    """
    The graph draws one arrow per prerequisite and links every page.
    """
    source = LearningPath(pages=(ROOT, DISTRIBUTIONS, LIKELIHOOD)).graphviz_source(
        page_addresses={
            "intro": "intro.html",
            "distributions": "distributions.html",
            "likelihood": "likelihood.html",
        }
    )
    assert '"intro" -> "distributions"' in source
    assert '"distributions" -> "likelihood"' in source
    assert source.count("->") == 2
    assert 'URL="likelihood.html"' in source


def test_graph_escapes_quotes_in_titles():
    """
    A title with quotes and backslashes stays one Graphviz string.
    """
    quoted = LearningPage(
        document_name="intro", title='The "cup" \\ example', prerequisites=()
    )
    source = LearningPath(pages=(quoted,)).graphviz_source(
        page_addresses={"intro": "intro.html"}
    )
    assert 'label="The \\"cup\\" \\\\ example"' in source
