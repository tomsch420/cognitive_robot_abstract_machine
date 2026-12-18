"""
The learning path of the documentation: pages that name the pages to read and watch
before them in their front matter (``prerequisites:``), a box on each page linking
those, a graph of the whole path, and a build that fails when the table of contents puts
a page before one it needs.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing_extensions import ClassVar
from pathlib import Path

from docutils import nodes
from docutils.parsers.rst import directives
from sphinx.application import Sphinx
from sphinx.environment import BuildEnvironment
from sphinx.errors import ExtensionError
from sphinx.ext.graphviz import graphviz
from sphinx.util.docutils import SphinxDirective
from sphinx.util.osutil import relative_uri

# %% pages and the path


@dataclass(frozen=True, kw_only=True)
class LearningPage:
    """
    A page of the learning path.
    """

    document_name: str
    """
    The page's Sphinx document name, which other pages name it by.
    """

    title: str
    """
    The page's title, as the reader sees it.
    """

    prerequisites: tuple[str, ...]
    """
    The document names of the pages to read and watch before this one.
    """


@dataclass(kw_only=True)
class UnknownPrerequisiteError(Exception):
    """
    A page names a prerequisite that is no page of the path.
    """

    page: LearningPage
    """
    The page naming it.
    """

    prerequisite_name: str
    """
    The name that matches no page.
    """

    def __str__(self) -> str:
        """
        :return: Which page names which missing prerequisite.
        """
        return (
            f"{self.page.document_name!r} names the prerequisite "
            f"{self.prerequisite_name!r}, which is no page of the table of contents"
        )


@dataclass(kw_only=True)
class PrerequisiteAfterPageError(Exception):
    """
    The table of contents puts a page before one of its prerequisites.
    """

    page: LearningPage
    """
    The page that comes too early.
    """

    prerequisite: LearningPage
    """
    The prerequisite that comes after it.
    """

    def __str__(self) -> str:
        """
        :return: Which page comes before which prerequisite.
        """
        return (
            f"{self.page.document_name!r} comes before its prerequisite "
            f"{self.prerequisite.document_name!r} in the table of contents; "
            f"move it after"
        )


@dataclass(kw_only=True)
class LearningPath:
    """
    The pages of the documentation in the order the table of contents gives them.
    """

    pages: tuple[LearningPage, ...]
    """
    The pages, in reading order.
    """

    def page_named(self, *, document_name: str) -> LearningPage | None:
        """
        :return: The page with this document name, if the path has one.
        """
        for page in self.pages:
            if page.document_name == document_name:
                return page
        return None

    def prerequisite_pages(self, *, page: LearningPage) -> tuple[LearningPage, ...]:
        """
        :return: The pages *page* names as prerequisites.
        :raises UnknownPrerequisiteError: When one of the names matches no page.
        """
        found = []
        for name in page.prerequisites:
            prerequisite = self.page_named(document_name=name)
            if prerequisite is None:
                raise UnknownPrerequisiteError(page=page, prerequisite_name=name)
            found.append(prerequisite)
        return tuple(found)

    def check_order(self) -> None:
        """
        Check that every page comes after all of its prerequisites.

        :raises UnknownPrerequisiteError: When a page names no page of the path.
        :raises PrerequisiteAfterPageError: When a page comes before a prerequisite.
        """
        position = {page.document_name: index for index, page in enumerate(self.pages)}
        for index, page in enumerate(self.pages):
            for prerequisite in self.prerequisite_pages(page=page):
                if position[prerequisite.document_name] >= index:
                    raise PrerequisiteAfterPageError(
                        page=page, prerequisite=prerequisite
                    )

    def graphviz_source(self, *, page_addresses: dict[str, str]) -> str:
        """
        :param page_addresses: The address of each page, by document name, that its
            node in the graph links to.
        :return: A Graphviz graph with an arrow from every prerequisite to the page
            needing it.
        """
        lines = [
            "digraph learning_path {",
            "  rankdir=LR;",
            '  node [shape=box, style="rounded,filled", fillcolor="#eef3fb", '
            'fontname="sans-serif"];',
        ]
        for page in self.pages:
            lines.append(
                f"  {quoted_for_dot(text=page.document_name)} "
                f"[label={quoted_for_dot(text=page.title)}, "
                f"URL={quoted_for_dot(text=page_addresses[page.document_name])}, "
                f'target="_top"];'
            )
        for page in self.pages:
            for prerequisite in page.prerequisites:
                lines.append(
                    f"  {quoted_for_dot(text=prerequisite)} -> "
                    f"{quoted_for_dot(text=page.document_name)};"
                )
        lines.append("}")
        return "\n".join(lines)


def quoted_for_dot(*, text: str) -> str:
    """
    :return: *text* as a quoted Graphviz string, its quotes and backslashes escaped.
    """
    return json.dumps(text, ensure_ascii=False)


# %% reading the path from Sphinx


@dataclass(kw_only=True)
class SphinxLearningPath:
    """
    The learning path of a Sphinx build, read from its table of contents and its pages'
    front matter.
    """

    environment: BuildEnvironment
    """
    The build's environment, after every page has been read.
    """

    @property
    def reading_order(self) -> list[str]:
        """
        :return: The document names in the order the table of contents gives them.
        """
        order: list[str] = []
        pending = [self.environment.config.root_doc]
        while pending:
            document_name = pending.pop(0)
            if document_name in order:
                continue
            order.append(document_name)
            pending[0:0] = self.environment.toctree_includes.get(document_name, [])
        return order

    @property
    def path(self) -> LearningPath:
        """
        :return: The path the build's pages make.
        """
        return LearningPath(
            pages=tuple(
                LearningPage(
                    document_name=document_name,
                    title=self.environment.titles[document_name].astext(),
                    prerequisites=self.prerequisite_names(document_name=document_name),
                )
                for document_name in self.reading_order
            )
        )

    def prerequisite_names(self, *, document_name: str) -> tuple[str, ...]:
        """
        :return: The prerequisites the page's front matter names; MyST keeps a list
            there as JSON text.
        """
        written = self.environment.metadata[document_name].get("prerequisites", "[]")
        if not isinstance(written, str):
            return tuple(written)
        if not written.lstrip().startswith("["):
            return (written.strip(),)
        return tuple(json.loads(written))


class BrokenLearningPathError(ExtensionError):
    """
    The table of contents breaks the learning path, which fails the build.
    """

    def __init__(
        self, *, cause: UnknownPrerequisiteError | PrerequisiteAfterPageError
    ) -> None:
        """
        :param cause: How the table of contents breaks it.
        """
        super().__init__(f"learning path: {cause}")


def check_learning_path(app: Sphinx, env: BuildEnvironment) -> None:
    """
    Fail the build when the table of contents breaks the learning path.
    """
    try:
        SphinxLearningPath(environment=env).path.check_order()
    except (UnknownPrerequisiteError, PrerequisiteAfterPageError) as error:
        raise BrokenLearningPathError(cause=error) from error


# %% what the reader sees


class LearningPathGraphPlaceholder(nodes.General, nodes.Element):
    """
    Where the graph of the whole learning path goes, once every page is known.
    """


class LearningPathGraphDirective(SphinxDirective):
    """
    ``{learning-path-graph}``: the graph of the whole learning path.
    """

    def run(self) -> list[nodes.Node]:
        """
        :return: A placeholder, replaced by the graph once every page is read.
        """
        return [LearningPathGraphPlaceholder()]


class LessonVideoFilePlaceholder(nodes.General, nodes.Element):
    """
    Where a video from ``_static/videos`` goes, once the builder says where the page
    lands.
    """


class LessonVideoDirective(SphinxDirective):
    """
    ``{lesson-video}``: the page's video, from YouTube (``:youtube: <video id>``) or,
    until it is uploaded, from a file in ``_static/videos`` (``:file: <name>.mp4``).
    """

    option_spec = {"youtube": directives.unchanged, "file": directives.unchanged}

    missing_source: ClassVar[str] = "lesson-video needs a :youtube: or a :file: option"
    """
    The error for a video given neither option.
    """

    def run(self) -> list[nodes.Node]:
        """
        :return: The video player.
        """
        if "youtube" not in self.options and "file" not in self.options:
            raise self.error(self.missing_source)
        if "youtube" in self.options:
            player = (
                '<iframe class="lesson-video" src="https://www.youtube-nocookie.com/'
                f'embed/{self.options["youtube"]}" allowfullscreen></iframe>'
            )
            return [nodes.raw("", player, format="html")]
        file_name = self.options["file"]
        placeholder = LessonVideoFilePlaceholder(file_name=file_name)
        if (Path(self.env.srcdir) / "_static" / "videos" / file_name).is_file():
            return [placeholder]
        missing = self.reporter.warning(
            f"lesson-video: _static/videos/{file_name} does not exist; render it first",
            line=self.lineno,
        )
        return [placeholder, missing]


def add_learning_path_parts(app: Sphinx, doctree: nodes.document, docname: str) -> None:
    """
    Put the box of prerequisites at the top of the page, and draw the graph where the
    page asks for it.
    """
    path = SphinxLearningPath(environment=app.env).path
    page = path.page_named(document_name=docname)
    if page is not None and page.prerequisites:
        box = prerequisite_box(app=app, path=path, page=page)
        section = doctree.next_node(nodes.section)
        if section is None:
            doctree.insert(0, box)
        else:
            section.insert(1, box)
    for placeholder in list(doctree.findall(LearningPathGraphPlaceholder)):
        drawn = graphviz()
        drawn["code"] = path.graphviz_source(
            page_addresses={
                each.document_name: app.builder.get_relative_uri(
                    docname, each.document_name
                )
                for each in path.pages
            }
        )
        drawn["options"] = {"docname": docname}
        drawn["classes"] = ["learning-path-graph"]
        placeholder.replace_self(drawn)
    for video in list(doctree.findall(LessonVideoFilePlaceholder)):
        address = relative_uri(
            app.builder.get_target_uri(docname),
            f"_static/videos/{video['file_name']}",
        )
        video.replace_self(
            nodes.raw(
                "",
                f'<video class="lesson-video" controls preload="metadata" '
                f'src="{address}"></video>',
                format="html",
            )
        )


def prerequisite_box(
    *, app: Sphinx, path: LearningPath, page: LearningPage
) -> nodes.Node:
    """
    :return: The box at the top of *page* that links the pages to read and watch first.
    """
    box = nodes.admonition(classes=["learning-path-prerequisites", "tip"])
    box += nodes.title(text="Read and watch first")
    listed = nodes.bullet_list()
    for prerequisite in path.prerequisite_pages(page=page):
        link = nodes.reference(
            text=prerequisite.title,
            refuri=app.builder.get_relative_uri(
                page.document_name, prerequisite.document_name
            ),
        )
        listed += nodes.list_item("", nodes.paragraph("", "", link))
    box += listed
    return box


def pages_to_rewrite(app: Sphinx, env: BuildEnvironment) -> list[str]:
    """
    :return: Every page of the path, so that the graph and the boxes of prerequisites
        follow a change to any page's title or prerequisites.
    """
    return SphinxLearningPath(environment=env).reading_order


# %% registration


def setup(app: Sphinx) -> dict[str, object]:
    """
    Register the learning path with Sphinx.
    """
    app.setup_extension("sphinx.ext.graphviz")
    app.add_node(LearningPathGraphPlaceholder)
    app.add_node(LessonVideoFilePlaceholder)
    app.add_directive("learning-path-graph", LearningPathGraphDirective)
    app.add_directive("lesson-video", LessonVideoDirective)
    app.connect("env-check-consistency", check_learning_path)
    app.connect("env-get-updated", pages_to_rewrite)
    app.connect("doctree-resolved", add_learning_path_parts)
    app.add_css_file("learning_path.css")
    return {"parallel_read_safe": True, "parallel_write_safe": True}
