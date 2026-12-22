"""
Tables written as LaTeX that a manuscript includes.
"""

from __future__ import annotations

# %% imports
from dataclasses import dataclass

# %% tables


@dataclass(kw_only=True)
class LatexTable:
    """
    A table in the style of the booktabs package, without its float and caption.
    """

    column_names: list[str]
    """
    The heading of every column.
    """

    cells: list[list[str]]
    """
    The LaTeX of the cells of every row, empty for a value that was not measured.
    """

    missing_cell: str = "--"
    """
    The text of an empty cell.
    """

    def render(self) -> str:
        """
        :return: The LaTeX of the table, its first column aligned left and the others
            right.
        """
        alignment = "l" + "r" * (len(self.column_names) - 1)
        lines = [
            rf"\begin{{tabular}}{{{alignment}}}",
            r"\toprule",
            " & ".join(self.column_names) + r" \\",
            r"\midrule",
            *(
                " & ".join(cell or self.missing_cell for cell in row) + r" \\"
                for row in self.cells
            ),
            r"\bottomrule",
            r"\end{tabular}",
        ]
        return "\n".join(lines) + "\n"
