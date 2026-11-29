from datetime import date
from pathlib import Path

from pygments.lexers.special import TextLexer
from sphinx.highlighting import lexers

project = "motion-spec"
author = "Sven Schneider, Vamsi Kalagaturu"
copyright = f"{date.today().year}, SECORO AG"
extensions = ["myst_parser", "sphinx.ext.graphviz", "sphinx.ext.mathjax"]
myst_heading_anchors = 3
html_theme = "furo"
html_title = "motion-spec"
html_theme_options = {
    "footer_icons": [
        {"name": "SECORO", "url": "https://secoro.uni-bremen.de", "html": "secoro.uni-bremen.de"}
    ]
}
html_static_path = ["_static"]
templates_path = ["_templates"]
graphviz_output_format = "svg"

myst_enable_extensions = ["colon_fence", "deflist"]
for _language in ("robmot", "fsm", "scene", "scenex", "bdd", "bddx"):
    lexers[_language] = TextLexer()
numfig = True
math_numfig = True
exclude_patterns = ["_plots"]


def _generate_dsl_path_diagrams(app):
    import runpy
    import sys

    plots_dir = Path(__file__).parent / "_plots"
    output_dir = Path(__file__).parent / "_static" / "dsl-paths"
    output_dir.mkdir(parents=True, exist_ok=True)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    sys.path.insert(0, str(plots_dir))
    try:
        for name in ("path_frame", "speed_profile"):
            plt.close("all")
            runpy.run_path(str(plots_dir / f"{name}.py"), run_name="__main__")
            plt.savefig(output_dir / f"{name}.svg")
            plt.close("all")

        for kind in ("lerp", "circle", "arc", "helix", "figure8"):
            plt.close("all")
            runpy.run_path(
                str(plots_dir / "path_kind_single.py"),
                init_globals={"PANEL_NAME": kind},
                run_name="__main__",
            )
            plt.savefig(output_dir / f"path_kind_{kind}.svg")
            plt.close("all")
    finally:
        sys.path.remove(str(plots_dir))


def setup(app):
    app.connect("builder-inited", _generate_dsl_path_diagrams)
