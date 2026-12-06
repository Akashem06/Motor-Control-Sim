## @file   render_figures.py
#
#  @brief  Turn the design system figure sources into theme aware inline SVG for the Doxygen site
#
#  @date   2026-12-06
#  @author Aryan Kashem
#
#  @details Usage, python doxygen/figures/render_figures.py. Reads src/*.svg, writes site/<name>.html.
#           {{token}} becomes var(--token) so figures follow the site light / dark toggle, style rules and
#           marker ids are scoped per figure so they never collide with Doxygen classes or each other.
#           Pages pull a figure in with \htmlinclude <name>.html. PNG exports for posts still go through
#           the design system render.py, which reads the same sources

import re
import sys
from pathlib import Path
from xml.dom import minidom

HERE = Path(__file__).resolve().parent         # doxygen/figures
SRC = HERE / "src"                             # Token placeholder SVG sources
OUT = HERE / "site"                            # Generated fragments, git ignored
TOKENS_CSS = HERE.parent / "theme" / "tokens.css"

PLACEHOLDER = re.compile(r"\{\{([a-z0-9-]+)\}\}")
FONT_IMPORT = re.compile(r"^\s*@import[^\n]*\n", re.MULTILINE)
STYLE_BLOCK = re.compile(r"(<style>)(.*?)(</style>)", re.DOTALL)
RULE_START = re.compile(r"^(\s*)([^{}\n@][^{}\n]*?)\s*\{", re.MULTILINE)
ID_ATTR = re.compile(r'\bid="([^"]+)"')


def known_tokens():
    """
    @brief  Collect the custom property names defined in the synced tokens.css
    @return Set of token names without the leading dashes
    """
    return set(re.findall(r"^\s*--([a-z0-9-]+)\s*:", TOKENS_CSS.read_text(encoding="utf-8"), re.MULTILINE))


def scope_styles(svg, scope):
    """
    @brief  Prefix every selector in the SVG style block with the figure id
    @param  svg SVG text
    @param  scope CSS id selector, e.g. #fig-pipeline
    @return SVG text with scoped rules
    """
    def scope_rule(m):
        selectors = ", ".join(f"{scope} {s.strip()}" for s in m.group(2).split(","))
        return f"{m.group(1)}{selectors} {{"

    def scope_block(m):
        return m.group(1) + RULE_START.sub(scope_rule, FONT_IMPORT.sub("", m.group(2))) + m.group(3)

    return STYLE_BLOCK.sub(scope_block, svg)


def scope_ids(svg, prefix):
    """
    @brief  Prefix every element id and its url(#...) / href references
    @param  svg SVG text
    @param  prefix Figure name
    @return SVG text with unique ids
    """
    for old in set(ID_ATTR.findall(svg)):
        new = f"{prefix}-{old}"
        svg = svg.replace(f'id="{old}"', f'id="{new}"')
        svg = svg.replace(f"url(#{old})", f"url(#{new})")
        svg = svg.replace(f'href="#{old}"', f'href="#{new}"')
    return svg


def render(src, tokens):
    """
    @brief  Render one figure source to an inline HTML fragment
    @param  src Source SVG path
    @param  tokens Valid token names
    @return Fragment text
    """
    text = src.read_text(encoding="utf-8")
    minidom.parseString(text.encode("utf-8"))

    unknown = sorted(set(PLACEHOLDER.findall(text)) - tokens)
    if unknown:
        raise KeyError(f"{src.name}, unknown tokens {unknown}")

    name = src.stem
    svg = PLACEHOLDER.sub(lambda m: f"var(--{m.group(1)})", text)
    svg = scope_ids(svg, name)
    svg = scope_styles(svg, f"#fig-{name}")
    svg = svg.replace("<svg ", '<svg focusable="false" ', 1)
    return f'<div class="jfig" id="fig-{name}">\n{svg.strip()}\n</div>\n'


def main():
    """
    @brief  Render every figure in src/
    @return Process exit code
    """
    tokens = known_tokens()
    OUT.mkdir(exist_ok=True)
    sources = sorted(SRC.glob("*.svg"))
    for src in sources:
        dst = OUT / f"{src.stem}.html"
        dst.write_text(render(src, tokens), encoding="utf-8", newline="\n")
        print(f"  wrote {dst.relative_to(HERE.parent.parent)}")
    print(f"{len(sources)} figures")
    return 0


if __name__ == "__main__":
    sys.exit(main())
