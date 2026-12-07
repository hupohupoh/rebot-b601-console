"""Build BoardUI's public recipes as offline CSS for the native HTML console.

Run with Python and npm installed. The Jetson only serves the generated CSS.
"""
import concurrent.futures
import json
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parents[1]
ITEMS = "theme typography globals button input select chip segmented-control status-dot stat-cards slider".split()


def item(name):
    with urlopen(f"https://www.boardui.com/r/{name}.json", timeout=30) as response:
        return json.load(response)["files"]


def styles(source):
    def group(name):
        return " ".join(re.findall(r'"([^"]+)"', re.search(rf'\b{name}: \[(.*?)\]\.join', source["button.tsx"], re.S)[1]))

    def field(name):
        return re.search(rf'{name}: "([^"]+)"', source["chip.tsx"])[1]

    def rule(selector, classes):
        return f"{selector} {{ @apply {classes}; }}\n"

    select = source["select.tsx"].partition("ref={triggerRef}")[2].partition("triggerClassName,")[0]
    select_recipes = re.findall(r'^\s*"([^"]+)",?$', select, re.M)
    stat_label = re.search(r'<p className="([^"]+)">\{stat.label\}', source["stat-cards.tsx"])[1]
    stat_value = re.search(r'<p className="([^"]+)">\{stat.value\}', source["stat-cards.tsx"])[1]
    track = re.search(r'"(relative inline-flex items-start[^"]+)"', source["segmented-control.tsx"])[1]
    segment = re.search(r'"(relative z-10 inline-flex cursor-pointer[^"]+)"', source["segmented-control.tsx"])[1]
    table = source["globals.css"].partition(".bui-table {")[2].partition("/* Agent Thinking")[0]
    table = (".bui-table {" + table).replace(".bui-table.bui-table-sm", "table").replace(".bui-table", "table")
    css = ['@import "tailwindcss" source(none);', '@import "./theme.css";', '@import "./typography.css";',
           '@utility ease { transition-timing-function: ease; }', table]
    css.append(rule("button,.btn", group("base") + " h-9 rounded-2lg px-3 text-body-medium " + group("secondary")))
    for variant in ("primary", "danger"):
        css.append(rule(f".btn.{variant},button.{variant}", group(variant) + " border-transparent"))
    css.append(rule("select", " ".join(select_recipes) + " gap-1.5 px-2.5 py-2 text-body-medium"))
    input_field = re.search(r'field: \[(.*?)\]\.join', source["input.tsx"], re.S)[1]
    css.append(rule('input:not([type=range],[type=checkbox],[type=radio]),textarea',
                    " ".join(re.findall(r'"([^"]+)"', input_field)) +
                    " p-2 font-sans text-body-regular text-text-primary outline-none hover:ring-border-button-hover focus:ring-border-button-active disabled:text-input-disabled-text"))
    css.append(rule(".wb-nav", track + " bg-segmented-control-background p-1"))
    css.append(rule(".wb-nav a", segment + " transition-colors duration-200 text-body-regular text-text-secondary hover:text-text-primary"))
    css.append(rule('.wb-nav a[aria-current=page]', "bg-segmented-control-selected-background shadow-2xs text-body-medium text-text-primary"))
    css.append(rule(".wb-chip", field("base") + " " + field("caption") + " " + field("neutral")))
    dot = re.search(r'base: "([^"]+)"', source["status-dot.tsx"])[1]
    css.append(rule(".wb-dot", dot + " bg-neutral-200"))
    css.append(rule(".wb-dot::after", "size-1.5 rounded-full bg-neutral-500"))
    css.append(rule('[data-state=online] .wb-dot', "bg-status-dot-green-halo"))
    css.append(rule('[data-state=online] .wb-dot::after', "bg-green-500"))
    css.append(rule(".wh-run-stats dt", stat_label))
    css.append(rule(".wh-run-stats dd", stat_value))
    css.append(rule("label", "text-body-medium text-text-primary"))
    css.append(rule("hr", "h-px bg-separator-border"))
    css.append(rule("input[type=range]::-webkit-slider-runnable-track",
                    "h-1.5 rounded-full bg-background-tertiary-default shadow-[inset_0_1px_1px_rgb(0_0_0/0.06)]"))
    css.append(rule("input[type=range]::-webkit-slider-thumb",
                    "size-5 rounded-full border border-border-button-default bg-background-primary-default shadow-xs"))
    return "\n".join(css)


def build():
    with tempfile.TemporaryDirectory() as temp:
        directory = Path(temp)
        with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
            sources = {Path(f["path"]).name: f["content"] for files in pool.map(item, ITEMS) for f in files}
        for name in ("theme.css", "typography.css"):
            (directory / name).write_text(sources[name], encoding="utf-8")
        (directory / "native.css").write_text(styles(sources), encoding="utf-8")
        npm = shutil.which("npm.cmd" if os.name == "nt" else "npm")
        subprocess.run([npm, "install", "--no-audit", "--no-fund", "--ignore-scripts",
                        "tailwindcss@4.3.5", "@tailwindcss/cli@4.3.5"], cwd=temp, check=True)
        cli = directory / "node_modules/@tailwindcss/cli/dist/index.mjs"
        output = ROOT / "rebot_console/static/boardui/controls.css"
        subprocess.run(["node", cli, "-i", "native.css", "-o", output, "--minify"], cwd=temp, check=True)


if __name__ == "__main__":
    build()
