"""Fill the documentation page template with the current haa_config.json.

Usage: python docs/build_page.py   ->  writes docs/ceiling-fan-homekit.html
"""
import html
import json
from pathlib import Path

DOCS = Path(__file__).resolve().parent
config = json.loads((DOCS.parent / "haa_config.json").read_text(encoding="utf-8"))
compact = json.dumps(config, separators=(",", ":"))
page = (DOCS / "page_template.html").read_text(encoding="utf-8").replace("{{CONFIG_JSON}}", html.escape(compact))
(DOCS / "ceiling-fan-homekit.html").write_text(page, encoding="utf-8")
print(f"wrote ceiling-fan-homekit.html ({len(page)} bytes, script {len(compact)} bytes)")
