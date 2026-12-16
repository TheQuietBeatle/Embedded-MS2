# make_page.py - turns page.html into page_html.h (a C string the Pico serves).
# Run it after editing page.html:   python make_page.py
import pathlib

here = pathlib.Path(__file__).parent
html = (here / "page.html").read_text(encoding="utf-8")
lines = []
for line in html.splitlines():
    line = line.strip()
    if not line:
        continue
    esc = line.replace("\\", "\\\\").replace('"', '\\"')
    lines.append(f'"{esc}\\n"')
out = ("// page_html.h - GENERATED from page.html by make_page.py. Edit page.html, not this file.\n"
       "#ifndef PAGE_HTML_H\n#define PAGE_HTML_H\n"
       "static const char PAGE[] =\n" + "\n".join(lines) + ";\n#endif\n")
(here / "page_html.h").write_text(out, encoding="utf-8")
print(f"page_html.h written ({len(html)} bytes of HTML)")
