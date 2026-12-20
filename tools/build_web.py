"""Builds the web pages for the LittleFS image.

Sources are in web/: index.html, tune.html, program.html. They load the
shared common.css and common.js by relative path (<link rel="stylesheet"
href="common.css">, <script src="common.js"></script>), so they also open
styled straight from disk. Each page is written to data/<page>.gz with those
two files copied into it. The firmware serves the .gz with Content-Encoding: gzip,
so the browser gets one small file per page.

Runs before every PlatformIO build/uploadfs (extra_scripts in platformio.ini),
or by hand:  python3 tools/build_web.py
data/ is generated: edit the files in web/.
"""
import gzip
import os
import re

PAGES = ["index.html", "tune.html", "program.html"]
CSS_LINK = re.compile(r'<link rel="stylesheet" href="([\w.\-]+)">')
JS_SRC = re.compile(r'<script src="([\w.\-]+)"></script>')


def project_dir():
    try:
        return env.subst("$PROJECT_DIR")  # noqa: F821 (set by PlatformIO)
    except NameError:
        return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def build(root):
    web = os.path.join(root, "web")
    data = os.path.join(root, "data")
    os.makedirs(data, exist_ok=True)

    def read(name):
        with open(os.path.join(web, name), encoding="utf-8") as f:
            return f.read()

    for page in PAGES:
        text = read(page)
        text = CSS_LINK.sub(lambda m: "<style>\n" + read(m.group(1)) + "</style>", text)
        text = JS_SRC.sub(lambda m: "<script>\n" + read(m.group(1)) + "</script>", text)
        raw = text.encode("utf-8")
        out = os.path.join(data, page + ".gz")
        # mtime=0: the same source gives the same bytes (no needless uploads)
        packed = gzip.compress(raw, compresslevel=9, mtime=0)
        old = None
        if os.path.exists(out):
            with open(out, "rb") as f:
                old = f.read()
        if old != packed:
            with open(out, "wb") as f:
                f.write(packed)
        print("build_web: %s %d -> %d bytes" % (page, len(raw), len(packed)))
        # A plain copy in data/ (e.g. from before web/ existed) is never served
        # while the .gz is there. Not deleted here, in case it holds edits.
        stale = os.path.join(data, page)
        if os.path.exists(stale):
            print("build_web: WARNING data/%s is not used (edit web/%s instead)" % (page, page))


try:
    Import("env")  # noqa: F821
except NameError:
    pass
build(project_dir())
