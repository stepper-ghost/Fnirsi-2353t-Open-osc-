#!/usr/bin/env python3
"""Generate the LVGL fonts that draw translated text, and check their glyph coverage.

  python3 scripts/build_fonts.py            # regenerate the localized faces and the CJK subsets
  python3 scripts/build_fonts.py --all      # every font of config/fonts.json (numeric, segment-free ones too)
  python3 scripts/build_fonts.py --check    # no network: every locale character is in each localized face
                                            # or its fallback (the checked-in src/ui/fonts/*.c)

Sources are pinned by URL and SHA-256 in config/fonts.json and cached in build/fonts/. The converter is
lv_font_conv at the manifest's version, run through npx (or $LV_FONT_CONV). A localized face carries
ASCII, the manifest's default symbols and every other character of locales/*.json it has; the
ideographs (and CJK punctuation) go to a Noto Sans SC subset at the face's size, its LVGL fallback.
"""
import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import i18n  # noqa: E402

MANIFEST = ROOT / "config/fonts.json"
OUTPUT = ROOT / "src/ui/fonts"
CACHE = ROOT / "build/fonts"


def manifest():
    return json.loads(MANIFEST.read_text(encoding="utf-8"))


def download(url, path, digest):
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(url, timeout=60) as response:
            path.write_bytes(response.read())
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != digest:
        raise SystemExit(f"{path.name}: SHA-256 {actual}, expected {digest}")


def instance_path(source, instance):
    name = instance.get("static_font", f"{source['family']}-wght{instance['wght']}-wdth{instance.get('wdth', 100)}.ttf")
    return CACHE / "instances" / name


def prepare(m):
    """Every source downloaded and verified, every instance a static TTF (fontTools)."""
    from fontTools.ttLib import TTFont
    from fontTools.varLib.instancer import instantiateVariableFont
    for source in m["fonts"]:
        variable = CACHE / "sources" / f"{source['family']}-Variable.ttf"
        download(source["source_url"], variable, source["sha256"])
        licence = OUTPUT / source["license_file"]
        if hashlib.sha256(licence.read_bytes()).hexdigest() != source["license_sha256"]:
            raise SystemExit(f"Licence hash mismatch: {licence}")
        for instance in source["instances"]:
            path = instance_path(source, instance)
            if path.exists():
                continue
            path.parent.mkdir(parents=True, exist_ok=True)
            axes = {"wght": instance["wght"]}
            font = TTFont(variable)
            if any(a.axisTag == "wdth" for a in font["fvar"].axes):
                axes["wdth"] = instance.get("wdth", 100)
            instantiateVariableFont(font, axes, inplace=True).save(path)
    icons = CACHE / "sources/tabler-icons.ttf"
    if not icons.exists():
        import io
        import tarfile
        with urllib.request.urlopen(m["icons"]["tarball"], timeout=60) as response:
            data = response.read()
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
            member = next(x for x in archive.getmembers() if x.name.endswith("/tabler-icons.ttf"))
            icons.write_bytes(archive.extractfile(member).read())
    if hashlib.sha256(icons.read_bytes()).hexdigest() != m["icons"]["sha256"]:
        raise SystemExit("Tabler icon font hash mismatch")
    return icons


def converter(m):
    if os.environ.get("LV_FONT_CONV"):
        return [os.environ["LV_FONT_CONV"]]
    return ["npx", "--yes", f"{m['converter']['package']}@{m['converter']['version']}"]


def find(m, name):
    for source in m["fonts"]:
        for instance in source["instances"]:
            if instance["name"] == name:
                return source, instance
    raise SystemExit(f"config/fonts.json: no instance {name}")


def symbols(codepoints):
    return "".join(chr(c) for c in codepoints)


def plan(m):
    """The characters of each localized face and of each CJK subset."""
    from fontTools.ttLib import TTFont
    used = [c for c in i18n.characters() if c > 0x7E]
    localized = m["localized"]
    faces, cjk = {}, {name: set() for name in localized["cjk"]}
    static = {name: {int(c, 16) for c in item["codepoints"]} for name, item in localized.get("static", {}).items()}
    for face in localized["faces"]:
        source, instance = find(m, face)
        cmap = TTFont(instance_path(source, instance)).getBestCmap()
        fallback = localized["fallback"][face]
        kept = static.get(fallback, set()) # Drawn by a static font in the chain: not generated here.
        own = sorted((set(c for c in used if c in cmap) | set(map(ord, m["converter"]["default_symbols"]))) - kept)
        faces[face] = own
        subset = localized["static"][fallback]["fallback"] if fallback in static else fallback
        cjk[subset].update(c for c in used if c not in cmap and c not in kept)
    return faces, {k: sorted(v) for k, v in cjk.items()}


LINE = re.compile(r"(\.line_height = )(\d+)(,.*\n.*\.base_line = )(-?\d+)")


def metrics(path):
    match = LINE.search(path.read_text(encoding="utf-8"))
    return int(match.group(2)), int(match.group(4))


def pin(path, line_height, base_line):
    """The face's line height and baseline as its ASCII set has them: English layouts stay as they were
    (lv_font_conv takes them from the tallest included glyph: Cyrillic capitals would grow them)."""
    text = path.read_text(encoding="utf-8")
    path.write_text(LINE.sub(lambda m: f"{m.group(1)}{line_height}{m.group(3)}{base_line}", text, count=1), encoding="utf-8")


def run(command):
    subprocess.run([str(c) for c in command], cwd=ROOT, check=True, stdout=subprocess.DEVNULL)


def generate(m, everything):
    icons = prepare(m)
    conv = converter(m)
    settings = m["converter"]
    options = ["--bpp", str(settings["bpp"]), "--format", "lvgl", "--no-compress", "--no-kerning", "--lv-include", "lvgl.h"]
    faces, cjk = plan(m)
    localized = m["localized"]
    for name, chars in cjk.items(): # The subsets first: each face's file names its fallback.
        source, instance = find(m, name)
        out = OUTPUT / f"{name}.c"
        packed = [o for o in options if o != "--no-compress"] if instance.get("compress") else options # RLE (LV_USE_FONT_COMPRESSED).
        run([*conv, "--size", instance["size"], *packed, "--font", instance_path(source, instance).relative_to(ROOT),
             "--symbols", symbols(chars), "--lv-font-name", f"openosc_{name}", "-o", out.relative_to(ROOT)])
        print(f"{name}: {len(chars)} glyphs")
    for face, chars in faces.items():
        source, instance = find(m, face)
        out = OUTPUT / f"{face}.c"
        font = ["--font", instance_path(source, instance).relative_to(ROOT)]
        reference = CACHE / "reference" / f"{face}.c" # ASCII and the default symbols: the face's line metrics.
        reference.parent.mkdir(parents=True, exist_ok=True)
        run([*conv, "--size", instance["size"], *options, *font, "-r", settings["default_range"],
             "--symbols", settings["default_symbols"], "--lv-font-name", f"openosc_{face}", "-o", reference.relative_to(ROOT)])
        run([*conv, "--size", instance["size"], *options, *font, "-r", settings["default_range"], "--symbols", symbols(chars),
             "--lv-font-name", f"openosc_{face}", "--lv-fallback", f"openosc_{localized['fallback'][face]}", "-o", out.relative_to(ROOT)])
        pin(out, *metrics(reference))
        if face in {"ui_11c", "ui_14", "ui_24", "mono_12"}:
            fallback = f"    .fallback = &openosc_{localized['fallback'][face]},"
            source_text = out.read_text(encoding="utf-8")
            out.write_text(source_text.replace(
                fallback, f"#if !defined(OPENOSC_FNIRSI_2C53T)\n{fallback}\n#endif"), encoding="utf-8")
        print(f"{face}: ASCII + {len(chars)} glyphs, fallback {localized['fallback'][face]}, line {metrics(out)}")
    if everything: # The other faces exactly as the manifest defines them (digits and their symbols).
        for source in m["fonts"]:
            for instance in source["instances"]:
                name = instance["name"]
                if name in faces or name in cjk:
                    continue
                selection = ["--symbols", instance["symbols"]] if "symbols" in instance else \
                    ["-r", settings["default_range"], "--symbols", settings["default_symbols"]]
                run([*conv, "--size", instance["size"], *options, "--font", instance_path(source, instance).relative_to(ROOT),
                     *selection, "--lv-font-name", f"openosc_{name}", "-o", (OUTPUT / f"{name}.c").relative_to(ROOT)])
        for size in m["icons"]["firmware"]["sizes"]:
            ranges = ",".join(hex(m["icons"]["selected"][g]) for g in m["icons"]["firmware"]["glyphs"])
            run([*conv, "--size", size, *options, "--font", icons.relative_to(ROOT), "-r", ranges,
                 "--lv-font-name", f"openosc_icons_{size}", "-o", (OUTPUT / f"icons_{size}.c").relative_to(ROOT)])


RANGE = re.compile(r"\.range_start = (\d+), \.range_length = (\d+), \.glyph_id_start = \d+,\s*"
                   r"\.unicode_list = (\w+|NULL)", re.S)


def coverage(path):
    """The code points an lv_font_conv C file has (its cmaps: ranges and sparse lists) and its fallback."""
    text = path.read_text(encoding="utf-8")
    points = set()
    for start, length, listed in RANGE.findall(text):
        start, length = int(start), int(length)
        if listed == "NULL":
            points.update(range(start, start + length))
            continue
        body = re.search(rf"static const uint16_t {listed}\[\] = \{{(.*?)\}};", text, re.S).group(1)
        points.update(start + int(x, 0) for x in re.findall(r"0x[0-9a-fA-F]+|\d+", body))
    fallback = re.search(r"\.fallback = &(\w+)", text)
    return points, fallback.group(1).removeprefix("openosc_") if fallback else None


def check(m):
    """Every character of every locale (and the pseudo-locale) drawn by each localized face or a font
    of its fallback chain (LVGL follows .fallback recursively)."""
    used = set(i18n.characters())
    problems = []
    for face in m["localized"]["faces"]:
        expected = m["localized"]["fallback"][face]
        covered, chain, name = set(), [], face
        while name and name not in chain:
            chain.append(name)
            points, name = coverage(OUTPUT / f"{name}.c")
            covered |= points
        if len(chain) < 2 or chain[1] != expected:
            problems.append(f"{face}.c: fallback {chain[1:2]}, expected {expected} (run scripts/build_fonts.py)")
            continue
        missing = sorted(c for c in used if c not in covered)
        if missing:
            problems.append(f"{' -> '.join(chain)}: {len(missing)} missing glyph(s): " +
                            " ".join(f"U+{c:04X} {chr(c)}" for c in missing[:20]))
    return problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--all", action="store_true", help="also regenerate the numeric and icon fonts")
    parser.add_argument("--check", action="store_true", help="check the checked-in fonts' coverage only")
    args = parser.parse_args(argv)
    m = manifest()
    if not args.check:
        generate(m, args.all)
    problems = check(m)
    for p in problems:
        print(f"fonts: {p}", file=sys.stderr)
    if not problems:
        print(f"fonts: {len(i18n.characters())} characters of {len(i18n.load())} locales covered by every localized face")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
