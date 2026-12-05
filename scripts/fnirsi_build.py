"""Build only the AT32 guest image and OpenOSC's existing DSP subset."""
from pathlib import Path
import os
import struct
import subprocess
import sys

Import("env")

root = Path(env.subst("$PROJECT_DIR"))
sys.path.insert(0, str(root / "scripts"))
import cmsis_dsp
import i18n

env.Replace(PROGNAME="OpenOSC-FNIRSI-2C53T-guest")
env.Append(
    CPPPATH=[str(cmsis_dsp.INCLUDE), str(root / "vendor/cmsis")],
    CPPDEFINES=cmsis_dsp.real_fft_defines(1024),
    CXXFLAGS=["-std=gnu++17", "-fno-exceptions", "-fno-rtti"],
    LINKFLAGS=["-mfloat-abi=hard", "-mfpu=fpv4-sp-d16", "--specs=nano.specs", "--specs=nosys.specs"],
)
dsp_root = root / "vendor/cmsis_dsp/Source"
env.BuildSources(
    env.subst("$BUILD_DIR/fnirsi-dsp"), str(dsp_root),
    src_filter=["-<*>"] + [f"+<{p.relative_to(dsp_root).as_posix()}>" for p in cmsis_dsp.SOURCES],
)
# Keep the instrument's common English UI texts in resident flash.
ui_catalog = Path(env.subst("$BUILD_DIR")) / "fnirsi-i18n"
ui_header = ui_catalog / "openosc/i18n/text_id.hpp"
ui_header.parent.mkdir(parents=True, exist_ok=True)
header, source, _ = i18n.render(i18n.release_locales("en"))
for path, content in ((ui_header, header), (ui_catalog / "catalog.cpp", source)):
    if not path.exists() or path.read_text(encoding="utf-8") != content:
        path.write_text(content, encoding="utf-8")
env.Prepend(CPPPATH=[str(ui_catalog)])
env.BuildSources(env.subst("$BUILD_DIR/fnirsi-ui-catalog"), str(ui_catalog), src_filter=["+<catalog.cpp>"])
fatfs_root = root / "vendor/fatfs"
env.Append(CPPPATH=[str(fatfs_root)])
env.BuildSources(env.subst("$BUILD_DIR/fnirsi-fatfs"), str(fatfs_root), src_filter=["+<ff.c>"])
env.SConscript(str(root / "scripts/fnirsi_usb.py"), exports={"env": env})

fpga_payload = None
if stock := os.environ.get("OPENOSC_FNIRSI_STOCK"):
    from extract_fnirsi_fpga import extract

    stock_path = Path(stock).resolve()
    fpga_payload = extract(stock_path.read_bytes())
    env.Append(CPPDEFINES=["OPENOSC_FNIRSI_EMBED_FPGA"])
    build = Path(env.subst("$BUILD_DIR"))
    generated = build / "fnirsi-input"
    generated.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [sys.executable, str(root / "scripts/extract_fnirsi_fpga.py"),
         str(stock_path), str(generated / "fnirsi_fpga.S")],
        check=True,
    )
    env.BuildSources(str(build / "fnirsi-stock"), str(generated), src_filter=["+<fnirsi_fpga.S>"])


def check_guest(target, source, env):
    image = Path(str(target[0]))
    data = image.read_bytes()
    base, limit = 0x08007000, 0x080F0000
    if not 448 <= len(data) <= limit - base:
        raise ValueError(f"Outside the FNIRSI guest image bounds: {len(data)} bytes")
    stack, reset = struct.unpack_from("<II", data)
    if stack != 0x20037FE0 or not reset & 1 or not base <= reset - 1 < base + len(data):
        raise ValueError(f"Invalid FNIRSI guest vector table: SP={stack:#010x}, reset={reset:#010x}")
    def vector(slot):
        return struct.unpack_from("<I", data, 4 * slot)[0]

    # External IRQs follow the 16 core vectors. All USB IRQs share a dispatcher.
    usb = vector(16 + 19)
    if usb != vector(16 + 20) or usb != vector(16 + 42):
        raise ValueError("FNIRSI USB IRQ vectors must use one dispatcher")
    handlers = (reset, vector(16), vector(15), vector(16 + 9), usb, vector(16 + 38))
    if len(set(handlers)) != len(handlers) or any(
        not address & 1 or not base <= address - 1 < base + len(data) for address in handlers
    ):
        raise ValueError("Invalid FNIRSI guest interrupt vectors")
    if fpga_payload is not None and data.count(fpga_payload) != 1:
        raise ValueError("FNIRSI guest must contain the checked FPGA payload exactly once")
    print(f"Verified FNIRSI guest image at {base:#010x}, {len(data)} bytes")


def reject_upload(*args, **kwargs):
    raise RuntimeError("The FNIRSI target builds a guest application and has no automatic upload.")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", check_guest)
env.AddPreAction("upload", reject_upload)
