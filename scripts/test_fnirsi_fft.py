"""Verify the FNIRSI transform using the same CMSIS-DSP subset as the target."""
import os
from pathlib import Path
import subprocess
import tempfile

from cmsis_dsp import ROOT, INCLUDE, SOURCES, real_fft_defines


def main():
    flags = ["-O2", "-D__GNUC_PYTHON__", "-DOPENOSC_FNIRSI_2C53T", f"-I{INCLUDE}", "-Iinclude"]
    flags.extend(f"-D{define}" for define in real_fft_defines(1024))
    with tempfile.TemporaryDirectory(prefix="fnirsi-fft-") as directory:
        work = Path(directory)
        objects = []
        for source in SOURCES:
            output = work / f"{source.stem}.o"
            subprocess.run([os.environ.get("CC", "gcc"), *flags, "-c", source, "-o", output],
                           cwd=ROOT, check=True)
            objects.append(output)
        runner = work / ("test.exe" if os.name == "nt" else "test")
        subprocess.run(
            [os.environ.get("CXX", "g++"), "-std=c++17", *flags, "tests/test_fnirsi_fft.cpp",
             "src/acquisition/frame.cpp", "src/acquisition/spectrum.cpp", "src/acquisition/spectrum_peak.cpp",
             *objects, "-o", runner],
            cwd=ROOT, check=True,
        )
        subprocess.run([runner], check=True)


if __name__ == "__main__":
    main()
