"""The CMSIS-DSP v1.14.4 subset OpenOSC links (vendor/cmsis_dsp): used by the firmware build. Only the tables of a 2048-point real FFT are compiled."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INCLUDE = ROOT / "vendor/cmsis_dsp/Include"
SOURCES = [ROOT / "vendor/cmsis_dsp/Source" / name for name in (
    "TransformFunctions/arm_rfft_fast_f32.c", "TransformFunctions/arm_rfft_fast_init_f32.c",
    "TransformFunctions/arm_cfft_f32.c", "TransformFunctions/arm_cfft_init_f32.c",
    "TransformFunctions/arm_cfft_radix8_f32.c", "TransformFunctions/arm_bitreversal2.c",
    "ComplexMathFunctions/arm_cmplx_mag_f32.c",
    "CommonTables/arm_common_tables.c", "CommonTables/arm_const_structs.c")]
def real_fft_defines(points):
    complex_points = points // 2
    return ["ARM_DSP_CONFIG_TABLES", "ARM_FFT_ALLOW_TABLES", f"ARM_TABLE_TWIDDLECOEF_F32_{complex_points}",
            f"ARM_TABLE_BITREVIDX_FLT_{complex_points}", f"ARM_TABLE_TWIDDLECOEF_RFFT_F32_{points}"]


DEFINES = real_fft_defines(2048)
