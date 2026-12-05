"""Compile the vendored TinyUSB device, CDC class, and AT32 FSDEV port."""
from pathlib import Path

Import("env")

root = Path(env.subst("$PROJECT_DIR"))
usb = root / "vendor/tinyusb/src"
env.Append(CPPPATH=[str(root / "config/fnirsi/usb"), str(usb)])
env.BuildSources(
    env.subst("$BUILD_DIR/fnirsi-usb"), str(usb),
    src_filter=[
        "-<*>",
        "+<tusb.c>",
        "+<common/tusb_fifo.c>",
        "+<device/usbd.c>",
        "+<class/cdc/cdc_device.c>",
        "+<portable/st/stm32_fsdev/dcd_stm32_fsdev.c>",
        "+<portable/st/stm32_fsdev/fsdev_common.c>",
    ],
)
