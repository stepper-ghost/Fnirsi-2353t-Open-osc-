# TinyUSB device subset

Source is [TinyUSB at 9ca6c40439c2b75dd9edd6dcdcf02eb5f759e0e5](https://github.com/hathach/tinyusb/tree/9ca6c40439c2b75dd9edd6dcdcf02eb5f759e0e5), distributed under the included MIT license. This copy contains the CDC and USBTMC classes, device core, bare-metal OS adapter, and shared STM32 FSDEV driver with its AT32 port. The files are unchanged from upstream. The FNIRSI target provides the USB clock configuration and the small AT32 header subset under `config/fnirsi/usb`.
