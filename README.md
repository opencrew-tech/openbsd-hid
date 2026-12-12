# OpenBSD HID


## Description

Work in progress project to improve the uhid "situation" on OpenBSD:
a uhid(4) backend for libhidapi, and the ports that use it.

Ported and tested softwares:
- **OpenRGB**: Tested with multiple Corsair keyboards.
- **Mixxx**: Tested with the Native Instruments Traktor Kontrol S2 MK3.

Below are some images illustrating the setup and software in action:

<div style="text-align: center;">
    <img src=".readme/corsair.jpeg" alt="OpenRGB Corsair" width="800"/>
    <p><i>OpenRGB controlling a Corsair CORSAIR K70 RGB MK.2 </i></p>
</div>

<div style="text-align: center;">
    <img src=".readme/mixxx.gif" alt="Mixxx + OpenRGB" width="800"/>
    <p><i>Mixxx controlled by a Native Instruments Traktor Kontrol S2 MK3 and OpenRGB
controlling a Corsair Gaming K70 RGB RAPIDFIRE</i></p>
</div>


## Kernel

All the kernel changes are in OpenBSD -current (December 2026).

The backend needs these ones:

* the `USB_GET_INTERFACE_ID` ioctl
* output reports over the interrupt OUT pipe, feature reports over the
  control pipe
* one whole report per read(2)
* report IDs above 127
* `USB_GET_REPORT` on numbered reports

## Ports

The following ports are in `ports/` folder:

* `audio/mixxx` and its dependencies
* `comms/libhidapi` with the new backend
* `sysutils/openrgb`

### libhidapi consumers to check

`libhidapi.so` and `hidapi.pc` now point at the uhid backend, so these
switch from libusb to uhid on their own:

| Port | Finds hidapi through | To check |
|---|---|---|
| devel/openocd | `pkg-config hidapi` | build, `ldd`, CMSIS-DAP adapters over HID |
| devel/libsigrok | `pkg-config hidapi` | build, `ldd`, HID cable multimeters |
| emulators/dolphin | `find_library(hidapi)` | build, `ldd`, Wiimote and gamepads |
| comms/py-hid | `dlopen()` of `libhidapi.so` | `import hid` and enumeration, no rebuild |

These name `hidapi-libusb` and stay on libusb, which goes through ugen(4)
and so cannot read devices attached to uhidev(4):

| Port | To check |
|---|---|
| audio/mixxx | switch to `hidapi-openbsd` (WANTLIB and `Findhidapi.cmake`), Traktor S2 MK3 |
| cad/prusaslicer | switch to `hidapi-openbsd` or not (3D mice), still builds |
| x11/kde-plasma/kdeplasma-addons | switch to `hidapi-openbsd` or not, still builds |

Already on `hidapi-openbsd`:

| Port | To check |
|---|---|
| sysutils/openrgb | builds against 0.16, K70 RGB control with patches 1 and 2 |
