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

`ports/` holds full port directories, to copy into a ports tree.

`comms/libhidapi` is hidapi 0.16.0 with the uhid backend. It installs
one library, `libhidapi`, and drops the libusb backend, which goes
through ugen(4) and so cannot reach the devices uhidev(4) has claimed.

New ports using it:

* `audio/mixxx` and its dependencies, tested with a Traktor Kontrol
  S2 MK3
* `sysutils/openrgb`, tested with Corsair keyboards
* `comms/py-hid`

`audio/portaudio-svn` is the port of the tree with a fixed sndio
backend: real latency and timestamps, xrun reporting, working stop,
abort and blocking API. Mixxx needs it for usable audio.

Ports of the tree that linked `hidapi-libusb`, moved to `hidapi`, not
tested yet:

* `cad/prusaslicer`
* `comms/sigrok/libsigrok`
* `devel/openocd`
* `emulators/dolphin`
* `x11/kde-plasma/kdeplasma-addons`
