# POCO X3 NFC (`surya`)

Port of ios-sweet to the POCO X3 NFC, which has the same SM7150 SoC as `sweet`.

**Status (2026-12-26): iOS starts on a surya and reaches the Apple logo; the
home screen is not confirmed yet. The touch chip is detected and runs its firmware;
finger reports have not been checked.**
`fastboot boot` accepts the image, the framebuffer console is correct, and the
shim reads the UFS partition table and finds `userdata`. The touch
driver's report handling has only run against a simulator
(`tools/test-surya-touch.py`).

## What differs from sweet

Read from the live device tree of a surya (Huaxing panel, Android 17 ROM):

| | sweet | surya |
| --- | --- | --- |
| RAM, GIC, UFS host | | same addresses |
| Boot splash framebuffer | `0x9c000000`, `0x1700000` | same |
| Panel | 1080x2400 | 1080x2400, NT36672C, Huaxing or Tianma |
| Touch | Goodix, I2C, 0xa84000 | NT36672C, SPI SE0 `0x880000`, 8 MHz |
| Touch reset / IRQ | | GPIO 8 / GPIO 9 |
| Touch firmware | in the chip's flash | none in the chip: loaded by the driver at each reset |

- `xnu/patches/0082-surya-novatek-touch.patch` adds `bsd/dev/surya_touch.c`. It
  starts when the device tree has `/surya-touch`; the Goodix driver then stays
  off, because it would drive rails and GPIOs that are wired differently here.
- `tools/mkadt.py --board surya --touch-fw FILE` emits that node. One kernel
  serves both phones, and the default sweet tree is unchanged.
- `tools/build-surya-boot.py` builds the boot image with Python and Zig only.
- Boot-args: `suryatouch=0` disables touch, `suryatouchdelay=N` sets the
  seconds before it starts (default 45).

Not checked on surya: buttons, USB, backlight, display off/on, CPU bring-up.
They use sweet's drivers as they are. There is no GPU, Wi-Fi, modem, audio or
camera support, as on sweet.

## Steps

You need an unlocked bootloader. Follow the main README, with these changes.

**0. Back up.** With adb root, pull the partitions README step 0 lists, plus the
touch firmware for your panel. The firmware is not redistributable; `backup/`
is ignored by git.

```sh
adb shell 'grep -o "nt36672c_[a-z]*" /proc/cmdline'      # huaxing or tianma
adb pull /vendor/firmware/novatek_ts_huaxing_fw.bin backup/
```

**Diagnostics first.** This image has no iOS and no kernel. The shim shows
its UFS probe on a red screen, only reads storage, and resets to fastboot after
about 3.5 minutes. On the one surya tried, Android came up instead of fastboot:

```sh
python3 tools/build-surya-boot.py --boot-img backup/boot.img -o shim/out/surya-diag.img
fastboot boot shim/out/surya-diag.img        # boot, never flash
```

**1–2. Kernel and iOS root.** As in the README.

**3. Boot image.** Use README's `mkpayload.py` command line and `d22ap.adt`:

```sh
python3 tools/mkadt.py shim/out/surya.adt --highmem --board surya \
    --touch-fw backup/novatek_ts_huaxing_fw.bin
python3 tools/mkpayload.py xnu/out/kernel.development.sweet shim/out/surya.adt shim/out/payload.bin --cmdline '...'
python3 tools/build-surya-boot.py --boot-img backup/boot.img --payload shim/out/payload.bin
```

**4. Flash.** `fastboot flash userdata` **erases all Android data**.

In the kernel log, touch lines start with `SURYA TOUCH:`; `ready` means the
firmware is running.

## Kernel test without erasing Android

With `rd=ufsroot0 ufsrw=0 rootrw=0 sweetlog=0 suryatouchdelay=5` the kernel
refuses every UFS write. Mounting Android's `userdata` fails and is retried
every 5 s, which leaves time for the touch driver to report on the screen.

## Driver test

```sh
python3 tools/test-surya-touch.py --cc "zig cc" [--fw backup/novatek_ts_huaxing_fw.bin]
```

It checks firmware download, CRC setup, chip detection, touch reports, lost
interrupts, firmware crashes, a dead bus and malformed images against a model
written from the vendor driver. It cannot show that the real chip agrees.

## Credits

[textzytext/ios-surya](https://github.com/textzytext/ios-surya) for the
macos-15 CI fix and device notes; LineageOS' `android_kernel_xiaomi_surya` for
the Novatek protocol and pin data.
