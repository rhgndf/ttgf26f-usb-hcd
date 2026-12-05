#!/bin/sh
# Build a busybox initramfs with the driver modules, usbtest, testusb,
# replug and (optionally) the cosim binary.  Usage:
#   mkinitramfs.sh KDIR OUT.cpio.gz [COSIM_STATIC_BINARY] [GUEST_SCRIPT]
set -e
KDIR=$1; OUT=$2; COSIM=$3; SCRIPT=${4:-$(dirname "$0")/guest-test.sh}
HERE=$(cd "$(dirname "$0")" && pwd)
MODS=$HERE/..
ROOT=$(mktemp -d)
trap 'rm -rf "$ROOT"' EXIT
mkdir -p "$ROOT"/bin "$ROOT"/proc "$ROOT"/sys "$ROOT"/dev "$ROOT"/mods "$ROOT"/tmp
cp "$(command -v busybox)" "$ROOT"/bin/busybox
cp "$MODS"/spi-uctl.ko "$MODS"/ttusb-hcd.ko "$ROOT"/mods/
cp "$KDIR"/drivers/usb/misc/usbtest.ko "$ROOT"/mods/
SRC=$KDIR; [ -d "$KDIR"/source ] && SRC=$KDIR/source	# O= build dir
gcc -static -O2 -o "$ROOT"/bin/testusb "$SRC"/tools/usb/testusb.c -lpthread
gcc -static -O2 -o "$ROOT"/bin/replug "$HERE"/replug.c
[ -n "$COSIM" ] && cp "$COSIM" "$ROOT"/bin/cosim
cp "$SCRIPT" "$ROOT"/test.sh
chmod +x "$ROOT"/test.sh
cat > "$ROOT"/init <<'EOI'
#!/bin/busybox sh
/bin/busybox --install -s /bin
mount -t proc proc /proc
mount -t sysfs sys /sys
mount -t devtmpfs dev /dev 2>/dev/null
mount -t debugfs none /sys/kernel/debug
/test.sh
echo "guest: test script exited with $?"
reboot -f
EOI
chmod +x "$ROOT"/init
(cd "$ROOT" && find . | cpio -o -H newc --quiet | gzip -1) > "$OUT"
echo "wrote $OUT"
