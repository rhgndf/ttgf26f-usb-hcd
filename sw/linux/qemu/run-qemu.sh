#!/bin/sh
# Boot a QEMU x86_64 guest that runs the ttusb-hcd driver against the
# Verilator model of the chip (sw/cosim) and runs usbtest through testusb.
#
#   KDIR=/path/to/built/linux ./run-qemu.sh [guest|relay] [kernel args...]
#
# guest: the chip model runs inside the guest, serving /dev/spi-uctl.
# relay: the chip model runs natively on this host; inside the guest the
#        cosim binary only relays SPI frames over a second serial port
#        (much faster without KVM).
# Kernel args are passed to the guest script, e.g. tests=1,2,9 count=20
# size=1024 pattern=0 irq=0, or ttusb_hcd.dyndbg=+p for driver debug
# messages (see guest-test.sh). Exits 0 if all guest tests passed; the
# console log is kept in $WORK/console.log.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
KDIR=${KDIR:?set KDIR to a built kernel tree (see README.md)}
COSIM_DIR=${COSIM_DIR:-$HERE/../../cosim}
MODE=${1:-relay}
[ $# -gt 0 ] && shift
WORK=${WORK:-$(mktemp -d)}
PATTERN=1		# the relay's model needs the guest's pattern= too
for a in "$@"; do case $a in pattern=*) PATTERN=${a#pattern=} ;; esac; done

make -s -C "$HERE/.." KDIR="$KDIR"
"$HERE/mkinitramfs.sh" "$KDIR" "$WORK/initramfs.cpio.gz" \
	"$COSIM_DIR/cosim-static" "$HERE/guest-test.sh" >/dev/null

QEMU="qemu-system-x86_64 -m 512 -smp 2 -nographic -no-reboot
	-kernel $KDIR/arch/x86/boot/bzImage -initrd $WORK/initramfs.cpio.gz"
APPEND="console=ttyS0 panic=-1 usbcore.autosuspend=-1 cosim=$MODE pattern=$PATTERN $*"

LOG=$WORK/console.log
if [ "$MODE" = relay ]; then
	SOCK=$WORK/cosim.sock
	"$COSIM_DIR/obj_dir/cosim" --stream "unix:$SOCK" --pattern "$PATTERN" \
		${COSIM_ARGS} \
		> "$WORK/cosim.log" 2>&1 &
	SIM=$!
	trap 'kill $SIM 2>/dev/null || :' EXIT	# the model exits with QEMU
	while [ ! -S "$SOCK" ]; do sleep 0.1; done
	$QEMU -chardev socket,id=sim,path="$SOCK" \
		-serial mon:stdio -serial chardev:sim -append "$APPEND" | tee "$LOG"
	echo "host: model log in $WORK/cosim.log"
else
	$QEMU -append "$APPEND" | tee "$LOG"
fi
grep -q "guest: test script exited with 0" "$LOG"
