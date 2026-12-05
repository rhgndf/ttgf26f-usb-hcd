#!/bin/sh
# Guest side of the QEMU test.  Loads the SPI bridge, starts the chip model
# (in the guest, or a relay to a model running natively on the QEMU host),
# loads the HCD, waits for the simulated Gadget Zero to enumerate and runs
# usbtest cases through testusb.  Options come from the kernel command line:
#   cosim=guest|relay  tests=1,2,...  count=N  size=N  vary=N
#   pattern=0|1 (bulk data: zeros or usbtest's i % 63, checked on reads)
#   irq=0 (run the HCD polled)  cosimargs=...
# (the last occurrence of an option wins)
arg() { tr ' ' '\n' < /proc/cmdline | sed -n "s/^$1=//p" | tail -1 | tr ',' ' '; }
MODE=$(arg cosim); MODE=${MODE:-guest}
TESTS=$(arg tests); TESTS=${TESTS:-"0 1 2 3 4 9 10 13 14 21 29"}
COUNT=$(arg count); COUNT=${COUNT:-10}
SIZE=$(arg size); SIZE=${SIZE:-512}
# vary < size (control tests), multiple of 64 (the source sends 64-byte packets)
VARY=$(arg vary); VARY=${VARY:-64}
PATTERN=$(arg pattern); PATTERN=${PATTERN:-1}
IRQ=$(arg irq); IRQ=${IRQ:-1}

insmod /mods/spi-uctl.ko use_irq=$IRQ || exit 1
if [ "$MODE" = relay ]; then
	cosim --relay --uctl /dev/spi-uctl --stream /dev/ttyS1 --baud 115200 &
else
	cosim --uctl /dev/spi-uctl --pattern "$PATTERN" $(arg cosimargs) &
fi
insmod /mods/usbtest.ko pattern="$PATTERN"
insmod /mods/ttusb-hcd.ko || exit 1

echo "guest: waiting for the device to enumerate"
i=0
while [ ! -e /sys/bus/usb/devices/1-1/idVendor ] && [ $i -lt 300 ]; do
	sleep 1; i=$((i + 1))
done
if [ ! -e /sys/bus/usb/devices/1-1/idVendor ]; then
	echo "guest: ENUMERATION FAILED"; dmesg | tail -40; exit 1
fi
d=/sys/bus/usb/devices/1-1
echo "guest: enumerated after ${i}s: $(cat $d/idVendor):$(cat $d/idProduct)" \
     "'$(cat $d/manufacturer 2>/dev/null)' '$(cat $d/product 2>/dev/null)'" \
     "serial '$(cat $d/serial 2>/dev/null)' speed $(cat $d/speed)"
command -v lsusb >/dev/null && lsusb
ls /sys/bus/usb/drivers/usbtest/ | grep -q 1-1 || { echo "guest: usbtest did not bind"; exit 1; }

pass=0; fail=0
for t in $TESTS; do
	start=$(cut -d' ' -f1 /proc/uptime)
	# testusb exits 0 even if a test fails; failures print "--> errno"
	testusb -a -t "$t" -c "$COUNT" -s "$SIZE" -v "$VARY" > /tmp/out 2>&1
	if [ $? -eq 0 ] && ! grep -q -- "-->" /tmp/out; then
		r=PASS; pass=$((pass + 1))
	else
		r=FAIL; fail=$((fail + 1))
	fi
	end=$(cut -d' ' -f1 /proc/uptime)
	echo "guest: test $t: $r ($start..$end s) $(tail -1 /tmp/out)"
done
echo "guest: usbtest summary: $pass passed, $fail failed (count=$COUNT size=$SIZE vary=$VARY pattern=$PATTERN irq=$IRQ)"
dmesg | grep -iE "ttusb|usb 1-1|usbtest" | tail -20
[ $fail -eq 0 ]
