#!/bin/sh
# Guest side of the QEMU test.  Loads the SPI bridge, starts the chip model
# (in the guest, or a relay to a model running natively on the QEMU host),
# loads the HCD, waits for the simulated Gadget Zero to enumerate and runs
# usbtest cases through testusb.  Options come from the kernel command line:
#   cosim=guest|relay  tests="1 2 ..."  count=N  size=N  cosimargs=...
arg() { tr ' ' '\n' < /proc/cmdline | sed -n "s/^$1=//p" | tr ',' ' '; }
MODE=$(arg cosim); MODE=${MODE:-guest}
TESTS=$(arg tests); TESTS=${TESTS:-"0 1 2 3 4 9 10 13 14 21 29"}
COUNT=$(arg count); COUNT=${COUNT:-10}
SIZE=$(arg size); SIZE=${SIZE:-512}

insmod /mods/spi-uctl.ko || exit 1
if [ "$MODE" = relay ]; then
	cosim --relay --uctl /dev/spi-uctl --stream /dev/ttyS1 &
else
	cosim --uctl /dev/spi-uctl $(arg cosimargs) &
fi
insmod /mods/usbtest.ko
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
lsusb
ls /sys/bus/usb/drivers/usbtest/ | grep -q 1-1 || { echo "guest: usbtest did not bind"; exit 1; }

pass=0; fail=0
for t in $TESTS; do
	start=$(cut -d' ' -f1 /proc/uptime)
	if testusb -a -t "$t" -c "$COUNT" -s "$SIZE" > /tmp/out 2>&1; then
		r=PASS; pass=$((pass + 1))
	else
		r=FAIL; fail=$((fail + 1))
	fi
	end=$(cut -d' ' -f1 /proc/uptime)
	echo "guest: test $t: $r ($start..$end s) $(tail -1 /tmp/out)"
done
echo "guest: usbtest summary: $pass passed, $fail failed (count=$COUNT size=$SIZE)"
dmesg | grep -iE "ttusb|usb 1-1|usbtest" | tail -20
[ $fail -eq 0 ]
