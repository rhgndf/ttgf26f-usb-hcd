#!/bin/sh
# Guest side of the QEMU test.  Loads the SPI bridge, starts the chip model
# (in the guest, or a relay to a model running natively on the QEMU host),
# loads the HCD, waits for the simulated Gadget Zero to enumerate and runs
# usbtest cases through testusb.  Then it has the device disconnect and
# reconnect, and unloads the HCD in the middle of a transfer and loads it
# again, checking each time that the device comes back and works.
# Options come from the kernel command line (the last occurrence wins):
#   cosim=guest|relay  tests=1,2,...  count=N  size=N  vary=N
#   pattern=0|1 (bulk data: zeros or usbtest's i % 63, checked on reads)
#   irq=0 (run the HCD polled)
#   replug=0, reload=0 (skip the disconnect / HCD reload steps)
#   cosimargs=... (extra model options in guest mode)
arg() { tr ' ' '\n' < /proc/cmdline | sed -n "s/^$1=//p" | tail -1 | tr ',' ' '; }
MODE=$(arg cosim); MODE=${MODE:-guest}
TESTS=$(arg tests); TESTS=${TESTS:-"0 1 2 3 4 9 10 13 14 21 29"}
COUNT=$(arg count); COUNT=${COUNT:-10}
SIZE=$(arg size); SIZE=${SIZE:-512}
# vary < size (control tests), multiple of 64 (the source sends 64-byte packets)
VARY=$(arg vary); VARY=${VARY:-64}
PATTERN=$(arg pattern); PATTERN=${PATTERN:-1}
IRQ=$(arg irq); IRQ=${IRQ:-1}
RELOAD=$(arg reload); RELOAD=${RELOAD:-1}
REPLUG=$(arg replug); REPLUG=${REPLUG:-1}
DEV=/sys/bus/usb/devices/1-1
pass=0; fail=0; skip=0

wait_enum() {	# until usbtest is bound to the device (or 300 s)
	i=0
	while [ ! -e /sys/bus/usb/drivers/usbtest/1-1:1.0 ] && [ $i -lt 300 ]; do
		sleep 1; i=$((i + 1))
	done
	if [ ! -e /sys/bus/usb/drivers/usbtest/1-1:1.0 ]; then
		echo "guest: ENUMERATION FAILED"; dmesg | tail -40; exit 1
	fi
	echo "guest: enumerated after ${i}s: $(cat $DEV/idVendor):$(cat $DEV/idProduct)" \
	     "'$(cat $DEV/manufacturer)' '$(cat $DEV/product)'" \
	     "serial '$(cat $DEV/serial)' speed $(cat $DEV/speed)" \
	     "address $(cat $DEV/devnum)"
}

ran() { dmesg | grep -c "usbtest .*: TEST $1: "; }

run_test() {	# test count
	start=$(cut -d' ' -f1 /proc/uptime)
	before=$(ran "$1")
	# testusb exits 0 even if a test fails; failures print "--> errno"
	testusb -a -t "$1" -c "$2" -s "$SIZE" -v "$VARY" > /tmp/out 2>&1
	if [ $? -ne 0 ] || grep -q -- "-->" /tmp/out; then
		r=FAIL; fail=$((fail + 1))
	elif [ "$(ran "$1")" = "$before" ]; then
		# usbtest returns success without logging "TEST n:" when the
		# device or the options don't apply (iso, pattern != 0 for 27/28)
		r=SKIP; skip=$((skip + 1))
	else
		r=PASS; pass=$((pass + 1))
	fi
	end=$(cut -d' ' -f1 /proc/uptime)
	echo "guest: test $1: $r ($start..$end s) $(tail -1 /tmp/out)"
}

insmod /mods/spi-uctl.ko use_irq=$IRQ || exit 1
if [ "$MODE" = relay ]; then
	cosim --relay --uctl /dev/spi-uctl --stream /dev/ttyS1 --baud 115200 &
else
	cosim --uctl /dev/spi-uctl --pattern "$PATTERN" $(arg cosimargs) &
fi
insmod /mods/usbtest.ko pattern="$PATTERN"
insmod /mods/ttusb-hcd.ko || exit 1
echo "guest: waiting for the device to enumerate"
wait_enum

for t in $TESTS; do
	run_test "$t" "$COUNT"
done

if [ "$REPLUG" != 0 ]; then
	echo "guest: device disconnects for 50 ms"
	old=$(cat $DEV/devnum)
	if replug "$(printf /dev/bus/usb/%03d/%03d "$(cat $DEV/busnum)" "$old")" 50; then
		# gone, or already back with a new address
		i=0
		while [ "$(cat $DEV/devnum 2>/dev/null)" = "$old" ] && [ $i -lt 60 ]; do
			sleep 1; i=$((i + 1))
		done
		wait_enum
		run_test 9 "$COUNT"
		run_test 2 "$COUNT"
	else
		echo "guest: replug request FAILED"; fail=$((fail + 1))
	fi
fi

if [ "$RELOAD" != 0 ]; then
	echo "guest: unloading the HCD during a bulk read"
	testusb -a -t 2 -c 100000 -s "$SIZE" > /tmp/bg 2>&1 &
	bg=$!
	sleep 2
	if rmmod ttusb-hcd; then
		wait $bg
		echo "guest: unloaded; interrupted test: $(tail -1 /tmp/bg)"
		insmod /mods/ttusb-hcd.ko || exit 1
		wait_enum
		run_test 9 "$COUNT"
		run_test 1 "$COUNT"
	else
		echo "guest: rmmod FAILED"; fail=$((fail + 1))
	fi
fi

# lockdep, sleeping-in-atomic and other kernel warnings fail the run
if dmesg | grep -qE "WARNING:|BUG:|possible .*locking|circular locking|Call Trace"; then
	echo "guest: KERNEL WARNINGS:"; dmesg | grep -B2 -A20 -E "WARNING:|BUG:"
	fail=$((fail + 1))
fi
echo "guest: usbtest summary: $pass passed, $fail failed, $skip not applicable" \
     "(count=$COUNT size=$SIZE vary=$VARY pattern=$PATTERN irq=$IRQ)"
dmesg | grep -iE "ttusb|usb 1-1|usbtest" | tail -20
[ $fail -eq 0 ]
