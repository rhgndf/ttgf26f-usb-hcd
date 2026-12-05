// SPDX-License-Identifier: GPL-2.0
/*
 * replug: ask the cosim Gadget Zero to disconnect for a while (vendor
 * request 0x5d, wValue = milliseconds of simulated time), to test the
 * HCD's connect/disconnect handling.
 *
 *   replug /dev/bus/usb/BBB/DDD [ms]
 */
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <linux/usbdevice_fs.h>

int main(int argc, char **argv)
{
	struct usbdevfs_ctrltransfer ct = {
		.bRequestType	= 0x40,		/* vendor, device, OUT */
		.bRequest	= 0x5d,
		.wValue		= argc > 2 ? atoi(argv[2]) : 50,
		.timeout	= 5000,
	};
	int fd;

	if (argc < 2) {
		fprintf(stderr, "usage: %s /dev/bus/usb/BBB/DDD [ms]\n", argv[0]);
		return 2;
	}
	fd = open(argv[1], O_RDWR);
	if (fd < 0 || ioctl(fd, USBDEVFS_CONTROL, &ct) < 0) {
		perror(argv[1]);
		return 1;
	}
	close(fd);
	return 0;
}
