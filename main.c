// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) 2024 Kontron Europe GmbH
 *
 * Author: Heiko Thiery <heiko.thiery@kontron.com>
 * Created: May 18, 2024
 */

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include "bsl.h"
#include "common.h"
#include "script.h"

#ifndef VERSION
  #define VERSION "unrel"
#endif

#define MIN(a, b) ((a) < (b) ? (a) : (b))

#define DEFAULT_I2C_ADDR 0x48
char *o_i2c_device = NULL;
uint8_t o_i2c_address = DEFAULT_I2C_ADDR;

#define DEFAULT_BAUDRATE 9600
char *o_serial_device = NULL;
uint32_t o_serial_baudrate = DEFAULT_BAUDRATE;

bool o_info = false;
bool o_erase = false;
bool o_no_script = false;
bool o_no_connect = false;
bool o_program = false;
bool o_crc = false;
uint32_t o_length = 0;
bool o_do_start = false;
bool o_no_verify = false;
uint32_t o_chunk = 0;
char *o_fw_file = NULL;

int verbosity = 0;

static struct termios old_tio;

static void error(const char* fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	printf(": %s\n", strerror(errno));
}


static int load_fw_image(const char *filename, uint8_t **_buf, size_t *_len, size_t len_pad)
{
	int fd;
	int rc = 0;
	ssize_t ret;
	off_t len, ret2;
	uint8_t *buf;

	assert(_buf);
	assert(_len);

	DEBUG(0, "opening %s\n", filename);
	if ((fd = open(filename, O_RDONLY)) == -1)
	{
		error("open(%s) failed", filename);
		rc = errno;
		goto err;
	}

	/* determine file length */
	len = lseek(fd, 0, SEEK_END);
	assert(len != (off_t)-1);
	ret2 = lseek(fd, 0, SEEK_SET);
	assert(ret2 != (off_t)-1);

	DEBUG(0, "image_size=%ju\n", (intmax_t)len);

	if (len == 0) {
		printf("ERROR: empty file specified\n");
		rc = EIO;
		goto err_close;
	}

	/* pad len to 4k boundary */
	if (len_pad == 0) {
		len_pad = (len + 4095) & (~0xfff);
	}

	DEBUG(0, "image_size_padded=%zu\n", len_pad);

	buf = malloc(len_pad);
	assert(buf);
	memset(buf, 0xff, len_pad);

	ret = read(fd, buf, len);
	if (ret == -1) {
		error("read(%s) failed", filename);
		free(buf);
		rc = errno;
		goto err_close;
	}

	if (ret != len) {
		printf("ERROR: truncated read\n");
		free(buf);
		rc = EIO;
		goto err_close;
	}

	*_len = len_pad;
	*_buf = buf;

err_close:
	close(fd);
err:

	return rc;
}

static void usage(char* self)
{
    printf(
"Usage: %s [options] <CMD>\n"
"\n"
"  Flash and verify firmware binary to a TI MSPM0L microcontroller.\n"
"\n"
"  Options:\n"
"  -a, --address ADDR      Using given I2C_ADDRESS for communication\n"
"                          (default 0x48)\n"
"\n"
"  -b, --baud RATE         Using given baudrate for communication\n"
"                          (default 9600)\n"
"\n"
"  -I, --i2c  DEVICE       Using given I2C DEVICE for communication.\n"
"\n"
"  -S, --serial  DEVICE    Using given serial DEVICE for communication.\n"
"\n"
"  -n, --no-script         Do not execute init/exit script.\n"
"\n"
"  -N  --no-connect        Do not send connect command to BSL.\n"
"\n"
"  -l, --length            Length of CRC to calculate.\n"
"\n"
"  -f, --flash-address ADDR\n"
"                          Flash address to erase/program/verify at\n"
"                          (default 0x0).\n"
"\n"
"      --no-verify         Skip the CRC verification after programming.\n"
"\n"
"  -c, --chunk BYTES       Program data packet payload size, multiple of 8,\n"
"                          8..4096 (default: derived from the BSL buffer\n"
"                          size reported by the device).\n"
"\n"
"  -s, --do-start          Start the application after programming.\n"
"\n"
"  -v, --verbose           Increase verbosity, can be set multiple times.\n"
"\n"
"  -V, --version           Display program version and exit.\n"
"\n"
"  -h, --help              Display this help and exit.\n"
"\n"
"  CMD:\n"
"    prog <fw-bin-file>   Program the firmware data.\n"
"    info                 Display the device info.\n"
"    erase                Erase the full flash.\n"
"    crc [<fw-bin-file>]  Calculate the CRC or read from device.\n"
"\n",
        self);
}

/* Map a numeric baudrate to the termios speed constant. */
static speed_t uart_speed_const(uint32_t baudrate)
{
	switch (baudrate) {
		case 4800: return B4800;
		case 9600: return B9600;
		case 19200: return B19200;
		case 38400: return B38400;
		case 57600: return B57600;
		case 115200: return B115200;
		case 1000000: return B1000000;
		case 2000000: return B2000000;
		case 3000000: return B3000000;
		default: return 0;
	}
}

int uart_set_baudrate(int fd, int baudrate)
{
	struct termios tio;
	speed_t speed = uart_speed_const(baudrate);

	if (speed == 0) {
		printf("ERROR: unsupported baudrate %u\n", baudrate);
		return -1;
	}

	memset(&tio, 0, sizeof(tio));
	cfmakeraw(&tio);

	/* 8n1, baud, local connection, enable rx, no flow control */
	tio.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
	tio.c_cflag |= CS8 | CLOCAL | CREAD;

	/* The BSL protocol is binary and the ACK byte is 0x00. A line break or
	 * a framing error would otherwise be sent as a 0x00 and be mistaken for
	 * an ACK, so we are dropping these bytes...
	*/
	tio.c_iflag |= IGNBRK | IGNPAR;
	tio.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK | PARMRK);

	tio.c_cc[VMIN] = 0;
	tio.c_cc[VTIME] = 0;

	cfsetspeed(&tio, speed);

	if (tcsetattr(fd, TCSANOW, &tio) == -1) {
		printf("ERROR: tcsetattr %s: %s\n", o_serial_device, strerror(errno));
		return -1;
	}

	tcflush(fd, TCIOFLUSH);

	return 0;
}

int cmd_erase(struct bsl_intf *intf)
{
	if (bsl_unlock_bootloader(intf) != 0) {
		printf("ERROR: unlock device\n");
		return -1;
	}

	if (bsl_mass_erase(intf) != 0) {
		printf("ERROR: mass erase device\n");
		return -1;
	}

	return 0;
}

int cmd_info(struct bsl_intf *intf)
{
	struct bsl_device_info info;

	if (bsl_get_device_info(intf, &info) != 0) {
		printf("ERROR: Get Device info\n");
		return -1;
	}

	printf("CMD interpreter version:    0x%04x\n", info.version);
	printf("Build ID:                   0x%04x\n", info.build_id);
	printf("Application Version::       0x%08x\n", info.app_version);
	printf("Plug-in interface Version:  0x%04x\n", info.interface_version);
	printf("BSL max buffer size:        0x%04x\n", info.bsl_max_buffer_size);
	printf("BSL buffer start address:   0x%08x\n", info.bsl_buffer_start);
	printf("BCR configuration ID:       0x%08x\n", info.bcr_config_id);
	printf("BSL configuration ID:       0x%08x\n", info.bsl_config_id);

	return 0;
}

static int verify_image(struct bsl_intf *intf, uint32_t address,
		uint8_t *buf, size_t len)
{
	size_t offset = 0;

	assert((len % 1024) == 0);

	while (offset < len) {
		uint32_t chunk = len - offset;
		uint32_t crc_file, crc_bsl;

		if (chunk > BSL_VERIFY_MAX_LEN) {
			chunk = BSL_VERIFY_MAX_LEN;
		}

		if (bsl_verification(intf, address + offset, chunk, &crc_bsl) != 0) {
			printf("ERROR: bsl_verification @0x%08x\n",
					(unsigned)(address + offset));
			return 1;
		}

		crc_file = crc32(buf + offset, chunk);
		DEBUG(0, "VERIFY 0x%08x+0x%x: file 0x%08x device 0x%08x\n",
				(unsigned)(address + offset), chunk, crc_file, crc_bsl);

		if (crc_file != crc_bsl) {
			printf(" FAIL @0x%08x (file 0x%08x, device 0x%08x)\n",
					(unsigned)(address + offset), crc_file, crc_bsl);
			return 1;
		}

		printf(".");
		fflush(stdout);
		offset += chunk;
	}

	return 0;
}

static uint32_t program_chunk_size(uint32_t bsl_max_buffer_size)
{
	uint32_t chunk;

	if (bsl_max_buffer_size <= BSL_PROGRAM_DATA_OVERHEAD + 8)
		return BSL_PROGRAM_DATA_MIN_LEN;

	chunk = (bsl_max_buffer_size - BSL_PROGRAM_DATA_OVERHEAD) & ~7u;

	if (chunk > BSL_PROGRAM_DATA_MAX_LEN)
		chunk = BSL_PROGRAM_DATA_MAX_LEN;
	else if (chunk < BSL_PROGRAM_DATA_MIN_LEN)
		chunk = BSL_PROGRAM_DATA_MIN_LEN;

	return chunk;
}

int cmd_prog(struct bsl_intf *intf, char *filename)
{
	int rc = 0;
	size_t write_len;
	uint8_t *p;
	uint8_t *fw_buf = NULL;
        size_t total_len = 0;
	size_t len;
	uint32_t address;
	uint32_t chunk;

	if (load_fw_image(filename, &fw_buf, &total_len, 0) != 0) {
		return -1;
	}

	chunk = o_chunk;
	if (chunk == 0) {
		struct bsl_device_info info;

		if (bsl_get_device_info(intf, &info) != 0) {
			printf("ERROR: Get Device info\n");
			rc = 1;
			goto out_free;
		}
		chunk = program_chunk_size(info.bsl_max_buffer_size);
		DEBUG(0, "BSL max buffer size 0x%04x ... chunk %u\n",
				info.bsl_max_buffer_size, chunk);
	}

	printf("UNLOCK .. ");
	if (bsl_unlock_bootloader(intf) != 0) {
		printf("ERROR: unlock device\n");
		rc = 1;
		goto out_free;
	}
	printf("OK\n");

	printf("ERASE .. ");
	if (bsl_flash_range_erase(intf) != 0) {
		printf("ERROR: flash range erase device\n");
		rc = 1;
		goto out_free;
	}
	printf("OK\n");

	p = fw_buf;
	address = intf->flash_address;
	len = total_len;
	printf("FLASH %u byte chunks ..", chunk);
	fflush(stdout);
	while (len > 0) {
		write_len = MIN(len, chunk);

		if (bsl_program_data(intf, address, p, write_len) != 0) {
			printf("ERROR: program data\n");
			rc = 1;
			goto out_free;
		}

		usleep(100);
		printf(".");
		fflush(stdout);

		p = p+write_len;
		len -= write_len;
		address += write_len;
	}
	printf(" OK\n");


	if (o_no_verify) {
		goto out_free;
	}

	printf("VERIFY...");
	fflush(stdout);
	if (verify_image(intf, intf->flash_address, fw_buf, total_len) != 0) {
		rc = 1;
		goto out_free;
	}

	printf("OK\n");

out_free:
	free(fw_buf);

	return rc;
}

int cmd_crc(struct bsl_intf *intf, char *filename, uint32_t length)
{
	int rc = 0;
	uint32_t crc;

	if (filename != NULL) {
		uint8_t *fw_buf = NULL;
		size_t total_len = 0;
		DEBUG(0, "Load: %s, len=%x\n", filename, length);

		if (load_fw_image(filename, &fw_buf, &total_len, length) != 0) {
			return -1;
		}

		crc = crc32(fw_buf, total_len);

		printf("0x%08x 0x%zx\n", crc, total_len);
	} else {
		if (length == 0) {
			printf("ERROR: length need to be specified\n");
			goto out;
		} else {

			if (length % 1024 != 0) {
				printf("ERROR: length must be multiples of 1024\n");
				goto out;
			}
			if (length > BSL_VERIFY_MAX_LEN) {
				printf("ERROR: BSL verification is limited to 64 KB\n");
				goto out;
			}
		}

		if (bsl_unlock_bootloader(intf) != 0) {
			printf("ERROR: unlock device\n");
			goto out;
		}

		if (bsl_verification(intf, intf->flash_address, length, &crc) != 0) {
			printf("ERROR: bsl_verification\n");
			goto out;
		}

		printf("0x%08x 0x%x\n", crc, length);
	}
out:
	return rc;
}

static void version()
{
	printf("%s\n", VERSION);
}

static struct option bsl_options[] = {
	{ "address",    required_argument,  NULL,   'a'},
	{ "baud",       required_argument,  NULL,   'b'},
	{ "uart",       required_argument,  NULL,   'S'},
	{ "i2c",        required_argument,  NULL,   'I'},
	{ "length",     required_argument,  NULL,   'l'},
	{ "do-start",   no_argument,        NULL,   's'},
	{ "no-script",  no_argument,        NULL,   'n'},
	{ "no-connect", no_argument,        NULL,   'N'},
	{ "version",    no_argument,        NULL,   'V'},
	{ "verbose",    no_argument,        NULL,   'v'},
	{ "help",       no_argument,        NULL,   'h'},
        { "flash-address", required_argument, NULL,  'f'},
	{ "no-verify",  no_argument,        NULL,   'y'},
	{ "chunk",      required_argument,  NULL,   'c'},
	{ 0, 0, 0, 0 }
};

int main(int argc, char **argv)
{
	int rc = 1;
	int opt;
	char **endptr = NULL;
	bool device_connection = true;

	struct bsl_intf intf = {0};

	while ((opt = getopt_long(argc, argv, "a:b:c:I:l:S:f:hnNsvVy",
			bsl_options, NULL))!= -1) {
		switch (opt) {
			case 'a':
				intf.i2c_address = strtol(optarg, endptr, 0);
				break;
			case 'b':
				o_serial_baudrate = strtol(optarg, endptr, 0);
				break;
			case 'I':
				o_i2c_device = optarg;
				break;
			case 'S':
				o_serial_device = optarg;
				break;
			case 'l':
				o_length = strtol(optarg, endptr, 0);
				break;
			case 'h':
				usage(argv[0]);
				exit(0);
				break;
			case 'n':
				o_no_script = true;
				break;
			case 'N':
				o_no_connect = true;
				break;
			case 's':
				o_do_start = true;
				break;
			case 'f':
				intf.flash_address = strtol(optarg, endptr, 0);
				break;
			case 'c':
				o_chunk = strtol(optarg, endptr, 0);
				if (o_chunk < 8 || o_chunk > BSL_PROGRAM_DATA_MAX_LEN
						|| (o_chunk % 8) != 0) {
					printf("ERROR: chunk must be a multiple of 8 in 8..%d\n",
							BSL_PROGRAM_DATA_MAX_LEN);
					exit(1);
				}
				break;
			case 0:
				break;
			case 'V':
				version();
				exit(0);
				break;
			case 'v':
				verbosity++;
				break;
			case 'y':
				o_no_verify = true;
				break;
			default:
				usage(argv[0]);
				exit(EXIT_FAILURE);
        }
    }

	if ((argc-optind) < 1) {
		usage(argv[0]);
		printf("ERROR: CMD is missing\n");
		exit(1);
	}

	if (!strcmp(argv[optind], "info")) {
		o_info = true;
	} else if (!strcmp(argv[optind], "erase")) {
		o_erase = true;
	} else if (!strncmp(argv[optind], "prog", 4)) {
		o_program = true;
		if ((argc - optind) < 2) {
			usage(argv[0]);
			printf("ERROR: fw-bin-file is missing\n");
			exit(1);
		}
		o_fw_file = argv[optind+1];
	} else if (!strcmp(argv[optind], "crc")) {
		o_crc = true;
		if ((argc - optind) >= 2) {
			o_fw_file = argv[optind+1];
			device_connection = false;
			o_no_script = true;
		}
	} else {
		usage(argv[0]);
		printf("ERROR: unsupported CMD %s\n", argv[optind]);
		exit(1);
	}

	if (device_connection) {
		if (o_i2c_device == NULL && o_serial_device == NULL) {
			printf("ERROR: either I2C or SERIAL interface required\n");
			exit(1);
		}

		if (o_i2c_device != NULL && strlen(o_i2c_device)) {
			if ((intf.fd = open(o_i2c_device, O_RDWR)) < 0) {
				printf("ERROR: cannot open device %s\n", o_i2c_device);
				return -1;
			}
			intf.type = INTERFACE_TYPE_I2C;
			intf.i2c_address = o_i2c_address;
		} else if (o_serial_device != NULL && strlen(o_serial_device)) {

			if ((intf.fd = open(o_serial_device, O_RDWR | O_NONBLOCK | O_NOCTTY)) < 0) {
				printf("ERROR: cannot open device %s\n", o_serial_device);
				return -1;
			}

			intf.type = INTERFACE_TYPE_UART;
			intf.baudrate = o_serial_baudrate;

			if (uart_speed_const(intf.baudrate) == 0) {
				printf("ERROR: invalid baudrate %u\n", intf.baudrate);
				rc = EINVAL;
				goto out_close;
			}

			rc = tcgetattr(intf.fd, &old_tio);
			assert(rc != -1);

			/* the BSL always starts at 9600 baud */
			if (uart_set_baudrate(intf.fd, DEFAULT_BAUDRATE) != 0) {
				rc = EIO;
				goto out_close;
			}
		}

		if (!o_no_script) {
			rc = script_init();
			if (rc) {
				printf("ERROR: script init\n");
				goto out_close;
			}
			// Give BSL time to come up and flush the UART...
			usleep(50 * 1000);
			if (intf.type == INTERFACE_TYPE_UART) {
				tcflush(intf.fd, TCIOFLUSH);
			}
		}

		if (!o_no_connect) {
			if (bsl_connect(&intf) != 0) {
				printf("ERROR: connect\n");
				goto out_close;
			}
		}
	}



	if (intf.type == INTERFACE_TYPE_UART && intf.baudrate != DEFAULT_BAUDRATE) {
		int baud;

		DEBUG(0, "change baudrate to %d\n", intf.baudrate);

		/* get baudrate */
		switch (intf.baudrate) {
			case 19200: baud = BSL_UART_B19200; break;
			case 38400: baud = BSL_UART_B38400; break;
			case 57600: baud = BSL_UART_B57600; break;
			case 115200: baud = BSL_UART_B115200; break;
			case 1000000: baud = BSL_UART_B1000000; break;
			case 2000000: baud = BSL_UART_B2000000; break;
			case 3000000: baud = BSL_UART_B3000000; break;
			default:
				printf("ERROR: invalid baudrate\n");
				rc = EINVAL;
				goto out_close;
		}
		if (bsl_change_baudrate(&intf, baud) != 0) {
			printf("ERROR: bsl_change_baudrate\n");
			goto out_close;
		}

		// give it some time time reconfigure before first byte at new rate arrives...
		usleep(20 * 1000);
		if (uart_set_baudrate(intf.fd, intf.baudrate) != 0) {
			rc = EIO;
			goto out_close;
		}

		if (bsl_connect(&intf) != 0) {
			printf("ERROR: no response from BSL at %u baud\n", intf.baudrate);
			goto out_close;
		}
	}

	if (o_erase) {
		rc = cmd_erase(&intf);
	} else if (o_info) {
		rc = cmd_info(&intf);
	} else if (o_program) {
		rc = cmd_prog(&intf, o_fw_file);
	} else if (o_crc) {
		rc = cmd_crc(&intf, o_fw_file, o_length);
	}

	if (o_do_start) {
		bsl_start_application(&intf);
	};


	if (device_connection) {
		if (!o_no_script) {
			script_exit();
		}
	}

out_close:

	if (intf.type == INTERFACE_TYPE_UART) {
		tcsetattr(intf.fd, TCSANOW, &old_tio);
	}
	close(intf.fd);

	return rc;
}
