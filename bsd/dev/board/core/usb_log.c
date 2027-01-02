/*
 * The kernel's log over USB (boot-arg usb_log=1): a small USB device on the phone's DWC3 controller that answers the
 * host's vendor requests with the kernel's message buffer (msgbuf), as a lab cable can read it while the system runs.
 *
 * Ported from hakios-coral's drivers/coral_usb.h and drivers/coral_usb_service.h (Pixel 4, the same SM8150): the
 * controller's device half is reset and driven directly here, its event ring polled, and the cable's control endpoint
 * makes the device. The requests the host uses are the same: 1 = a status line (CORAL_USB_TEXT), 2 = the log from
 * an offset (CORAL_USB_LOG, wValue and wIndex are its low and high halves). The device also publishes a Microsoft
 * OS 2.0 descriptor set with the WINUSB compatible ID, so Windows binds WinUSB to it without a driver package.
 *
 * The loader gives the controller's DMA area (usb_log_pa=, one 16 KiB page it allocates) and, while the kernel runs,
 * leaves the cable alone (usb_log_requested in xnuloader): the controller is the kernel's for that run. The PHY and
 * the clock/power votes are the firmware's, as they were left by the loader's fastboot channel; the kernel only
 * checks that they are on (GCC's USB GDSC and clocks) and sets the controller's stream in the apps SMMU to bypass.
 *
 * The log read is coral's: the message buffer from its oldest byte (msg_bufx), a ring; a line being written as it is
 * read can be torn, which a log may be. Nothing here waits on the console or the loader, so all processors' lines
 * arrive as msgbuf holds them (msgbuf's own lock, libkern/os/log.c).
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/msgbuf.h>
#include <sys/systm.h>
#include <sys/board/drivers.h>

#include "kernel.h"
#include "board.h"
#include "log.h"
#define printf darwin_say

extern struct msgbuf *msgbufp;

/* the page the loader gives (loader: othercore.c usb_log_dma) */
#define USB_LOG_AREA            0x4000u
#define USB_LOG_EVENTS          0x0000u
#define USB_LOG_EVENT_BYTES     0x1000u
#define USB_LOG_TRB_OUT         0x1000u
#define USB_LOG_TRB_IN          0x1010u
#define USB_LOG_SETUP           0x1040u
#define USB_LOG_DATA            0x2000u
#define USB_LOG_DATA_BYTES      0x2000u
#define USB_LOG_MOST            4096u

/* DWC3 registers (offset from the controller's base, soc: usb { }), as in coral's usb header */
enum {
	DWC_GCTL        = 0xc110,
	DWC_EVENT_LOW   = 0xc400,
	DWC_EVENT_HIGH  = 0xc404,
	DWC_EVENT_SIZE  = 0xc408,
	DWC_EVENT_COUNT = 0xc40c,
	DWC_CONFIG      = 0xc700,
	DWC_CONTROL     = 0xc704,
	DWC_ENABLE      = 0xc708,
	DWC_STATUS      = 0xc70c,
	DWC_ENDPOINTS   = 0xc720,
	DWC_COMMAND     = 0xc800,
	DWC_BYTES       = 0xd000,
};
enum {
	DEP_CONFIG      = 1,
	DEP_RESOURCE    = 2,
	DEP_STALL       = 4,
	DEP_START       = 6,
	DEP_NEW         = 9,
	DEP_ACTIVE      = 1 << 10,
};
enum {
	TRB_SETUP       = 2 << 4,
	TRB_STATUS2     = 3 << 4,
	TRB_STATUS3     = 4 << 4,
	TRB_DATA        = 5 << 4,
};

/* the vendor requests (same numbers as coral's coral_usb.h) */
enum {
	USB_REQ_TEXT    = 1,    /* a short status line */
	USB_REQ_LOG     = 2,    /* the kernel log from the offset in wValue | wIndex << 16 */
};

/* the vendor request of the Microsoft OS 2.0 descriptor set, as named by the BOS descriptor's platform capability */
#define USB_MSOS_VENDOR_CODE    0x42u
#define USB_MSOS_DESCRIPTOR     7u

/* the apps SMMU and the controller's stream there (coral_usb.h) */
#define USB_LOG_STREAM          0x140u
#define USB_LOG_SMMU_SIZE       0x100000u

static vm_offset_t usb_log_regs, usb_log_smmu, usb_log_gcc, usb_log_wrapper;
static volatile uint8_t *usb_log_mem;
static uint32_t usb_log_phys;
static int usb_log_stop;

/* One register access: the hypervisor's imitation of the SMMU wants plain ldr/str (board/core/mmio.h). */
static inline uint32_t
mmio_ld(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}

static inline void
mmio_st(vm_offset_t address, uint32_t value)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (value), "r" (address) : "memory");
}

static uint32_t
misc_rd(vm_offset_t base, uint32_t off)
{
	uint32_t value = mmio_ld(base + off);

	__asm__ volatile ("dmb oshld" ::: "memory");
	return value;
}

static void
misc_wr(vm_offset_t base, uint32_t off, uint32_t value)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	mmio_st(base + off, value);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint32_t
dwc_rd(uint32_t off)
{
	return misc_rd(usb_log_regs, off);
}

static void
dwc_wr(uint32_t off, uint32_t value)
{
	misc_wr(usb_log_regs, off, value);
}

static uint32_t
smmu_rd(uint32_t off)
{
	return misc_rd(usb_log_smmu, off);
}

static void
smmu_wr(uint32_t off, uint32_t value)
{
	misc_wr(usb_log_smmu, off, value);
}

static void
usb_log_pause(unsigned us)
{
	delay(us != 0 ? (int)us : 1);
}

static uint64_t
usb_log_now_ns(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}

/*
 * The apps SMMU: give the controller's stream an unused context bank with translation off, as ABL's own banks are.
 * (coral_usb_stream, verbatim in what it reads and writes.)
 */
static unsigned
usb_log_stream_setup(void)
{
	uint32_t id0 = smmu_rd(0x20), id1 = smmu_rd(0x24), page = id1 >> 31 ? 0x10000 : 0x1000;
	uint32_t matches = id0 & 255, banks = id1 & 255, first = (1u << (((id1 >> 28) & 7) + 1)) * page;
	uint64_t used[2] = { 0 };
	unsigned entry = matches, bank = banks;

	if (!matches || matches > 128 || !banks || banks > 128 || first + banks * page > USB_LOG_SMMU_SIZE) {
		return 1;
	}
	for (unsigned i = 0; i < matches; i++) {
		uint32_t m = smmu_rd(0x800 + 4 * i), c = smmu_rd(0xc00 + 4 * i);

		if (!(m >> 31)) {
			if (entry == matches) entry = i;
			continue;
		}
		if (!((USB_LOG_STREAM ^ m) & ~(m >> 16) & 0x7fff)) {
			return 2;       /* somebody has it (the firmware's own entry?) */
		}
		if (!((c >> 16) & 3)) {
			used[(c & 255) / 64 % 2] |= 1ull << (c & 63);
		}
	}
	for (unsigned i = 0; i < banks && bank == banks; i++) {
		if (!(used[i / 64] >> (i & 63) & 1) && !(smmu_rd(first + i * page) & 1) && !smmu_rd(page + 4 * i)) {
			bank = i;
		}
	}
	if (entry == matches || bank == banks) {
		return 3;
	}
	smmu_wr(first + bank * page, 0xe0);
	smmu_wr(page + 0x800 + 4 * bank, 1);
	smmu_wr(page + 4 * bank, 0x1f000);
	smmu_wr(0xc00 + 4 * entry, bank);
	smmu_wr(0x800 + 4 * entry, 1u << 31 | USB_LOG_STREAM);
	return smmu_rd(0x800 + 4 * entry) == (1u << 31 | USB_LOG_STREAM) &&
	    (smmu_rd(0xc00 + 4 * entry) & 0x300ff) == bank ? 0 : 4;
}

/* ---- the device: control endpoint only (coral_usb.h, with the WINUSB identity added) ---------------------- */

struct usb_log_device {
	volatile uint8_t *mem;
	uint32_t physical, at;
	enum { USB_IS_SETUP, USB_IS_DATA, USB_WANTS_STATUS2, USB_WANTS_STATUS3, USB_IS_STATUS } state;
	bool configured, broken;
	unsigned requests, resets;
};

static struct usb_log_device usb_log_unit;

static bool
usb_command(struct usb_log_device *u, unsigned ep, uint32_t command, uint32_t a, uint32_t b)
{
	uint32_t r = DWC_COMMAND + 16 * ep;

	dwc_wr(r + 8, a);
	dwc_wr(r + 4, b);
	dwc_wr(r, 0);
	dwc_wr(r + 12, command | DEP_ACTIVE);
	for (unsigned i = 0; i < 1000; i++) {
		uint32_t v = dwc_rd(r + 12);

		if (!(v & DEP_ACTIVE)) {
			return !((v >> 12) & 15);
		}
		usb_log_pause(1);
	}
	u->broken = true;
	return false;
}

static void
usb_transfer(struct usb_log_device *u, unsigned ep, uint32_t buffer, uint32_t bytes, uint32_t kind)
{
	uint32_t trb = ep ? USB_LOG_TRB_IN : USB_LOG_TRB_OUT;
	volatile uint32_t *t = (volatile uint32_t *)(u->mem + trb);

	t[0] = u->physical + buffer;
	t[1] = 0;
	t[2] = bytes;
	t[3] = kind | 1u << 11 | 1u << 10 | 1u << 1 | 1;   /* Tell when done, last, ours to the hardware */
	__asm__ volatile ("dsb sy" ::: "memory");
	(void)usb_command(u, ep, DEP_START, 0, u->physical + trb);
}

static void
usb_await_setup(struct usb_log_device *u)
{
	u->state = USB_IS_SETUP;
	usb_transfer(u, 0, USB_LOG_SETUP, 8, TRB_SETUP);
}

static void
usb_refuse(struct usb_log_device *u)
{
	(void)usb_command(u, 0, DEP_STALL, 0, 0);
	usb_await_setup(u);
}

static const uint8_t usb_log_device_desc[18] = {
	18, 1, 0x10, 0x02,       /* bcdUSB 2.10 (BOS) */
	0xff, 0, 0,              /* vendor specific */
	64,                      /* bMaxPacketSize0 */
	0x09, 0x12,              /* idVendor 0x1209 (pid.codes test identity, as coral) */
	0x01, 0x00,              /* idProduct 0x0001 */
	0x00, 0x01,              /* bcdDevice 1.00 */
	1, 2, 3,                 /* iManufacturer, iProduct, iSerialNumber */
	1,                       /* bNumConfigurations */
};

static const uint8_t usb_log_config_desc[18] = {
	9, 2, 18, 0, 1, 1, 0, 0x80, 250,
	9, 4, 0, 0, 0, 0xff, 0, 0, 0,
};

/* BOS: one platform capability, Microsoft OS 2.0 (UUID D8DD60DF-4589-4CC7-9CD2-659D9E648A9F) */
static const uint8_t usb_log_bos_desc[] = {
	5, 0x0f, 33, 0, 1,
	28, 0x10, 0x05, 0,
	0xdf, 0x60, 0xdd, 0xd8, 0x89, 0x45, 0xc7, 0x4c, 0x9c, 0xd2, 0x65, 0x9d, 0x9e, 0x64, 0x8a, 0x9f,
	0x00, 0x00, 0x03, 0x06,  /* dwWindowsVersion 0x06030000 */
	30, 0,                   /* wMSOSDescriptorSetTotalLength */
	USB_MSOS_VENDOR_CODE, 0,
};

/* the set: header + a compatible ID "WINUSB", which lets Windows bind WinUSB without an INF */
static const uint8_t usb_log_msos_desc[] = {
	10, 0, 0, 0, 0x00, 0x00, 0x03, 0x06, 30, 0,
	20, 0, 3, 0,
	'W', 'I', 'N', 'U', 'S', 'B', 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0,
};

static unsigned
usb_log_string(unsigned which, volatile uint8_t *out)
{
	static const char *const text[] = { NULL, "HackiOS", "OnePlus 7T hotdogb log", "hotdogb-usb-log" };

	if (which == 0) {
		out[0] = 4;
		out[1] = 3;
		out[2] = 9;
		out[3] = 4;
		return 4;
	}
	if (which >= countof(text)) {
		return 0;
	}
	unsigned n = 2;

	for (const char *p = text[which]; *p; p++) {
		out[n++] = (uint8_t)*p;
		out[n++] = 0;
	}
	out[0] = (uint8_t)n;
	out[1] = 3;
	return n;
}

static unsigned
usb_log_text(char *out, unsigned room)
{
	struct msgbuf *m = msgbufp;
	char text[128];
	int length = snprintf(text, sizeof(text), "HackiOS hotdogb: usb log ready, kernel log %d bytes\n",
	    m != NULL ? m->msg_size : 0);

	if (length < 0) {
		return 0;
	}
	unsigned bytes = (unsigned)length < sizeof(text) ? (unsigned)length : (unsigned)sizeof(text) - 1;

	if (bytes > room) {
		bytes = room;
	}
	for (unsigned i = 0; i < bytes; i++) {
		out[i] = text[i];
	}
	return bytes;
}

/*
 * The kernel log from its oldest byte: msgbuf is a ring whose write pointer msg_bufx is the next byte to write, so
 * once it has wrapped its oldest byte is msg_bufx. (Read without the log lock: a line in flight may be torn.)
 */
static unsigned
usb_log_read(char *out, unsigned room, uint32_t from)
{
	struct msgbuf *m = msgbufp;
	unsigned n = 0;

	if (m == NULL || m->msg_bufc == NULL || m->msg_magic != MSG_MAGIC || m->msg_size <= 0) {
		return 0;
	}
	uint32_t size = (uint32_t)m->msg_size;
	uint32_t start = size != 0 ? (uint32_t)m->msg_bufx % size : 0;

	while (n < room && from < size) {
		char c = m->msg_bufc[(start + from++) % size];

		out[n++] = c != 0 ? c : ' ';
	}
	return n;
}

static void
usb_request(struct usb_log_device *u)
{
	uint8_t s[8];

	for (unsigned i = 0; i < 8; i++) {
		s[i] = u->mem[USB_LOG_SETUP + i];
	}
	unsigned type = s[0], what = s[1], value = s[2] | s[3] << 8u, index = s[4] | s[5] << 8u;
	unsigned length = s[6] | s[7] << 8u, n = 0;
	volatile uint8_t *d = u->mem + USB_LOG_DATA;
	bool in = type & 0x80, ok = true;

	u->requests++;
	if ((type & 0x7f) == 0x40) {
		unsigned room = length < USB_LOG_MOST ? length : USB_LOG_MOST;

		if (in && what == USB_REQ_TEXT) {
			n = usb_log_text((char *)(uintptr_t)d, room);
		} else if (in && what == USB_REQ_LOG) {
			n = usb_log_read((char *)(uintptr_t)d, room, (uint32_t)index << 16 | value);
		} else if (in && what == USB_MSOS_VENDOR_CODE && index == USB_MSOS_DESCRIPTOR) {
			n = sizeof(usb_log_msos_desc) < length ? sizeof(usb_log_msos_desc) : length;
			for (unsigned i = 0; i < n; i++) {
				d[i] = usb_log_msos_desc[i];
			}
		} else {
			ok = false;
		}
	} else if (type & 0x60) {
		ok = false;             /* no class or interface requests: the one interface is vendor specific */
	} else {
		switch (what) {
		case 0:         /* GET_STATUS */
			d[0] = d[1] = 0;
			n = 2;
			break;
		case 1: case 3: case 11:        /* CLEAR_FEATURE, SET_FEATURE, SET_INTERFACE */
			break;
		case 5:         /* SET_ADDRESS */
			dwc_wr(DWC_CONFIG, (dwc_rd(DWC_CONFIG) & ~(0x7fu << 3)) | (value & 0x7f) << 3);
			break;
		case 6:         /* GET_DESCRIPTOR */
			if ((value >> 8) == 1) {
				n = sizeof(usb_log_device_desc);
				for (unsigned i = 0; i < n; i++) d[i] = usb_log_device_desc[i];
			} else if ((value >> 8) == 2) {
				n = sizeof(usb_log_config_desc);
				for (unsigned i = 0; i < n; i++) d[i] = usb_log_config_desc[i];
			} else if ((value >> 8) == 3) {
				n = usb_log_string(value & 255, d);
				ok = n > 0;
			} else if ((value >> 8) == 0x0f) {
				n = sizeof(usb_log_bos_desc);
				for (unsigned i = 0; i < n; i++) d[i] = usb_log_bos_desc[i];
			} else {
				ok = false;
			}
			break;
		case 8:         /* GET_CONFIGURATION */
			d[0] = u->configured;
			n = 1;
			break;
		case 9:         /* SET_CONFIGURATION */
			u->configured = value == 1;
			break;
		case 10:        /* GET_INTERFACE */
			d[0] = 0;
			n = 1;
			break;
		default:
			ok = false;
			break;
		}
	}
	if (!ok || (length && !in)) {
		usb_refuse(u);
		return;
	}
	if (!length) {
		u->state = USB_WANTS_STATUS2;
		return;
	}
	if (n > length) {
		n = length;
	}
	/* a whole number of packets that is less than asked for would need an empty one after it */
	if (n && n < length && !(n % 64)) {
		n--;
	}
	u->state = USB_IS_DATA;
	usb_transfer(u, 1, USB_LOG_DATA, n, TRB_DATA);
}

static void
usb_event(struct usb_log_device *u, uint32_t e)
{
	if (e & 1) {
		unsigned kind = (e >> 8) & 15;

		if (kind == 1) {                        /* the bus was reset */
			dwc_wr(DWC_CONFIG, dwc_rd(DWC_CONFIG) & ~(0x7fu << 3));
			u->configured = false;
			u->resets++;
		} else if (kind == 2) {                 /* connected, now 64 bytes a packet */
			for (unsigned ep = 0; ep < 2; ep++) {
				(void)usb_command(u, ep, DEP_CONFIG, 64u << 3 | 2u << 30, 1u << 8 | 1u << 10 | ep << 25);
			}
		} else if (!kind) {
			u->configured = false;
		}
		return;
	}
	unsigned ep = (e >> 1) & 31, kind = (e >> 6) & 15, status = (e >> 12) & 15;

	if (ep > 1) {
		return;
	}
	if (kind == 1) {
		if (u->state == USB_IS_SETUP) {
			usb_request(u);
		} else if (u->state == USB_IS_DATA) {
			u->state = USB_WANTS_STATUS3;
		} else if (u->state == USB_IS_STATUS) {
			usb_await_setup(u);
		}
	} else if (kind == 3 && status == 2 && (u->state == USB_WANTS_STATUS2 || u->state == USB_WANTS_STATUS3)) {
		uint32_t trb = u->state == USB_WANTS_STATUS3 ? TRB_STATUS3 : TRB_STATUS2;

		u->state = USB_IS_STATUS;
		usb_transfer(u, ep, USB_LOG_DATA, 0, trb);
	}
}

static void
usb_poll(struct usb_log_device *u)
{
	uint32_t bytes = dwc_rd(DWC_EVENT_COUNT) & 0xfffc;

	if (bytes > USB_LOG_EVENT_BYTES) {
		u->broken = true;
		return;
	}
	for (uint32_t i = 0; i < bytes; i += 4) {
		uint32_t e = *(volatile uint32_t *)(u->mem + USB_LOG_EVENTS + u->at);

		u->at = (u->at + 4) % USB_LOG_EVENT_BYTES;
		usb_event(u, e);
	}
	if (bytes) {
		dwc_wr(DWC_EVENT_COUNT, bytes);
	}
}

static bool
usb_start(struct usb_log_device *u, volatile uint8_t *mem, uint32_t physical)
{
	*u = (struct usb_log_device){ .mem = mem, .physical = physical };
	if (((dwc_rd(DWC_GCTL) >> 12) & 3) == 1) {
		return false;                           /* host mode: the cable is not a device's */
	}
	for (unsigned i = 0; i < USB_LOG_AREA; i++) {
		mem[i] = 0;
	}
	dwc_wr(DWC_CONTROL, 1u << 30);
	for (unsigned i = 0; (dwc_rd(DWC_CONTROL) >> 30) & 1; i++) {
		if (i == 500) {
			return false;
		}
		usb_log_pause(1000);
	}
	dwc_wr(DWC_EVENT_LOW, physical + USB_LOG_EVENTS);
	dwc_wr(DWC_EVENT_HIGH, 0);
	dwc_wr(DWC_EVENT_SIZE, 1u << 31 | USB_LOG_EVENT_BYTES);   /* no interrupt */
	dwc_wr(DWC_EVENT_COUNT, dwc_rd(DWC_EVENT_COUNT) & 0xffff);
	dwc_wr(DWC_CONFIG, dwc_rd(DWC_CONFIG) & ~(7u | 0x7fu << 3));   /* high speed, no address */
	dwc_wr(DWC_ENABLE, 7);
	if (!usb_command(u, 0, DEP_NEW, 0, 0)) {
		return false;
	}
	for (unsigned ep = 0; ep < 2; ep++) {
		if (!usb_command(u, ep, DEP_CONFIG, 512u << 3, 1u << 8 | 1u << 10 | ep << 25) ||
		    !usb_command(u, ep, DEP_RESOURCE, 1, 0)) {
			return false;
		}
	}
	dwc_wr(DWC_ENDPOINTS, 3);
	usb_await_setup(u);
	return !u->broken;
}

static void
usb_run(struct usb_log_device *u)
{
	dwc_wr(DWC_CONTROL, dwc_rd(DWC_CONTROL) | 1u << 31);
}

/* ---- starting it: the map, the clocks' state, the SMMU, the controller -------------------------------------- */

static unsigned
usb_log_begin(void)
{
	const struct darwin_board *board = darwin_board();

	/* the addresses are the board's data (soc: clocks { } gcc, smmu { } apps, usb { }); none on a board without them */
	if (board->clocks.gcc == 0 || board->smmu.apps == 0 || board->usb.controller == 0 || board->usb.wrapper == 0) {
		return 11;
	}
	usb_log_gcc = ml_io_map(board->clocks.gcc, 0x90000);
	if (!usb_log_gcc) {
		return 2;
	}
	/* without its power domain and these two clocks no register answers (coral's usb service) */
	if (!(misc_rd(usb_log_gcc, 0xf004) >> 31)) {
		return 3;
	}
	if (misc_rd(usb_log_gcc, 0xf010) >> 31 || misc_rd(usb_log_gcc, 0xf078) >> 31) {
		return 4;
	}
	usb_log_regs = ml_io_map(board->usb.controller, DWC_BYTES);
	usb_log_smmu = ml_io_map(board->smmu.apps, USB_LOG_SMMU_SIZE);
	usb_log_wrapper = ml_io_map(board->usb.wrapper, 0x100);
	if (!usb_log_regs || !usb_log_smmu || !usb_log_wrapper) {
		return 5;
	}
	unsigned code = usb_log_stream_setup();

	if (code) {
		return 10 + code;
	}
	if (!usb_start(&usb_log_unit, usb_log_mem, usb_log_phys)) {
		return 6;
	}
	/* the cable is there: say so in place of the sensing Android would do */
	misc_wr(usb_log_wrapper, 0x10, misc_rd(usb_log_wrapper, 0x10) | 1u << 20 | 1u << 28);
	misc_wr(usb_log_wrapper, 0x30, misc_rd(usb_log_wrapper, 0x30) | 1u << 24);
	usb_run(&usb_log_unit);
	return 0;
}

/*
 * usb_log_probe=1: only look -- the board's addresses, the clocks' state, the SMMU's streams and banks, and the
 * controller's registers as the loader left them -- and say so through the console (the loader still has the cable,
 * so fastboot oem log carries it). For a run where the USB log never comes up: the code usb_log_begin() would
 * return is worked out here without touching the controller.
 */
static void
usb_log_probe(void)
{
	const struct darwin_board *board = darwin_board();
	uint32_t g004, g010, g078, id0, id1, page, matches, banks, first;

	printf("usb_log probe: board gcc=%#x smmu.apps=%#x usb.controller=%#x usb.wrapper=%#x\n",
	    board->clocks.gcc, board->smmu.apps, board->usb.controller, board->usb.wrapper);
	if (board->clocks.gcc == 0 || board->smmu.apps == 0 || board->usb.controller == 0 || board->usb.wrapper == 0) {
		printf("usb_log probe: board data missing (begin 11)\n");
		return;
	}
	usb_log_gcc = ml_io_map(board->clocks.gcc, 0x90000);
	if (!usb_log_gcc) {
		printf("usb_log probe: gcc map failed (begin 2)\n");
		return;
	}
	g004 = misc_rd(usb_log_gcc, 0xf004);
	g010 = misc_rd(usb_log_gcc, 0xf010);
	g078 = misc_rd(usb_log_gcc, 0xf078);
	printf("usb_log probe: gcc 0xf004=%#x 0xf010=%#x 0xf078=%#x%s%s\n", g004, g010, g078,
	    !(g004 >> 31) ? " (no power domain, begin 3)" : "",
	    (g010 >> 31) || (g078 >> 31) ? " (a clock is off, begin 4)" : "");
	usb_log_smmu = ml_io_map(board->smmu.apps, USB_LOG_SMMU_SIZE);
	if (!usb_log_smmu) {
		printf("usb_log probe: smmu map failed (begin 5)\n");
		return;
	}
	id0 = smmu_rd(0x20);
	id1 = smmu_rd(0x24);
	page = id1 >> 31 ? 0x10000 : 0x1000;
	matches = id0 & 255;
	banks = id1 & 255;
	first = (1u << (((id1 >> 28) & 7) + 1)) * page;
	printf("usb_log probe: smmu id0=%#x id1=%#x: %u streams %u banks, %#x each from %#x\n", id0, id1, matches,
	    banks, page, first);
	if (!matches || matches > 128 || !banks || banks > 128 || first + banks * page > USB_LOG_SMMU_SIZE) {
		printf("usb_log probe: smmu layout out of range (stream 1)\n");
	} else {
		unsigned found = 0, ours = 0;
		uint64_t used[2] = { 0 };

		for (unsigned i = 0; i < matches; i++) {
			uint32_t m = smmu_rd(0x800 + 4 * i), c = smmu_rd(0xc00 + 4 * i);

			if (!(m >> 31)) {
				continue;
			}
			found++;
			if (!((USB_LOG_STREAM ^ m) & ~(m >> 16) & 0x7fff)) {
				ours = i;
				printf("usb_log probe: smmu entry %u has stream %#x (mask %#x, ctx %#x): stream 2\n",
				    i, USB_LOG_STREAM, m, c);
			}
			if (!((c >> 16) & 3)) {
				used[(c & 255) / 64 % 2] |= 1ull << (c & 63);
			}
		}
		if (!ours) {
			unsigned bank = banks;

			for (unsigned i = 0; i < banks && bank == banks; i++) {
				if (!(used[i / 64] >> (i & 63) & 1) && !(smmu_rd(first + i * page) & 1) && !smmu_rd(page + 4 * i)) {
					bank = i;
				}
			}
			printf("usb_log probe: smmu %u streams in use, %u banks; a bank for it would be %d\n", found, banks,
			    bank == banks ? -1 : (int)bank);
		}
	}
	usb_log_regs = ml_io_map(board->usb.controller, DWC_BYTES);
	usb_log_wrapper = ml_io_map(board->usb.wrapper, 0x100);
	if (!usb_log_regs || !usb_log_wrapper) {
		printf("usb_log probe: controller map failed regs=%#lx wrapper=%#lx (begin 5)\n",
		    (unsigned long)usb_log_regs, (unsigned long)usb_log_wrapper);
		return;
	}
	printf("usb_log probe: GCTL=%#x DCTL=%#x DCFG=%#x DSTS=%#x DEVTEN=%#x GEVNTCNT=%#x GSNPSID=%#x\n",
	    dwc_rd(DWC_GCTL), dwc_rd(DWC_CONTROL), dwc_rd(DWC_CONFIG), dwc_rd(DWC_STATUS), dwc_rd(DWC_ENABLE),
	    dwc_rd(DWC_EVENT_COUNT), dwc_rd(0xc120));
	printf("usb_log probe: wrapper 0x10=%#x 0x30=%#x\n", misc_rd(usb_log_wrapper, 0x10), misc_rd(usb_log_wrapper, 0x30));
}

static void
usb_log_thread(void *arg __unused, wait_result_t wait_result __unused)
{
	int delay_s = 30;

	/* usb_log_delay=SECONDS: how long to wait before the controller is taken (default 30: the loader's own core
	 * keeps UEFI's interrupts until NOTE_SECONDS, 24 s, and the kernel's message buffer holds everything from the
	 * start anyway) */
	(void)PE_parse_boot_argn("usb_log_delay", &delay_s, sizeof(delay_s));
	if (delay_s > 0) {
		delay_for_interval((uint32_t)delay_s * 1000, NSEC_PER_MSEC);
	}
	unsigned code = usb_log_begin();

	printf("usb_log: %s (code %u)\n", code != 0 ? "off" : "ready", code);
	if (code == 0) {
		unsigned asked = 0;
		uint64_t soon = 0;

		while (!usb_log_unit.broken && !usb_log_stop) {
			usb_poll(&usb_log_unit);
			uint64_t now = usb_log_now_ns();

			if (usb_log_unit.configured && asked != usb_log_unit.requests) {
				soon = now + 4 * NSEC_PER_MSEC;
			}
			asked = usb_log_unit.requests;
			if (now < soon) {
				delay(20);
			} else if (usb_log_unit.configured) {
				delay_for_interval(2, NSEC_PER_MSEC);
			} else {
				delay_for_interval(10, NSEC_PER_MSEC);
			}
		}
		printf("usb_log: off (%s)\n", usb_log_unit.broken ? "controller" : "stopped");
	}
	thread_terminate(current_thread());
}

void
darwin_usb_log_init(void)
{
	uint32_t enabled = 0, probe = 0;
	uint64_t pa = 0;
	vm_offset_t page;
	thread_t thread;

	if (PE_parse_boot_argn("usb_log_probe", &probe, sizeof(probe)) && probe) {
		usb_log_probe();
	}
	if (!PE_parse_boot_argn("usb_log", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	if (!PE_parse_boot_argn("usb_log_pa", &pa, sizeof(pa)) || pa == 0) {
		printf("usb_log: xnuloader did not provide usb_log_pa\n");
		return;
	}
	if ((pa & (USB_LOG_AREA - 1)) != 0 || pa + USB_LOG_AREA > 0x100000000ULL) {
		printf("usb_log: bad DMA page %#llx\n", pa);
		return;
	}
	page = ml_io_map((vm_offset_t)pa, USB_LOG_AREA);
	if (page == 0) {
		printf("usb_log: cannot map DMA page %#llx\n", pa);
		return;
	}
	usb_log_phys = (uint32_t)pa;
	usb_log_mem = (volatile uint8_t *)page;
	if (kernel_thread_start(usb_log_thread, NULL, &thread) != KERN_SUCCESS) {
		printf("usb_log: no thread\n");
		return;
	}
	thread_deallocate(thread);
}

void
darwin_usb_log_stop(void)
{
	usb_log_stop = 1;
}
