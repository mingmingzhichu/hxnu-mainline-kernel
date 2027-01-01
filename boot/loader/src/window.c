/* Part of the loader (included by loader.c, not compiled alone): the kernel's memory: the firmware's map and the block chosen from it. */
/* ------------------------------------------------------------------------ */
/* Running the kernel                                                       */

static efi_gop *GOP;
/* The display handed to the kernel: the firmware's, or one we set up ourselves (QEMU). base 0 = none. */
static struct {
	uint64_t base;
	uint32_t width, height, stride;
} SCREEN;
static uint64_t win_base, win_size; /* XNU's physical memory window, claimed once */
static uint64_t resident_rd_size;   /* root image kept at win_base + RESIDENT_RD_OFFSET, 0 if none */
static uint64_t download_ramdisk_patch; /* "oem ramdisk patch": where the next download goes in it */
#define RAMDISK_CRC_CHUNK (256ULL << 20)
static char last_result[64] = "idle";

/* "getvar result": what the last command that runs the kernel came to, WHAT A (decimal) B (hex), at most 63 letters */
static void
set_result(const char *what, uint64_t a, uint64_t b)
{
	format_into(last_result, sizeof(last_result), "%s %d %x", what, a, b);
}

/* Every range of the firmware's memory map of 1 MB or more, and the total of each type. */
static void
print_memory_map(void)
{
	static uint8_t map_buf[65536] __attribute__((aligned(16)));    /* (read as efi_memory_descriptor) */
	uint64_t map_size = sizeof(map_buf), map_key, desc_size, totals[16];
	uint32_t desc_ver;

	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return;
	}
	memset(totals, 0, sizeof(totals));
	print("memory map (type 7 = free, 1/2 = loader, 3/4 = boot services, 5/6 = runtime, 0 = reserved):\n");
	for (uint64_t off = 0; off < map_size; off += desc_size) {
		efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);

		if (d->type < 16) {
			totals[d->type] += d->pages << 12;
		}
		if (d->pages >= 256) {
			print("  %x - %x  type %d  %d MB\n", d->phys_start, d->phys_start + (d->pages << 12), (uint64_t)d->type,
			    d->pages >> 8);
		}
	}
	for (int t = 0; t < 16; t++) {
		if (totals[t] != 0) {
			print("  total of type %d: %d MB\n", (uint64_t)t, totals[t] >> 20);
		}
	}
}

#define LOW_DMA_SIZE        0x8000000ULL    /* 128 MB: the sound (64 KiB), the Wi-Fi chip's firmware, its memory and rings, the driver's buffers (124 MB from 4 MB on; 60 ran out before the first receive buffers: run wifi22) */
static uint64_t low_dma;

/* Claim [lo, hi) as EfiLoaderData.  DXE refuses an AllocateAddress that crosses one of its
 * memory-map entries (EFI_NOT_FOUND), so a refused range is split in two and both halves
 * claimed in turn.  The split falls on a 32 MB boundary (BASE_ALIGN, the size this board's
 * entries end on) so that the cuts land on the entry boundaries instead of stepping over
 * them and leaving a last piece that straddles one; inside a single 32 MB block it splits
 * by pages.  A half that fails gives back what the other half claimed. */
static int
claim_block(uint64_t lo, uint64_t hi)
{
	uint64_t claim = lo;
	efi_status s = BS->allocate_pages(AllocateAddress, EfiLoaderData, (hi - lo) >> 12, &claim);

	if (!EFI_ERROR(s)) {
		return 1;
	}
	if (hi - lo <= 0x1000) {
		print("claim %x size %x failed: %x\n", lo, hi - lo, s);
		return 0;
	}
	uint64_t mid;
	if (hi - lo > BASE_ALIGN) {
		mid = (lo + ((hi - lo) >> 1)) & ~(BASE_ALIGN - 1);
		if (mid <= lo) {
			mid = lo + BASE_ALIGN;
		}
		if (mid >= hi) {
			mid = hi - BASE_ALIGN;
		}
	} else {
		mid = lo + (((hi - lo) >> 1) & ~(uint64_t)0xFFF);
	}
	if (mid <= lo || mid >= hi) {
		print("claim %x size %x failed: %x\n", lo, hi - lo, s);
		return 0;
	}
	if (!claim_block(lo, mid)) {
		return 0;
	}
	if (!claim_block(mid, hi)) {
		BS->free_pages(lo, (mid - lo) >> 12);
		return 0;
	}
	return 1;
}

static int
choose_window(const struct payload_info *pi)
{
	static uint8_t map_buf[65536] __attribute__((aligned(16)));    /* (read as efi_memory_descriptor) */
	uint64_t map_size = sizeof(map_buf), map_key, desc_size;
	uint32_t desc_ver;
	uint64_t best_base = 0, best_size = 0;
	uint64_t pay_lo = PAYLOAD_BASE, pay_hi = PAYLOAD_BASE + PAYLOAD_MAX_SIZE;

	if (win_size != 0) {
		return 1;
	}
	if (EFI_ERROR(BS->get_memory_map(&map_size, map_buf, &map_key, &desc_size, &desc_ver))) {
		print("GetMemoryMap failed\n");
		return 0;
	}
	/*
	 * The firmware's map need not join neighbouring free ranges: on hotdogb the RAM from
	 * 0xF4000000 to 0x280000000 arrives as three ConventionalMemory descriptors
	 * (1216 MB + 1024 MB + 4096 MB) that touch one another.  Taking the largest descriptor
	 * alone left the kernel 4 GB of the 8 GB the phone has.  Collect the free ranges (both
	 * sides of the payload, when it splits one), put them in address order and join the ones
	 * that touch.
	 */
	{
		static uint64_t seg_lo[128], seg_hi[128];
		int nseg = 0, have_cur = 0;
		uint64_t cur_lo = 0, cur_hi = 0;

		for (uint64_t off = 0; off < map_size; off += desc_size) {
			efi_memory_descriptor *d = (efi_memory_descriptor *)(map_buf + off);
			uint64_t lo, hi, part_lo[2], part_hi[2];
			int npart = 0;

			if (d->type != EfiConventionalMemory) {
				continue;
			}
			lo = d->phys_start;
			hi = d->phys_start + (d->pages << 12);
			/* the payload sits in RAM that UEFI may consider free: stay clear of it */
			if (lo < pay_hi && hi > pay_lo) {
				if (lo < pay_lo) {
					part_lo[npart] = lo;
					part_hi[npart++] = pay_lo;
				}
				if (hi > pay_hi) {
					part_lo[npart] = pay_hi;
					part_hi[npart++] = hi;
				}
			} else {
				part_lo[0] = lo;
				part_hi[0] = hi;
				npart = 1;
			}
			for (int k = 0; k < npart; k++) {
				uint64_t a = (part_lo[k] + BASE_ALIGN - 1) & ~(BASE_ALIGN - 1);
				uint64_t b = part_hi[k] & ~(BASE_ALIGN - 1);

				if (b > a && nseg < (int)(sizeof(seg_lo) / sizeof(seg_lo[0]))) {
					seg_lo[nseg] = a;
					seg_hi[nseg] = b;
					nseg++;
				}
			}
		}
		for (int i = 0; i < nseg; i++) {
			for (int j = i + 1; j < nseg; j++) {
				if (seg_lo[j] < seg_lo[i]) {
					uint64_t t = seg_lo[i];

					seg_lo[i] = seg_lo[j];
					seg_lo[j] = t;
					t = seg_hi[i];
					seg_hi[i] = seg_hi[j];
					seg_hi[j] = t;
				}
			}
		}
		for (int i = 0; i < nseg; i++) {
			if (have_cur && seg_lo[i] <= cur_hi) {
				if (seg_hi[i] > cur_hi) {
					cur_hi = seg_hi[i];
				}
			} else {
				if (have_cur && cur_hi - cur_lo > best_size) {
					best_base = cur_lo;
					best_size = cur_hi - cur_lo;
				}
				cur_lo = seg_lo[i];
				cur_hi = seg_hi[i];
				have_cur = 1;
			}
		}
		if (have_cur && cur_hi - cur_lo > best_size) {
			best_base = cur_lo;
			best_size = cur_hi - cur_lo;
		}
	}
	print("largest free block %x size %x\n", best_base, best_size);
	if (pi->forced_base != 0 && (pi->forced_base & (BASE_ALIGN - 1)) != 0) {
		/* (the kernel maps its memory in blocks of that size from its base: a base between two is none it can take) */
		print("physbase %x is not a multiple of %x: not taken\n", pi->forced_base, (uint64_t)BASE_ALIGN);
	} else if (pi->forced_base != 0) {
		best_base = pi->forced_base;
		best_size = MAX_MEM_SIZE;
	}
	if (best_size > MAX_MEM_SIZE) {
		best_size = MAX_MEM_SIZE;
	}
	if (best_size == 0) {
		/* (said here: what a firmware answers to a claim of no pages at address 0 is its own affair) */
		print("no free range of 32 MB in the firmware's memory map: the kernel has nowhere to run (\"oem memmap\" shows the map)\n");
		return 0;
	}
	/*
	 * UEFI stays alive while the kernel runs, so the kernel must own all of its window.
	 * The firmware's own map may still hold several entries inside the block joined above,
	 * and its AllocateAddress refuses a range that crosses them: claim it piecewise.
	 */
	if (!claim_block(best_base, best_base + best_size)) {
		return 0;
	}
	print("phys window %x size %x claimed\n", best_base, best_size);
	win_base = best_base;
	win_size = best_size;
	/*
	 * Memory below 4 GB for devices that take only 32-bit addresses (the audio DSP's buffers): every
	 * page of the kernel's window is above. Once, kept for the kernel (UEFI stays alive), and handed to
	 * it as boot-arg lowdma=<address> (LOW_DMA_SIZE bytes).
	 */
	if (low_dma == 0) {
		uint64_t at = 0xFFFFFFFFULL;
		if (EFI_ERROR(BS->allocate_pages(AllocateMaxAddress, EfiLoaderData, LOW_DMA_SIZE >> 12, &at))) {
			at = 0;
		}
		if (at != 0 && at < pay_hi && at + LOW_DMA_SIZE > pay_lo) {
			/* (over the payload, which UEFI may count as free: the devices would write into the next run's) */
			BS->free_pages(at, LOW_DMA_SIZE >> 12);
			at = pay_lo - 1;
			if (pay_lo <= LOW_DMA_SIZE ||
			    EFI_ERROR(BS->allocate_pages(AllocateMaxAddress, EfiLoaderData, LOW_DMA_SIZE >> 12, &at))) {
				at = 0;
			}
		}
		low_dma = at;
		print("low DMA memory %x\n", low_dma);
	}
	return 1;
}
