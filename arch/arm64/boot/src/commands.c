/* Part of the loader (included by loader.c, not compiled alone): the commands taken over USB. */
#define SHOT_BMP_MAX (8u * 1024 * 1024)
static uint8_t shot_bmp[SHOT_BMP_MAX];

static void
put_le16(uint8_t *p, unsigned v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void
put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

/* A 24-bit BMP (BI_RGB, bottom-up) of the frame at SHOWN (4 bytes per pixel: B, G, R, unused). Fills the staged buffer. */
static int
stage_screenshot_bmp(uint64_t shown, uint64_t width, uint64_t height, uint64_t stride)
{
	uint64_t row_bytes, bmp_len, y, x;

	if (width == 0 || height == 0 || width > 8192 || height > 8192 || stride < width * 4) {
		return 0;
	}
	row_bytes = ((width * 3 + 3) / 4) * 4;
	bmp_len = 54 + row_bytes * height;
	if (bmp_len > sizeof(shot_bmp)) {
		return 0;
	}
	for (int i = 0; i < 54; i++) {
		shot_bmp[i] = 0;
	}
	shot_bmp[0] = 'B';
	shot_bmp[1] = 'M';
	put_le32(shot_bmp + 2, (uint32_t)bmp_len);
	put_le32(shot_bmp + 10, 54);
	put_le32(shot_bmp + 14, 40);
	put_le32(shot_bmp + 18, (uint32_t)width);
	put_le32(shot_bmp + 22, (uint32_t)height);
	put_le16(shot_bmp + 26, 1);
	put_le16(shot_bmp + 28, 24);
	put_le32(shot_bmp + 34, (uint32_t)(row_bytes * height));
	put_le32(shot_bmp + 38, 2835);
	put_le32(shot_bmp + 42, 2835);

	for (y = 0; y < height; y++) {
		const uint8_t *src = (const uint8_t *)(uintptr_t)(shown + (height - 1 - y) * stride);
		uint8_t *dst = shot_bmp + 54 + y * row_bytes;

		for (x = 0; x < width; x++) {
			dst[x * 3] = src[x * 4];
			dst[x * 3 + 1] = src[x * 4 + 1];
			dst[x * 3 + 2] = src[x * 4 + 2];
		}
		for (x = width * 3; x < row_bytes; x++) {
			dst[x] = 0;
		}
	}
	staged_data = (const char *)shot_bmp;
	staged_len = bmp_len;
	shot_width = width, shot_height = height, shot_stride = row_bytes;
	shot_kind = "bmp";
	return 1;
}

static void reboot_with_reason(uint32_t reason);
static efi_status set_reboot_reason(uint32_t mode);
static int bcb_boot_fastboot(void);
static void oem_flashboot_write(void);
static uint8_t *flash_dl_dest;
static uint64_t flash_dl_size;
static void
fb_command(char *cmd)
{
	int busy = running_live != NULL;

	host_last_cmd = READ_SYSREG(CNTVCT_EL0);

	{
		if (busy && (starts_with(cmd, "oem ramdisk") || starts_with(cmd, "download:") || starts_with(cmd, "oem run") ||
		    starts_with(cmd, "oem selftest") || starts_with(cmd, "oem hang") || starts_with(cmd, "oem recording") ||
		    starts_with(cmd, "oem sound") || starts_with(cmd, "oem clearscreen") || starts_with(cmd, "oem memmap") ||
		    starts_with(cmd, "oem flashboot"))) {
			fb_reply("FAIL", "a kernel is running (oem stop ends it)");
		} else if (starts_with(cmd, "oem stop")) {
			/* the kernel looks at this once a second and comes back as it does when its time is up */
			if (busy) {
				struct kernel_live *live = (struct kernel_live *)(uintptr_t)running_live;

				live->stop = 1;
				/* the kernel runs on another core: make the word visible in memory, not just in this core's cache */
				clean_dcache((uint64_t)(uintptr_t)&live->stop, (uint64_t)(uintptr_t)&live->stop + sizeof(live->stop));
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "getvar:")) {
			const char *var = cmd + 7;
			if (str_eq(var, "product")) {
				fb_reply("OKAY", "xnuloader");
			} else if (str_eq(var, "board")) {
				/* the board it took itself for (its framebuffer; /chosen/darwin-board), for the host to compare */
				fb_reply("OKAY", PLAT ? PLAT->name : "");
			} else if (str_eq(var, "version")) {
				fb_reply("OKAY", "0.5");
			} else if (str_eq(var, "max-download-size")) {
				/* what the next download may be, where the commands before it send it (fastboot: 32 bits at most) */
				uint64_t before, room;
				char size[24];

				if (download_room(download_to_ramdisk, download_ramdisk_append, download_ramdisk_patch, resident_rd_size, win_size,
				    &before, &room) != NULL) {
					room = 0;
				}
				format_into(size, sizeof(size), "0x%x", room < 0xffffffffULL ? room : 0xffffffffULL);
				fb_reply("OKAY", size);
			} else if (str_eq(var, "result")) {
				fb_reply("OKAY", last_result);
			} else if (str_eq(var, "screen") && SCREEN.base != 0) {
				/* width height bytes-per-row */
				char geom[64];
				uint64_t v[3] = { SCREEN.width, SCREEN.height, SCREEN.stride };

				/* (the last "oem screenshot"'s, when there was one: a frame the kernel showed may be of its own size) */
				if (shot_stride != 0) {
					v[0] = shot_width, v[1] = shot_height, v[2] = shot_stride;
				}
				format_into(geom, sizeof(geom), "%d %d %d", v[0], v[1], v[2]);
				fb_reply("OKAY", geom);
			} else if (str_eq(var, "screenshot")) {
				/* what "oem screenshot" staged last: "bmp" (a BMP file) or "raw" (4-byte B, G, R, unused pixels) */
				fb_reply("OKAY", shot_kind);
			} else {
				fb_reply("OKAY", "");
			}
		} else if (starts_with(cmd, "oem flashboot")) {
			oem_flashboot_write();
		} else if (starts_with(cmd, "oem read ") && !busy) {
			/*
			 * "oem read NAME OFFSET LENGTH" (hex; whole blocks, at most 2 MB): that part of a GPT
			 * partition into the staged buffer, for "fastboot get_staged". Read only -- for taking a
			 * look at what Android has (its vendor modules in super, say) without root.
			 */
			char name[40];
			unsigned k = 0;
			const char *c = cmd + 9;
			uint64_t off, len;
			efi_block_io *bio;

			while (*c != 0 && *c != ' ' && k + 1 < sizeof(name)) {
				name[k++] = *c++;
			}
			name[k] = 0;
			while (*c == ' ') {
				c++;
			}
			if (!number_given(&c, 16, &off) || !number_given(&c, 16, &len) || *c != 0) {
				fb_reply("FAIL", "oem read NAME OFFSET LENGTH, the two in hex");
				return;
			}
			bio = partition_named(name);
			/* (inside the partition without adding the two: an offset near 2^64 would make the sum small) */
			/* (into the block buffer: out_buf holds the last run's kernel log, which "oem log" puts after the loader's) */
			if (bio == NULL || len == 0 || len > 2 * 1024 * 1024 || off % bio->media->block_size ||
			    len % bio->media->block_size || off > (bio->media->last_block + 1) * bio->media->block_size ||
			    len > (bio->media->last_block + 1) * bio->media->block_size - off ||
			    EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, off / bio->media->block_size, len, block_buffer))) {
				fb_reply("FAIL", "no such partition, or out of it");
				return;
			}
			staged_data = (const char *)block_buffer;
			staged_len = len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem peek ") && !busy) {
			/*
			 * "oem peek ADDRESS LENGTH" (hex, at most 4 MB, inside the window a kernel is given): that memory as it is
			 * into the staged buffer, for "fastboot get_staged". After a hang the watchdog resets the phone without
			 * clearing its RAM, so the log of the kernel that hung is still where it wrote it: its last seconds,
			 * which the host never fetched (darwin/tools or bench hanglog).
			 */
			const char *c = cmd + 9;
			uint64_t at, len;

			if (!number_given(&c, 16, &at) || !number_given(&c, 16, &len) || *c != 0) {
				fb_reply("FAIL", "oem peek ADDRESS LENGTH, the two in hex");
				return;
			}
			if (len == 0 || len > 4 * 1024 * 1024 || win_size == 0 || at < win_base || len > win_size ||
			    at - win_base > win_size - len) {
				fb_reply("FAIL", "not inside the kernel's window, or longer than 4 MB");
				return;
			}
			staged_data = (const char *)(uintptr_t)at;
			staged_len = len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem reason ")) {
			/* "oem reason MODE" (hex): write the reboot reason and stay up, to see the status in the log */
			const char *c = cmd + 11;
			uint64_t mode;

			if (!number_given(&c, 16, &mode) || *c != 0) {
				fb_reply("FAIL", "oem reason MODE, in hex");
				return;
			}
			efi_status st = set_reboot_reason((uint32_t)mode);
			if (EFI_ERROR(st)) {
				fb_reply("FAIL", "set reason failed");
			} else {
				fb_reply("OKAY", "");
			}
		} else if (starts_with(cmd, "oem dsu") && !busy) {
			dsu_command(cmd);
		} else if (starts_with(cmd, "oem ramdisk crc") && !busy) {
			/*
			 * "oem ramdisk crc": a CRC-32 of each 256 MB of the resident image into the log (then "oem
			 * log"): whether a run left it as it was uploaded, and which parts it changed.
			 */
			static uint32_t table[256];
			const uint8_t *base = (const uint8_t *)(win_base + RESIDENT_RD_OFFSET);

			if (table[1] == 0) {
				for (uint32_t i = 0; i < 256; i++) {
					uint32_t c = i;

					for (int k = 0; k < 8; k++) {
						c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
					}
					table[i] = c;
				}
			}
			log_len = 0;            /* (the log of a run fills it: these lines would be dropped) */
			kernel_part_len = 0;
			print("ramdisk crc: %d bytes at %x\n", resident_rd_size, win_base + RESIDENT_RD_OFFSET);
			for (uint64_t at = 0; at < resident_rd_size; at += RAMDISK_CRC_CHUNK) {
				uint64_t n = resident_rd_size - at < RAMDISK_CRC_CHUNK ? resident_rd_size - at : RAMDISK_CRC_CHUNK;
				uint32_t c = 0xffffffffu;

				for (uint64_t i = 0; i < n; i++) {
					c = table[(c ^ base[at + i]) & 0xff] ^ (c >> 8);
				}
				print("ramdisk crc %d: %x\n", at / RAMDISK_CRC_CHUNK, (uint64_t)~c);
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem ramdisk patch ") && !busy) {
			/*
			 * "oem ramdisk patch OFFSET" (hex): the next download overwrites the resident image from
			 * OFFSET on -- an image changed in a few places is sent as those places only.
			 */
			const char *c = cmd + 18;
			uint64_t at;

			if (!number_given(&c, 16, &at) || *c != 0) {
				fb_reply("FAIL", "oem ramdisk patch OFFSET, in hex");
				return;
			}
			if (resident_rd_size == 0 || at >= resident_rd_size) {
				fb_reply("FAIL", "no resident image there");
				return;
			}
			download_ramdisk_patch = at;
			download_to_ramdisk = 2;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem ramdisk")) {
			/* "oem ramdisk": the next download is a root image for the resident area; "oem ramdisk none" drops it */
			struct payload_info pi;

			if (starts_with(cmd, "oem ramdisk none")) {
				resident_rd_size = 0;
				download_to_ramdisk = 0;        /* a patch or an append asked for before has nothing to go into */
				download_ramdisk_append = 0;
				fb_reply("OKAY", "");
				return;
			}
			/*
			 * "oem ramdisk append": the next download goes after what the resident area holds already.
			 * A fastboot download is at most 4 GB (its size is 32 bits), and a Darwin system image may be
			 * sent in pieces.
			 */
			download_ramdisk_append = starts_with(cmd, "oem ramdisk append");
			if (!download_ramdisk_append) {
				parse_payload(&pi, 0);
				log_len = 0;
				kernel_part_len = 0;
			}
			if ((!download_ramdisk_append && !choose_window(&pi)) || win_size <= RESIDENT_RD_OFFSET + RESIDENT_RD_RESERVE) {
				fb_reply("FAIL", "no memory window");
				return;
			}
			download_to_ramdisk = 1;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "download:")) {
			const char *size_text = cmd + 9;
			uint64_t total = 0, got = 0, before, limit;

			flash_dl_size = 0;
			flash_dl_dest = NULL;
			uint8_t *dest = (uint8_t *)(uintptr_t)payload_at;
			int to_ramdisk = download_to_ramdisk;
			efi_block_io *patch_data = to_ramdisk ? NULL : dsu_patch_data;
			const char *no_room = download_room(to_ramdisk, download_ramdisk_append, download_ramdisk_patch, resident_rd_size,
			    win_size, &before, &limit);

			/* what the commands before it asked for is for this download only, whatever comes of it */
			download_to_ramdisk = 0;
			download_ramdisk_append = 0;
			dsu_patch_data = NULL;
			if (no_room != NULL) {
				fb_reply("FAIL", no_room);
				return;
			}
			if (!number_given(&size_text, 16, &total) || *size_text != 0 || total == 0 || total > limit) {
				fb_reply("FAIL", "bad size");       /* (nothing received: the resident image is as it was) */
				return;
			}
			if (to_ramdisk) {
				dest = (uint8_t *)(win_base + RESIDENT_RD_OFFSET + before);
			}
			if (to_ramdisk == 1) {
				resident_rd_size = before;      /* (what was after it is being written over) */
			}
			fb_reply_data(total);
			while (got < total) {
				uint64_t want = total - got > USB_CHUNK ? USB_CHUNK : total - got;
				int64_t r = usb_rx(usb_rx_buf, want);
				if (r <= 0) {
					break;
				}
				memcpy(dest + got, usb_rx_buf, (size_t)r);
				got += (uint64_t)r;
				host_last_cmd = READ_SYSREG(CNTVCT_EL0);        /* (a host sending is a host there: the watchdog is petted) */
			}
			if (!to_ramdisk && (got != total || patch_data != NULL)) {
				/* the payload's area holds no payload now -- part of one, or the patch's bytes: "oem run" says so */
				((struct payload_header *)(uintptr_t)payload_at)->magic = 0;
			}
			if (got == total && patch_data != NULL) {
				efi_block_io *data = patch_data;

				if (!dsu_write(data, dsu_patch_offset, dest, total)) {
					fb_reply("FAIL", "patch not written (oem log)");
					return;
				}
				if (resident_rd_size >= dsu_patch_offset + total) {
					memcpy((uint8_t *)(win_base + RESIDENT_RD_OFFSET + dsu_patch_offset), dest, total);
				}
				fb_reply("OKAY", "");
				return;
			}
			if (got == total) {
				if (to_ramdisk == 1) {
					resident_rd_size = before + total;
				} else if (to_ramdisk == 0) {
					flash_dl_dest = dest;
					flash_dl_size = got;
				}
				fb_reply("OKAY", "");
			} else {
				fb_reply("FAIL", "short download");
			}
		} else if (starts_with(cmd, "upload")) {
			uint64_t sent = 0;
			fb_reply_data(staged_len);
			while (sent < staged_len) {
				uint64_t chunk = staged_len - sent > USB_CHUNK ? USB_CHUNK : staged_len - sent;
				if (usb_tx((const uint8_t *)staged_data + sent, chunk) < 0) {
					break;
				}
				sent += chunk;
				host_last_cmd = READ_SYSREG(CNTVCT_EL0);
			}
			if (sent == staged_len) {
				fb_reply("OKAY", "");
			} else {
				fb_reply("FAIL", "upload cut short");
			}
		} else if (starts_with(cmd, "oem charger-thumb")) {
			/* BMP preview frame(s) captured during offline charger mode (0: ~2 s, 2: ~4 s) */
			int slot = starts_with(cmd, "oem charger-thumb2") ? 1 : 0;

			if (!charger_thumb_stage(slot)) {
				fb_reply("FAIL", "no charger thumbnail captured");
				return;
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem screenshot")) {
			/* default: stage a ready BMP file ("get_staged shot.bmp"); "oem screenshot raw": raw B,G,R,x pixels */
			if (SCREEN.base == 0) {
				fb_reply("FAIL", "no display");
				return;
			}
			/* (a kernel that shows frames by address says which: a buffer past the firmware's, in its reservation; or, a
			 * newer one, any frame with its own geometry -- the window server's surface the pipe scans out and stretches) */
			uint64_t shown = SCREEN.base, width = SCREEN.width, height = SCREEN.height, stride = SCREEN.stride;
			if (running_live != NULL && running_live->magic2 == KERNEL_LIVE_MAGIC2 && running_live->magic3 == KERNEL_LIVE_MAGIC3) {
				const volatile struct kernel_live *live = running_live;
				uint64_t at = 0, geometry = 0;
				int steady = 0;
				for (int tries = 0; tries < 1000 && !steady; tries++) {
					uint64_t seq = live->magic4 == KERNEL_LIVE_MAGIC4 ? live->screen_seq : 0;
					__asm__ volatile ("dmb ish" : : : "memory");
					at = live->screen;
					geometry = live->magic4 == KERNEL_LIVE_MAGIC4 ? live->screen_geometry : 0;
					__asm__ volatile ("dmb ish" : : : "memory");
					steady = (seq & 1) == 0 && (live->magic4 != KERNEL_LIVE_MAGIC4 || live->screen_seq == seq);
				}
				uint64_t gw = geometry & 0xffff, gh = (geometry >> 16) & 0xffff, gs = geometry >> 32;
				if (steady && geometry != 0 && at >= 0x80000000ULL && gw != 0 && gh != 0 && gw <= 8192 && gh <= 8192 && gs >= 4 * gw &&
				    gs <= 65536) {
					shown = at, width = gw, height = gh, stride = gs;
				} else if (steady && at > SCREEN.base && at < SCREEN.base + 0x4000000ULL) {
					shown = at;
				}
			}
			/* what the kernel drew went to memory, past our cache: drop the lines we still hold of it before reading */
			for (uint64_t at = shown & ~63ULL; at < shown + stride * height; at += 64) {
				__asm__ volatile ("dc civac, %0" : : "r" (at) : "memory");
			}
			__asm__ volatile ("dsb sy" : : : "memory");
			if (starts_with(cmd, "oem screenshot raw")) {
				shot_width = width, shot_height = height, shot_stride = stride;
				staged_data = (const char *)(uintptr_t)shown;
				staged_len = stride * height;
				shot_kind = "raw";
			} else if (!stage_screenshot_bmp(shown, width, height, stride)) {
				fb_reply("FAIL", "frame too large for BMP; use oem screenshot raw");
				return;
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem recording")) {
			/* stage what the kernel's display driver recorded (boot-arg rec_secs) */
			if (recording_data == NULL) {
				fb_reply("FAIL", "no recording");
				return;
			}
			staged_data = recording_data;
			staged_len = recording_len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem sound")) {
			/* stage what the kernel recorded of the sound (boot-arg rec_sound) */
			if (sound_data == NULL) {
				fb_reply("FAIL", "no sound recording");
				return;
			}
			staged_data = sound_data;
			staged_len = sound_len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem clearscreen")) {
			if (SCREEN.base != 0) {
				memset((void *)(uintptr_t)SCREEN.base, 0, (size_t)SCREEN.stride * SCREEN.height);
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem run") || starts_with(cmd, "oem selftest")) {
			int selftest = starts_with(cmd, "oem selftest");
			const char *arg = cmd + 7;
			while (*arg == ' ') {
				arg++;
			}
			int have_cp = selftest || *arg != 0;
			uint64_t cp = CHECKPOINT_SELFTEST;

			if (!selftest && have_cp && (!number_given(&arg, 10, &cp) || *arg != 0)) {
				fb_reply("FAIL", "oem run [CHECKPOINT], a decimal number");
				return;
			}

			set_result("running", cp, 0);
			download_to_ramdisk = 0;        /* (a download asked for and never sent is not for the next one) */
			download_ramdisk_append = 0;
			dsu_patch_data = NULL;
			fb_reply("OKAY", "");
			log_len = 0;
			kernel_part_len = 0;            /* the last run's kernel log is not this one's */
			print("== XNULOADER run (usb) ==\n");
			if (!run_kernel(have_cp, cp)) {
				set_result("not-started", 0, 0);
				compose_logs(NULL, 0);
			}
		} else if (starts_with(cmd, "oem hang")) {
			fb_reply("OKAY", "watchdog test: not petting any more");
			for (;;) {
			}
		} else if (starts_with(cmd, "oem ufs") && !busy) {
			/* read only: the storage's units, the GPT partitions and super's liblp metadata into the
			   log (then "oem log" and fetch it) -- for choosing where the Darwin system image can live */
			log_len = 0;
			kernel_part_len = 0;
			ufs_survey();
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem memmap")) {
			/* the firmware's memory map into the log (then "oem log" and fetch it) */
			print_memory_map();
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem log")) {
			if (busy) {
				compose_live_log(running_live, running_slide);
			} else {
				compose_logs(NULL, 0);
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "reboot-bootloader") || starts_with(cmd, "oem reboot-bootloader") ||
		    starts_with(cmd, "reboot bootloader")) {
			/* Qualcomm ABL reads IMEM 0x65c after the reset: 0x77665500 is its fastboot (bootloader) mode. */
			fb_reply("OKAY", "");
			delay_us(200000);
			reboot_with_reason(2);
		} else if (starts_with(cmd, "reboot-fastboot") || starts_with(cmd, "oem reboot-fastboot") ||
		    starts_with(cmd, "reboot fastboot") || starts_with(cmd, "oem reboot fastboot")) {
			/* Userspace fastbootd in recovery, not ABL's fastboot: BCB boot-fastboot in misc, then recovery. */
			if (!bcb_boot_fastboot()) {
				fb_reply("FAIL", "misc BCB write failed");
				return;
			}
			fb_reply("OKAY", "");
			delay_us(200000);
			reboot_with_reason(1);
		} else if (starts_with(cmd, "reboot-recovery") || starts_with(cmd, "oem reboot-recovery") ||
		    starts_with(cmd, "reboot recovery")) {
			/* ... and 0x77665502 is recovery (OrangeFox on this phone). */
			fb_reply("OKAY", "");
			delay_us(200000);
			reboot_with_reason(1);
		} else if (starts_with(cmd, "reboot") || starts_with(cmd, "oem reboot")) {
			/* ... and 0x77665501 boots the normal boot partition. */
			fb_reply("OKAY", "");
			delay_us(200000);
			reboot_with_reason(0x22);
		} else {
			fb_reply("FAIL", "unknown command");
		}
	}
}

/*
 * The reboot reason: Qualcomm's stock ResetRuntimeDxe (drivers/reset) turns the
 * reset data "RESET_PARAM"+byte that ABL's fastboot commands pass into a write
 * of that byte to the PMIC PON soft spare register (SetSpareReg(0, 3, reason<<1,
 * 0xfe), through the PwrOn protocol 9ba45b66-efa4-441c-a3e4-ed2224786be2).
 * ABL reads it back at boot: 1 recovery, 2 fastboot, 0x22 normal. Mu-Silicium's
 * UEFI uses the generic EDK2 ResetRuntimeDxe, which ignores that data; the PMIC
 * protocol is there, so the loader writes the register itself. The IMEM word
 * (0x77665500/02/01) is kept as well, as Android's msm-poweroff.c writes it.
 */
static const efi_guid pmic_pwr_on_guid = {
	0x9ba45b66, 0xefa4, 0x441c, { 0xa3, 0xe4, 0xed, 0x22, 0x24, 0x78, 0x6b, 0xe2 }
};

static efi_status
set_reboot_reason(uint32_t mode)
{
	efi_status st;
	void *iface = NULL;

	if (PLAT != NULL && PLAT->restart_reason != 0) {
		uint32_t magic = mode == 2 ? 0x77665500u : mode == 1 ? 0x77665502u : 0x77665501u;
		volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)PLAT->restart_reason;
		uint32_t old = *p;

		*p = magic;
		__asm__ volatile ("dsb ish" ::: "memory");
		clean_dcache((uint64_t)(uintptr_t)p, (uint64_t)(uintptr_t)p + sizeof(*p));
		__asm__ volatile ("dsb ish" ::: "memory");
		print("reboot: IMEM reason at %x: %x -> %x\n", PLAT->restart_reason, old, *p);
	}
	st = BS->locate_protocol(&pmic_pwr_on_guid, NULL, &iface);
	print("reboot: PwrOn protocol locate: %x iface %p\n", st, iface);
	if (!EFI_ERROR(st) && iface != NULL) {
		typedef efi_status (EFIAPI *pmic_set_spare_fn)(uint32_t index, uint32_t spare, uint8_t value, uint8_t mask);
		pmic_set_spare_fn set_spare = (pmic_set_spare_fn)((void *const *)iface)[5];    /* +0x28, as ResetRuntimeDxe calls it */

		print("reboot: SetSpareReg(0, 3, %x, fe) via %p\n", (mode & 0xff) << 1, set_spare);
		st = set_spare(0, 3, (uint8_t)((mode & 0xff) << 1), 0xfe);
		print("reboot: PON soft spare reason %x -> %x\n", mode, st);
	}
	return st;
}

/*
 * Bootloader Control Block (AOSP bootable/recovery bootloader_message): 2048 bytes at offset 0 of misc
 * (command[32], status[32], recovery[768], stage[32], reserved[1184]). Recovery's get_args() reads
 * "recovery\n--fastboot\n" out of recovery[] into its arguments (so --fastboot is parsed and a command
 * file in /cache is not even read) and also knows command "boot-fastboot"; ro.fastbootd.available
 * defaults to true, and StartFastboot() clears the BCB as soon as fastbootd starts. Only the first
 * 2048 bytes are touched: from 2K on is the vendor's area (slot metadata, ...).
 */
static int
bcb_boot_fastboot(void)
{
	static const char cmd_field[] = "boot-fastboot";
	static const char rec_field[] = "recovery\n--fastboot\n";
	efi_block_io *bio = partition_named("misc");
	uint64_t bs, blocks, bytes;
	efi_status st;

	if (bio == NULL || bio->media == NULL || bio->media->read_only) {
		print("fastbootd: misc not found or read-only\n");
		return 0;
	}
	bs = bio->media->block_size;
	if (bs == 0 || bs > BLOCK_BUFFER_SIZE) {
		print("fastbootd: misc block size %x\n", bs);
		return 0;
	}
	blocks = (2048 + bs - 1) / bs;
	bytes = blocks * bs;
	if (bytes > BLOCK_BUFFER_SIZE || blocks - 1 > bio->media->last_block) {
		print("fastbootd: misc too small for BCB (bs %x, last block %x)\n", bs, bio->media->last_block);
		return 0;
	}
	if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, 0, bytes, block_buffer))) {
		print("fastbootd: misc read failed\n");
		return 0;
	}
	for (uint64_t i = 0; i < 2048; i++) {
		block_buffer[i] = 0;
	}
	for (uint64_t i = 0; i < sizeof(cmd_field); i++) {
		block_buffer[i] = (uint8_t)cmd_field[i];
	}
	for (uint64_t i = 0; i < sizeof(rec_field); i++) {
		block_buffer[64 + i] = (uint8_t)rec_field[i];
	}
	st = bio->write_blocks(bio, bio->media->media_id, 0, bytes, block_buffer);
	if (EFI_ERROR(st)) {
		print("fastbootd: misc write status %x\n", st);
		return 0;
	}
	if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, 0, bytes, block_buffer))) {
		print("fastbootd: misc verify read failed\n");
		return 0;
	}
	for (uint64_t i = 0; i < sizeof(cmd_field); i++) {
		if (block_buffer[i] != (uint8_t)cmd_field[i]) {
			print("fastbootd: misc verify mismatch\n");
			return 0;
		}
	}
	for (uint64_t i = 0; i < sizeof(rec_field); i++) {
		if (block_buffer[64 + i] != (uint8_t)rec_field[i]) {
			print("fastbootd: misc verify mismatch in recovery field\n");
			return 0;
		}
	}
	print("fastbootd: BCB boot-fastboot written to misc (%x bytes)\n", bytes);
	return 1;
}

/*
 * Direct SPMI arbiter access for writing PON soft spare (0x88f, periph 0x08 reg 0x8f) without UEFI's
 * SPMI protocol: with a kernel running, UEFI's SPMI driver races the kernel's own SPMI traffic and can
 * block forever. Each step here is bounded by a 3 ms timeout, and the spare write is verified by read-back.
 * Arbiter register layout as in drivers/board/spmi.h (version 5 block layout on SM7150 davinci).
 */
static uint32_t
pon_arb_rd(uintptr_t a)
{
	return *(volatile uint32_t *)a;
}

static void
pon_arb_wr(uintptr_t a, uint32_t v)
{
	*(volatile uint32_t *)a = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static int
pon_arb_wait_status(uintptr_t st_reg)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), t0 = READ_SYSREG(CNTVCT_EL0), lim = (freq * 3) / 1000;
	uint32_t st = 0;

	for (;;) {
		st = pon_arb_rd(st_reg);
		if (st & 1) {
			return (st & 0xe) ? 0 : 1;
		}
		if (READ_SYSREG(CNTVCT_EL0) - t0 > lim) {
			return 0;
		}
	}
}

static int
pon_spmi_find_chan(uint32_t periph, uintptr_t *obs_out, uintptr_t *wr_out)
{
	const uintptr_t core = 0x0c440000UL, cnfg = 0x0c40a000UL, obs = 0x0e600000UL, chn = 0x0c600000UL;
	uint32_t ver = pon_arb_rd(core), nch, found = 0xffffffffu;

	if (ver < 0x50000000u || ver >= 0x70000000u || ver == 0xffffffffu) {
		return -1;
	}
	nch = pon_arb_rd(core + 0x4) & 0x7ffu;
	if (nch == 0 || nch > 512) {
		return -1;
	}
	for (uint32_t n = 0; n < nch; n++) {
		uint32_t map = pon_arb_rd(core + 0x900 + 4 * n);

		if (map == 0 || ((map >> 8) & 0xfffu) != periph) {
			continue;
		}
		if ((pon_arb_rd(cnfg + 0x700 + 4 * n) & 7) == 0) {
			found = n;
		} else if (found == 0xffffffffu) {
			found = n;
		}
	}
	if (found == 0xffffffffu) {
		return -1;
	}
	*obs_out = obs + (uintptr_t)found * 0x80UL;
	*wr_out = chn + (uintptr_t)found * 0x10000UL;
	return 0;
}

static int
pon_spmi_read_byte(uintptr_t obs, uint8_t reg, uint8_t *val)
{
	pon_arb_wr(obs + 0x00, (1u << 27) | ((uint32_t)reg << 4));
	if (!pon_arb_wait_status(obs + 0x08)) {
		return 0;
	}
	*val = (uint8_t)pon_arb_rd(obs + 0x18);
	return 1;
}

static int
pon_spmi_write_byte(uintptr_t wr, uint8_t reg, uint8_t val)
{
	pon_arb_wr(wr + 0x10, val);
	pon_arb_wr(wr + 0x00, ((uint32_t)reg << 4));
	return pon_arb_wait_status(wr + 0x08);
}

static int
reboot_pon_spare_set(uint32_t mode)
{
	uintptr_t obs, wr;
	uint8_t val = (uint8_t)((mode & 0xffu) << 1), cur = 0, back = 0;

	if (pon_spmi_find_chan(0x08u, &obs, &wr) != 0) {
		return -1;
	}
	for (int attempt = 0; attempt < 25; attempt++) {
		if (!pon_spmi_read_byte(obs, 0x8f, &cur)) {
			delay_us(40000);
			continue;
		}
		uint8_t want = (uint8_t)((cur & ~0xfeu) | (val & 0xfeu));

		if (!pon_spmi_write_byte(wr, 0x8f, want)) {
			delay_us(40000);
			continue;
		}
		if (pon_spmi_read_byte(obs, 0x8f, &back) && ((back & 0xfeu) == (val & 0xfeu))) {
			return 0;
		}
		delay_us(40000);
	}
	return -2;
}

static void
reboot_with_reason(uint32_t mode)
{
	if (running_live != NULL) {
		/* A kernel is live on another core: UEFI SetSpareReg (SPMI) and flush_log (UFS BlockIo) can hang
		 * on resources the kernel owns. Write ABL's IMEM restart magic ourselves and reset the phone
		 * through the firmware's PSCI SYSTEM_RESET, exactly as the kernel's own psci_system_reset() does. */
		if (PLAT != NULL && PLAT->restart_reason != 0) {
			uint32_t magic = mode == 2 ? 0x77665500u : mode == 1 ? 0x77665502u : 0x77665501u;
			volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)PLAT->restart_reason;

			*p = magic;
			__asm__ volatile ("dsb ish" ::: "memory");
			clean_dcache((uint64_t)(uintptr_t)p, (uint64_t)(uintptr_t)p + sizeof(*p));
			__asm__ volatile ("dsb ish" ::: "memory");
		}
		int sp = reboot_pon_spare_set(mode);
		print("reboot: live kernel: IMEM restart reason mode=%x, direct SPMI PON soft spare status=%d; PSCI SYSTEM_RESET\n",
		    (uint64_t)mode, (uint64_t)(int64_t)sp);
		delay_us(100000);       /* let the host read the OKAY already sent */
		for (unsigned tries = 0; ; tries++) {
			(void)psci_call(0x84000009u /* PSCI_SYSTEM_RESET */, 0, 0, 0);
			if (tries % 20 == 19) {
				(void)scm_raw(0x42000902ULL /* DEASSERT_PS_HOLD */, 1, 0);
			}
			delay_us(50000);
		}
	}

	efi_status st = set_reboot_reason(mode);

	print("reboot: set reason %x status %x\n", mode, st);
	flush_log();
	if (PLAT != NULL && PLAT->restart_reason != 0) {
		uint64_t ret = scm_raw(0x42000902ULL /* TZ_OWNER_SIP, TZ_SVC_POWER, SPMI disable+deassert PS_HOLD */, 1, 0);

		print("reboot: SCM DEASSERT_PS_HOLD returned %x\n", ret);
		*((volatile uint32_t *)(uintptr_t)0x0c264000ULL) = 0;
		__asm__ volatile ("dsb sy" ::: "memory");
		for (uint64_t t = READ_SYSREG(CNTVCT_EL0); READ_SYSREG(CNTVCT_EL0) - t < 2 * READ_SYSREG(CNTFRQ_EL0);) {
		}
	}
	ST->rt->reset_system(0 /* EfiResetCold */, 0, 0, NULL);
	for (unsigned tries = 0; ; tries++) {
		(void)psci_call(0x84000009u /* PSCI_SYSTEM_RESET */, 0, 0, 0);
		if (tries > 20) {
			__asm__ volatile ("wfi");
		}
		delay_us(50000);
	}
}

/*
 * "oem flashboot": write the last fully downloaded (fastboot stage) Android boot image to the fixed GPT
 * partition "boot". Host never passes a partition name. Guards: only with no kernel running (!busy),
 * UFS list taken back to UEFI, ANDROID! magic checked, size block-aligned and within the boot partition's
 * own last_block, BlockIo of that partition alone, and every chunk verified by read-back. Never called
 * through while a kernel runs, and non-boot partitions are never referenced.
 */
static void
oem_flashboot_write(void)
{
	static const uint8_t android_magic[8] = { 'A', 'N', 'D', 'R', 'O', 'I', 'D', '!' };
	uint64_t size = flash_dl_size, bs;
	const uint8_t *src = flash_dl_dest;
	efi_block_io *bio;

	if (size == 0 || src == NULL) {
		fb_reply("FAIL", "no complete staged image (use fastboot stage IMAGE first)");
		return;
	}
	bio = partition_named("boot");
	if (bio == NULL || bio->media == NULL || bio->media->read_only) {
		fb_reply("FAIL", "boot partition not found or read-only");
		return;
	}
	bs = bio->media->block_size;
	if (bs < 512 || bs > BLOCK_BUFFER_SIZE || (bs & (bs - 1)) != 0 || size < bs ||
	    (size - 1) / bs > bio->media->last_block) {
		fb_reply("FAIL", "image size too small or extends past the boot partition");
		return;
	}
	for (unsigned i = 0; i < 8; i++) {
		if (src[i] != android_magic[i]) {
			fb_reply("FAIL", "staged image has no ANDROID! boot header");
			return;
		}
	}
	hc_take_back("oem flashboot");
	print("flashboot: writing %d bytes to fixed GPT partition boot (bs=%d, last_block=%d)\n",
	    size, (uint64_t)bs, bio->media->last_block);

	uint64_t full = (size / bs) * bs;

	for (uint64_t off = 0; off < full;) {
		uint64_t chunk = full - off > BLOCK_BUFFER_SIZE ? BLOCK_BUFFER_SIZE : full - off;
		uint64_t lba = off / bs;

		host_last_cmd = READ_SYSREG(CNTVCT_EL0);
		wdt_pet();
		memcpy(block_buffer, src + off, (size_t)chunk);
		if (EFI_ERROR(bio->write_blocks(bio, bio->media->media_id, lba, chunk, block_buffer))) {
			print("flashboot: write failed at offset %d\n", off);
			fb_reply("FAIL", "boot write failed");
			return;
		}
		if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, lba, chunk, block_buffer))) {
			print("flashboot: verify read failed at offset %d\n", off);
			fb_reply("FAIL", "boot verify read failed");
			return;
		}
		for (uint64_t i = 0; i < chunk; i++) {
			if (block_buffer[i] != src[off + i]) {
				print("flashboot: verify mismatch at offset %d\n", off + i);
				fb_reply("FAIL", "boot verify mismatch");
				return;
			}
		}
		off += chunk;
	}

	uint64_t tail = size - full;
	if (tail != 0) {
		/* Partial final block: read-modify-write that one whole bs-sized block so the bytes after size stay intact. */
		uint64_t lba = full / bs;

		host_last_cmd = READ_SYSREG(CNTVCT_EL0);
		wdt_pet();
		if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, lba, bs, block_buffer))) {
			fb_reply("FAIL", "boot last-block read failed");
			return;
		}
		memcpy(block_buffer, src + full, (size_t)tail);
		if (EFI_ERROR(bio->write_blocks(bio, bio->media->media_id, lba, bs, block_buffer))) {
			fb_reply("FAIL", "boot last-block write failed");
			return;
		}
		if (EFI_ERROR(bio->read_blocks(bio, bio->media->media_id, lba, bs, block_buffer))) {
			fb_reply("FAIL", "boot last-block verify read failed");
			return;
		}
		for (uint64_t i = 0; i < tail; i++) {
			if (block_buffer[i] != src[full + i]) {
				fb_reply("FAIL", "boot last-block verify mismatch");
				return;
			}
		}
	}
	print("flashboot: %d bytes written to boot and verified OK\n", size);
	fb_reply("OKAY", "");
}

/*
 * A kernel is running on another core and this one watches it: see whether the host has said
 * something meanwhile, without waiting for it to. This is how a run can be asked to end, and
 * the screen and the log be had while it lasts.
 */
static void
usb_poll_command(void)
{
	uint32_t msg = UsbDeviceEventNoEvent;
	uint64_t size = 0, n;
	usb_device_event_data data;
	char cmd[128];

	if (USB == NULL) {
		return;         /* this run was not started over USB */
	}
	{
		/* Keep the DWC3 gadget (and its D+ pull-up) only for a real USB data host. On a charger-only port
		 * (PMIC APSD result OCP/DCP/HVDCP2/HVDCP3, never SDP/CDP/FLOAT) hold D+/D- free for PMIC's HVDCP
		 * with no timed interruptions at all. A USB probe window is opened only after a real physical
		 * unplug of the plug/VBUS flag (USBIN 0x1310 bit 0x10) followed by a re-attach. */
		enum { UG_HOST_ACTIVE = 0, UG_CHARGE_FREE, UG_HOST_PROBE };
		static uint64_t phase_ms, last_chk_ms, last_log_ms, unplug_ms;
		static int ug_mode, rerun_sent, charge_hits, unplug_seen;
		uint64_t now_ms = READ_SYSREG(CNTVCT_EL0) / (READ_SYSREG(CNTFRQ_EL0) / 1000ULL);

		switch (ug_mode) {
		case UG_HOST_ACTIVE:
			if (now_ms - last_chk_ms >= 1000ULL) {
				last_chk_ms = now_ms;
				uintptr_t obs = 0, wr = 0;
				uint8_t ast = 0, ares = 0, plg = 0;
				int ok = pon_spmi_find_chan(0x13u, &obs, &wr) == 0 &&
				    pon_spmi_read_byte(obs, 0x07, &ast) &&
				    pon_spmi_read_byte(obs, 0x08, &ares) &&
				    pon_spmi_read_byte(obs, 0x10, &plg);
				uint8_t r = ares & 0x7f;
				int charger_only = ok && (plg & 0x10) && (ast & 0x01) &&
				    (r == 0x02 || r == 0x08 || r == 0x28 || r == 0x48);

				charge_hits = charger_only ? charge_hits + 1 : 0;
				if (charge_hits >= 5) {
					if (USB->stop != NULL) {
						USB->stop();
					}
					usb_rx_queued = 0;
					usb_connected = 0;
					charge_hits = 0;
					rerun_sent = 0;
					unplug_seen = 0;
					ug_mode = UG_CHARGE_FREE;
					phase_ms = now_ms;
					last_log_ms = now_ms;
					print("usb: charger port confirmed by PMIC (res=%x), gadget stopped to free D+/D-\n",
					    (uint64_t)r);
					return;
				}
			}
			break;      /* normal USB polling below */

		case UG_CHARGE_FREE: {
			uintptr_t obs = 0, wr = 0;
			(void)pon_spmi_find_chan(0x13u, &obs, &wr);

			/* 100 ms polling of physical plug/VBUS presence catches the cable being moved between ports. */
			if (now_ms - last_chk_ms >= 100ULL) {
				last_chk_ms = now_ms;
				uint8_t plg = 0;
				if (obs != 0 && pon_spmi_read_byte(obs, 0x10, &plg)) {
					if (!(plg & 0x10)) {
						if (!unplug_seen) {
							unplug_seen = 1;
						}
						unplug_ms = now_ms;
					} else if (unplug_seen && now_ms - unplug_ms >= 2000ULL) {
						/* Plug was physically absent and came back 2 s ago: open a USB host window once. */
						efi_status sst;

						unplug_seen = 0;
						sst = USB->start_ex(&usb_desc_set);
						usb_rx_queued = 0;
						usb_connected = 0;
						ug_mode = UG_HOST_PROBE;
						phase_ms = now_ms;
						print("usb: plug re-attach after physical unplug; probing USB host start_ex=%x\n",
						    (uint64_t)sst);
						if (EFI_ERROR(sst)) {
							ug_mode = UG_CHARGE_FREE;
							rerun_sent = 0;
							phase_ms = now_ms;
						}
						return;
					}
				}
			}
			if (!rerun_sent && now_ms - phase_ms >= 1500ULL) {
				rerun_sent = 1;
				uint8_t cmd_v = 0;
				if (obs != 0 && pon_spmi_read_byte(obs, 0x41, &cmd_v)) {
					(void)pon_spmi_write_byte(wr, 0x41, (uint8_t)(cmd_v | 1u));
				}
				print("usb: free D+/D-: clean APSD_RERUN done\n");
			}
			if (now_ms - last_log_ms >= 10000ULL) {
				last_log_ms = now_ms;
				uint8_t ast = 0, ares = 0, qcs = 0;
				if (obs != 0) {
					(void)pon_spmi_read_byte(obs, 0x07, &ast);
					(void)pon_spmi_read_byte(obs, 0x08, &ares);
					(void)pon_spmi_read_byte(obs, 0x09, &qcs);
				}
				print("usb: charger status: apsd_st=%x res=%x qc_st=%x\n",
				    (uint64_t)ast, (uint64_t)ares, (uint64_t)qcs);
			}
			return;         /* DWC3 left stopped: do not run USB polling below */
		}

		default: {          /* UG_HOST_PROBE */
			int configured = USB == &dwc3_usb_protocol && dwc3_g.configured;
			uint64_t lim_ms = (USB == &dwc3_usb_protocol && dwc3_g.setup_count > 0) ? 4500ULL : 3500ULL;

			if (configured) {
				ug_mode = UG_HOST_ACTIVE;
				charge_hits = 0;
				print("usb: PC USB host configured gadget; resuming normal USB\n");
				break;  /* normal polling below */
			}
			if (now_ms - phase_ms >= lim_ms) {
				if (USB->stop != NULL) {
					USB->stop();
				}
				usb_rx_queued = 0;
				usb_connected = 0;
				rerun_sent = 0;
				unplug_seen = 0;
				ug_mode = UG_CHARGE_FREE;
				phase_ms = now_ms;
				last_log_ms = now_ms;
				return;
			}
			break;          /* still inside the probe window: serve USB */
		}
		}
	}
	if (usb_need_restart) {
		usb_gadget_service_restart();
		return;
	}
	watch_stage(WATCH_USB_RX, 0);
	if (!usb_rx_queued && usb_connected && !EFI_ERROR(USB->send(USB_EP_OUT, 511, usb_rx_buf))) {
		usb_rx_queued = 1;
	}
	watch_stage(WATCH_USB_EVENT, 0);
	USB->handle_event(&msg, &size, &data);
	if (msg == UsbDeviceEventDeviceStateChange) {
		usb_connected = (data.device_state == UsbDeviceStateConnected);
		usb_rx_queued = 0;
		return;
	}
	if (msg != UsbDeviceEventTransferNotification || data.transfer.endpoint_index != USB_EP_OUT) {
		return;
	}
	usb_rx_queued = 0;
	if (data.transfer.status != UsbDeviceTransferStatusCompleteOK || data.transfer.bytes_completed == 0) {
		return;
	}
	n = data.transfer.bytes_completed < sizeof(cmd) - 1 ? data.transfer.bytes_completed : sizeof(cmd) - 1;
	memcpy(cmd, usb_rx_buf, (size_t)n);
	cmd[n] = 0;
	watch_stage(WATCH_USB_COMMAND, (uint32_t)(uint8_t)cmd[0] | (uint32_t)(uint8_t)cmd[1] << 8 | (uint32_t)(uint8_t)cmd[2] << 16 |
	    (uint32_t)(uint8_t)cmd[3] << 24);
	fb_command(cmd);
	if (usb_need_restart) {
		usb_gadget_service_restart();
	}
}

static void
usb_command_loop(void)
{
	/* No IRQ handler is installed for the DWC3/PHY lines; a pending level IRQ
	 * after host activity would trap into EDK2's default vector and wedge us. */
	__asm__ volatile ("msr daifset, #0xf" ::: "memory");
	/* Keep ConOut quiet while commands are served; RAM log has the history. */
	screen_quiet = 1;
	print("usb: command loop start connected=%d\n", (uint64_t)usb_connected);
	for (;;) {
		char cmd[128];
		int64_t n;

		usb_gadget_service_restart();
		if (!usb_connected) {
			usb_wait(0xff); /* returns on the next cable state change */
			continue;
		}
		n = usb_rx(usb_rx_buf, 511);
		if (usb_need_restart) {
			usb_gadget_service_restart();
			continue;
		}
		if (n <= 0) {
			continue;
		}
		if (n > (int64_t)sizeof(cmd) - 1) {
			n = sizeof(cmd) - 1;
		}
		memcpy(cmd, usb_rx_buf, (size_t)n);
		cmd[n] = 0;
		fb_command(cmd);
		if (usb_need_restart) {
			usb_gadget_service_restart();
		}
	}
}
