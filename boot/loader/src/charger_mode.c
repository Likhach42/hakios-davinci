/* Part of the loader (included by loader.c, not compiled alone): offline charging animation on a cold cable-plug boot. */

typedef struct {
	uint64_t revision;
	void *get_spare_reg;
	void *set_spare_reg;
	efi_status (EFIAPI *get_pon_reason)(uint32_t index, uint32_t *reason);
	efi_status (EFIAPI *warm_reset_status)(uint32_t index, uint8_t *warm);
} chmode_pmic_pon;

#define CHMODE_THUMB_CAP (600 * 1024)
static uint8_t chmode_thumb[2][CHMODE_THUMB_CAP];
static uint32_t chmode_thumb_len[2];

static void
chmode_le16(uint8_t *p, unsigned v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void
chmode_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static uint64_t
chmode_ms(void)
{
	return READ_SYSREG(CNTVCT_EL0) / (READ_SYSREG(CNTFRQ_EL0) / 1000ULL);
}

static uint32_t
chmode_rgb(unsigned r, unsigned g, unsigned b)
{
	return ((r & 0xff) << 16) | ((g & 0xff) << 8) | (b & 0xff);
}

static void
chmode_fill_rect(int64_t x, int64_t y, int64_t w, int64_t h, uint32_t col)
{
	uint64_t sw = SCREEN.width, sh = SCREEN.height, stride_px = SCREEN.stride / 4;
	uint32_t *fb = (uint32_t *)(uintptr_t)SCREEN.base;

	if (w <= 0 || h <= 0 || SCREEN.base == 0 || stride_px == 0) {
		return;
	}
	if (x < 0) {
		w += x;
		x = 0;
	}
	if (y < 0) {
		h += y;
		y = 0;
	}
	if (w <= 0 || h <= 0 || (uint64_t)x >= sw || (uint64_t)y >= sh) {
		return;
	}
	if ((uint64_t)x + (uint64_t)w > sw) {
		w = (int64_t)(sw - (uint64_t)x);
	}
	if ((uint64_t)y + (uint64_t)h > sh) {
		h = (int64_t)(sh - (uint64_t)y);
	}
	for (int64_t yy = 0; yy < h; yy++) {
		uint32_t *row = fb + ((uint64_t)y + (uint64_t)yy) * stride_px + (uint64_t)x;

		for (int64_t xx = 0; xx < w; xx++) {
			row[xx] = col;
		}
	}
}

static const char chmode_font_chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ%:.-";
static const uint8_t chmode_font_cols[][5] = {
	{ 0x3e, 0x51, 0x49, 0x45, 0x3e }, /* 0 */
	{ 0x00, 0x42, 0x7f, 0x40, 0x00 }, /* 1 */
	{ 0x42, 0x61, 0x51, 0x49, 0x46 }, /* 2 */
	{ 0x21, 0x41, 0x45, 0x4b, 0x31 }, /* 3 */
	{ 0x18, 0x14, 0x12, 0x7f, 0x10 }, /* 4 */
	{ 0x27, 0x45, 0x45, 0x45, 0x39 }, /* 5 */
	{ 0x3c, 0x4a, 0x45, 0x45, 0x30 }, /* 6 */
	{ 0x01, 0x71, 0x09, 0x05, 0x03 }, /* 7 */
	{ 0x36, 0x49, 0x49, 0x49, 0x36 }, /* 8 */
	{ 0x06, 0x49, 0x49, 0x29, 0x1e }, /* 9 */
	{ 0x7e, 0x11, 0x11, 0x11, 0x7e }, /* A */
	{ 0x7f, 0x49, 0x49, 0x49, 0x36 }, /* B */
	{ 0x3e, 0x41, 0x41, 0x41, 0x22 }, /* C */
	{ 0x7f, 0x41, 0x41, 0x22, 0x1c }, /* D */
	{ 0x7f, 0x49, 0x49, 0x49, 0x41 }, /* E */
	{ 0x7f, 0x09, 0x09, 0x09, 0x01 }, /* F */
	{ 0x3e, 0x41, 0x49, 0x49, 0x7a }, /* G */
	{ 0x7f, 0x08, 0x08, 0x08, 0x7f }, /* H */
	{ 0x00, 0x41, 0x7f, 0x41, 0x00 }, /* I */
	{ 0x20, 0x40, 0x41, 0x3f, 0x01 }, /* J */
	{ 0x7f, 0x08, 0x14, 0x22, 0x41 }, /* K */
	{ 0x7f, 0x40, 0x40, 0x40, 0x40 }, /* L */
	{ 0x7f, 0x02, 0x0c, 0x02, 0x7f }, /* M */
	{ 0x7f, 0x04, 0x08, 0x10, 0x7f }, /* N */
	{ 0x3e, 0x41, 0x41, 0x41, 0x3e }, /* O */
	{ 0x7f, 0x09, 0x09, 0x09, 0x06 }, /* P */
	{ 0x3e, 0x41, 0x51, 0x21, 0x5e }, /* Q */
	{ 0x7f, 0x09, 0x19, 0x29, 0x46 }, /* R */
	{ 0x46, 0x49, 0x49, 0x49, 0x31 }, /* S */
	{ 0x01, 0x01, 0x7f, 0x01, 0x01 }, /* T */
	{ 0x3f, 0x40, 0x40, 0x40, 0x3f }, /* U */
	{ 0x1f, 0x20, 0x40, 0x20, 0x1f }, /* V */
	{ 0x3f, 0x40, 0x38, 0x40, 0x3f }, /* W */
	{ 0x63, 0x14, 0x08, 0x14, 0x63 }, /* X */
	{ 0x07, 0x08, 0x70, 0x08, 0x07 }, /* Y */
	{ 0x61, 0x51, 0x49, 0x45, 0x43 }, /* Z */
	{ 0x23, 0x13, 0x08, 0x64, 0x62 }, /* % */
	{ 0x00, 0x36, 0x36, 0x00, 0x00 }, /* : */
	{ 0x00, 0x60, 0x60, 0x00, 0x00 }, /* . */
	{ 0x08, 0x08, 0x08, 0x08, 0x08 }, /* - */
};

static const uint8_t *
chmode_glyph(char c)
{
	const char *s = chmode_font_chars;
	unsigned i;

	if (c == ' ') {
		return NULL;
	}
	for (i = 0; s[i] != 0; i++) {
		if (s[i] == c) {
			return chmode_font_cols[i];
		}
	}
	return NULL;
}

static int64_t
chmode_text_width(const char *text, int scale)
{
	uint64_t n = 0;

	for (const char *p = text; *p != 0; p++) {
		n++;
	}
	if (n == 0) {
		return 0;
	}
	return (int64_t)(n * 6 * scale) - scale;
}

static void
chmode_text(int64_t x, int64_t y, const char *text, int scale, uint32_t col)
{
	for (const char *p = text; *p != 0; p++, x += 6 * scale) {
		const uint8_t *cols = chmode_glyph(*p);

		if (cols == NULL) {
			continue;
		}
		for (int c = 0; c < 5; c++) {
			for (int r = 0; r < 7; r++) {
				if (cols[c] & (1u << r)) {
					chmode_fill_rect(x + (int64_t)c * scale, y + (int64_t)r * scale, scale, scale, col);
				}
			}
		}
	}
}

static void
chmode_text_center(int64_t cx, int64_t y, const char *text, int scale, uint32_t col)
{
	chmode_text(cx - chmode_text_width(text, scale) / 2, y, text, scale, col);
}

static void
chmode_u32_str(char *buf, unsigned v)
{
	char tmp[12];
	unsigned n = 0;

	do {
		tmp[n++] = (char)('0' + (v % 10));
		v /= 10;
	} while (v != 0 && n < 11);
	for (unsigned i = 0; i < n; i++) {
		buf[i] = tmp[n - 1 - i];
	}
	buf[n] = 0;
}

static void
chmode_bolt(int64_t bx, int64_t by, int64_t bw, int64_t bh, uint32_t col)
{
	static const int ux[6] = { 56, 18, 46, 36, 82, 54 };
	static const int uy[6] = { 0, 56, 56, 100, 42, 42 };
	int64_t vx[6], vy[6];

	for (int i = 0; i < 6; i++) {
		vx[i] = bx + (int64_t)ux[i] * bw / 100;
		vy[i] = by + (int64_t)uy[i] * bh / 100;
	}
	for (int64_t y = by; y < by + bh; y++) {
		for (int64_t x = bx; x < bx + bw; x++) {
			int inside = 0;

			for (int i = 0, j = 5; i < 6; j = i++) {
				if ((vy[i] > y) != (vy[j] > y) &&
				    x < (vx[j] - vx[i]) * (y - vy[i]) / (vy[j] - vy[i]) + vx[i]) {
					inside = !inside;
				}
			}
			if (inside) {
				chmode_fill_rect(x, y, 1, 1, col);
			}
		}
	}
}

static void
chmode_draw_frame(int soc, int mv, int soc_ok, int plugged, unsigned phase, unsigned sec_left)
{
	const uint32_t black = 0, white = chmode_rgb(255, 255, 255), green = chmode_rgb(48, 209, 88);
	const uint32_t green_bright = chmode_rgb(80, 230, 140), green_dim = chmode_rgb(22, 120, 62);
	const uint32_t gray = chmode_rgb(160, 166, 178), dim = chmode_rgb(120, 126, 138), body = chmode_rgb(28, 30, 34);
	uint64_t W = SCREEN.width, H = SCREEN.height;
	int64_t band_y0 = (int64_t)(H * 22 / 100), band_y1 = (int64_t)(H * 83 / 100);
	int64_t bw = (int64_t)W * 26 / 100, bh, t, capw, caph, bx, by, ix, iy, iw, ih;

	if (bw < 180) bw = 180;
	if (bw > 440) bw = 440;
	bh = bw * 9 / 20;
	t = bw / 40;
	if (t < 4) t = 4;
	capw = t * 2 + 2;
	caph = bh * 2 / 5;
	bx = ((int64_t)W - (bw + capw)) / 2;
	by = (int64_t)(H * 33 / 100);
	ix = bx + t, iy = by + t, iw = bw - 2 * t, ih = bh - 2 * t;

	chmode_fill_rect(0, band_y0, (int64_t)W, band_y1 - band_y0, black);

	/* battery body and terminal cap */
	chmode_fill_rect(bx, by, bw, bh, gray);
	chmode_fill_rect(bx + t / 2, by + t / 2, bw - t, bh - t, body);
	chmode_fill_rect(bx + t, by + t, bw - 2 * t, bh - 2 * t, black);
	chmode_fill_rect(bx + bw, by + (bh - caph) / 2, capw, caph, gray);

	if (soc_ok) {
		if (soc < 0) soc = 0;
		if (soc > 100) soc = 100;
	}
	int fw = soc_ok ? (int)((iw * soc) / 100) : 0;

	if (plugged && soc_ok && soc < 100) {
		chmode_fill_rect(ix, iy, fw, ih, green_dim);
		/* a bright band sweeping across the filled part: the classic offline-charger motion */
		int64_t span = fw > 0 ? fw : iw / 6;
		int64_t ww = span / 3 > 8 ? span / 3 : 8;
		int64_t pos = (int64_t)((uint64_t)(phase % 100) * (uint64_t)(span + ww) / 100ULL);
		int64_t wx0 = ix + pos - ww;
		int64_t wx1 = wx0 + ww;

		if (wx0 < ix) wx0 = ix;
		if (wx1 > ix + fw) wx1 = ix + fw;
		if (wx1 > wx0) {
			chmode_fill_rect(wx0, iy, wx1 - wx0, ih, green_bright);
		}
		if (fw == 0) {
			chmode_fill_rect(ix, iy, iw / 8 + 4, ih, phase < 50 ? green : green_dim);
		}
	} else if (soc_ok && soc >= 100) {
		chmode_fill_rect(ix, iy, iw, ih, green);
	} else if (fw > 0) {
		chmode_fill_rect(ix, iy, fw, ih, gray);
	}

	if (plugged || soc < 100) {
		chmode_bolt(ix + iw * 3 / 10, iy + ih / 10, iw * 2 / 5, ih * 4 / 5, plugged ? white : gray);
	}

	{
		char buf[24];
		int scale_big = (int)(bw / 20);
		int scale_mid;
		int64_t y1 = by + bh + (int64_t)(H * 3 / 100), y2;

		if (scale_big < 6) scale_big = 6;
		scale_mid = scale_big / 3 > 2 ? scale_big / 3 : 2;

		if (soc_ok) {
			chmode_u32_str(buf, (unsigned)soc);
			unsigned n = 0;
			while (buf[n] != 0) n++;
			buf[n] = '%';
			buf[n + 1] = 0;
			chmode_text_center((int64_t)W / 2, y1, buf, scale_big, plugged ? green_bright : white);
		} else {
			chmode_text_center((int64_t)W / 2, y1, "--", scale_big, gray);
		}

		y2 = y1 + 7 * scale_big + (int64_t)(H * 2 / 100);
		if (plugged && soc_ok && soc >= 100) {
			chmode_text_center((int64_t)W / 2, y2, "FULL", scale_mid, green);
		} else if (plugged) {
			chmode_text_center((int64_t)W / 2, y2, "CHARGING", scale_mid, green_bright);
		} else {
			chmode_text_center((int64_t)W / 2, y2, "ON BATTERY", scale_mid, gray);
		}

		int64_t next_y = y2 + 7 * scale_mid + (int64_t)(H * 2 / 100), y3 = next_y;

		if (mv >= 2500 && mv <= 5000) {
			char whole[12], frac[12], mvs[20];
			unsigned n = 0;

			chmode_u32_str(whole, (unsigned)(mv / 1000));
			for (unsigned i = 0; whole[i] != 0; i++) mvs[n++] = whole[i];
			mvs[n++] = '.';
			unsigned c = (unsigned)((mv % 1000) / 10);

			if (c < 10) mvs[n++] = '0';
			chmode_u32_str(frac, c);
			for (unsigned i = 0; frac[i] != 0; i++) mvs[n++] = frac[i];
			mvs[n++] = ' ';
			mvs[n++] = 'V';
			mvs[n] = 0;
			chmode_text_center((int64_t)W / 2, y3, mvs, scale_mid, gray);
			next_y = y3 + 7 * scale_mid + (int64_t)(H * 2 / 100);
		}
		{
			char bbuf[24] = "BOOT IN ", ns[12];
			unsigned n = 0;

			chmode_u32_str(ns, sec_left);
			while (bbuf[n] != 0) n++;
			for (unsigned i = 0; ns[i] != 0 && n + 1 < sizeof(bbuf); i++) bbuf[n++] = ns[i];
			bbuf[n] = 0;
			chmode_text_center((int64_t)W / 2, next_y, bbuf, scale_mid, dim);
		}
	}
}

static void
chmode_save_thumb(int slot)
{
	uint64_t W = SCREEN.width, H = SCREEN.height, stride_px = SCREEN.stride / 4;
	uint64_t dsx = (W + 299) / 300, dsy = (H + 599) / 600, ds = dsx > dsy ? dsx : dsy;
	uint64_t tw, th, row_bytes, len, y, x;
	uint8_t *bmp = chmode_thumb[slot];
	const uint8_t *src;

	if (ds == 0) ds = 1;
	tw = W / ds;
	th = H / ds;
	if (tw == 0 || th == 0 || stride_px == 0) {
		return;
	}
	row_bytes = ((tw * 3 + 3) / 4) * 4;
	len = 54 + row_bytes * th;
	if (len > CHMODE_THUMB_CAP) {
		return;
	}
	for (unsigned i = 0; i < 54; i++) bmp[i] = 0;
	bmp[0] = 'B';
	bmp[1] = 'M';
	chmode_le32(bmp + 2, (uint32_t)len);
	chmode_le32(bmp + 10, 54);
	chmode_le32(bmp + 14, 40);
	chmode_le32(bmp + 18, (uint32_t)tw);
	chmode_le32(bmp + 22, (uint32_t)th);
	chmode_le16(bmp + 26, 1);
	chmode_le16(bmp + 28, 24);
	chmode_le32(bmp + 34, (uint32_t)(row_bytes * th));
	for (y = 0; y < th; y++) {
		uint64_t src_row = (th - 1 - y) * ds;

		if (src_row >= H) {
			src_row = H - 1;
		}
		src = (const uint8_t *)(uintptr_t)(SCREEN.base + src_row * SCREEN.stride);
		uint8_t *dst = bmp + 54 + y * row_bytes;

		for (x = 0; x < tw; x++) {
			const uint8_t *px = src + x * ds * 4;

			dst[x * 3] = px[0];
			dst[x * 3 + 1] = px[1];
			dst[x * 3 + 2] = px[2];
		}
		for (x = tw * 3; x < row_bytes; x++) dst[x] = 0;
	}
	chmode_thumb_len[slot] = (uint32_t)len;
}

int
charger_thumb_stage(int slot)
{
	if (slot < 0 || slot > 1 || chmode_thumb_len[slot] == 0) {
		return 0;
	}
	staged_data = (const char *)chmode_thumb[slot];
	staged_len = chmode_thumb_len[slot];
	return 1;
}

static int
chmode_arg_val(const char *cmdline, const char *key, uint32_t *out)
{
	size_t klen = 0;

	while (key[klen] != 0) klen++;
	if (cmdline == NULL) return 0;
	for (const char *p = cmdline; *p != 0;) {
		while (*p == ' ') p++;
		if (*p == 0) break;
		const char *start = p;
		size_t i = 0;

		while (i < klen && start[i] == key[i]) i++;
		if (i == klen) {
			uint32_t v = 0;
			const char *d = start + klen;
			int any = 0;

			while (*d >= '0' && *d <= '9') {
				v = v * 10 + (uint32_t)(*d - '0');
				d++;
				any = 1;
			}
			if (any && (*d == 0 || *d == ' ')) {
				*out = v;
				return 1;
			}
		}
		while (*p != 0 && *p != ' ') p++;
	}
	return 0;
}

static int chmode_keep_logdump;

void
charger_mode_maybe_run(const char *cmdline)
{
	static const efi_guid pon_guid = { 0x97044b58, 0xfea4, 0x4ad0, { 0x9d, 0x0b, 0xe4, 0x17, 0xd6, 0x0f, 0x11, 0xa1 } };
	chmode_pmic_pon *pon = NULL;
	efi_status ps, sr = (efi_status)0x8000000000000003ULL, sw = (efi_status)0x8000000000000003ULL;
	uint32_t pon_r = 0, anim_arg = 0, sec_arg = 0, keep_ld = 0;
	uint8_t warm = 1;
	int have_anim_arg, forced, enter, cable_cold;

	if (SCREEN.base == 0 || GOP == NULL || PLAT == NULL || !PLAT->uefi_charger) {
		return;
	}
	(void)chmode_arg_val(cmdline, "keep_logdump=", &keep_ld);
	chmode_keep_logdump = keep_ld != 0;
	have_anim_arg = chmode_arg_val(cmdline, "charger_anim=", &anim_arg);
	(void)chmode_arg_val(cmdline, "charger_anim_sec=", &sec_arg);

	ps = BS->locate_protocol(&pon_guid, NULL, (void **)&pon);
	if (!EFI_ERROR(ps) && pon != NULL) {
		if (pon->get_pon_reason != NULL) sr = pon->get_pon_reason(0, &pon_r);
		if (pon->warm_reset_status != NULL) sw = pon->warm_reset_status(0, &warm);
	}
	/* PON reason byte: 0x08 DC_CHG, 0x10 USB_CHG, 0x02 SMPL (deep discharge).
	 * Ordinary reboot is a PMIC hard reset (0x01) with USB_CHG still set, and
	 * power-key / RTC / PON1 / CBLPWR boots carry their own trigger bits. */
	cable_cold = !EFI_ERROR(sr) && !EFI_ERROR(sw) && warm == 0 &&
	    (pon_r & 0x18u) != 0 && (pon_r & 0xe5u) == 0;
	print("charger mode: PON ps=%x sr=%x reason=%x warm=%d sw=%x cable_cold=%d anim_arg=%d sec_arg=%d\n",
	    (uint64_t)ps, (uint64_t)sr, (uint64_t)pon_r, (uint64_t)warm, (uint64_t)sw, (uint64_t)cable_cold,
	    (uint64_t)anim_arg, (uint64_t)sec_arg);

	forced = have_anim_arg && anim_arg == 1;
	enter = have_anim_arg ? (anim_arg == 1 || (anim_arg != 0 && cable_cold)) : cable_cold;
	if (!enter) {
		return;
	}

	uint64_t limit_ms = sec_arg > 0 ? (uint64_t)sec_arg * 1000ULL : (forced ? 12000ULL : 30000ULL);
	if (limit_ms > 600000ULL) limit_ms = 600000ULL;

	charger_start();
	delay_us(200000);
	charger_poll();

	chmode_fill_rect(0, 0, (int64_t)SCREEN.width, (int64_t)SCREEN.height, 0);
	clean_dcache(SCREEN.base, SCREEN.base + SCREEN.stride * SCREEN.height);

	uint64_t t0 = chmode_ms(), last_poll = 0, unplug_since = 0;
	unsigned frames = 0, polls = 0, phase = 0, thumb_done = 0;
	int saw_plugged = 0;
	const char *exit_why = "time";

	print("charger mode: start %s (limit_ms=%d)\n", forced ? "forced" : "cable-cold", (uint64_t)limit_ms);
	while (1) {
		uint64_t now = chmode_ms(), elapsed = now - t0;

		if (now - last_poll >= 1500 || polls == 0) {
			charger_poll();
			last_poll = now;
			polls++;
		}
		if (elapsed >= limit_ms) {
			exit_why = "time";
			break;
		}
		/* Auto offline charging: unplugging the cable after a real plug exits to normal boot */
		if (!forced && CHARGER_EX != NULL && polls >= 2) {
			if (charger_shared.flags & LOADER_BATTERY_CHARGER_PRESENT) {
				saw_plugged = 1;
				unplug_since = 0;
			} else if (saw_plugged) {
				if (unplug_since == 0) unplug_since = now;
				if (now - unplug_since > 2000) {
					exit_why = "unplugged";
					break;
				}
			}
		}

		int soc = (charger_shared.flags & LOADER_BATTERY_VALID) ? charger_shared.soc_percent : 0;
		int mv = (charger_shared.flags & LOADER_BATTERY_VOLTAGE_VALID) ? charger_shared.voltage_mv : -1;
		int soc_ok = (charger_shared.flags & LOADER_BATTERY_VALID) != 0;
		int plugged = (charger_shared.flags & LOADER_BATTERY_CHARGER_PRESENT) != 0 || (charger_shared.charger_action != 0xffffffffu &&
		    (charger_shared.flags & LOADER_BATTERY_CHARGING) != 0);

		wdt_pet();
		unsigned sec_left = elapsed < limit_ms ? (unsigned)((limit_ms - elapsed) / 1000 + 1) : 0;
		chmode_draw_frame(soc, mv, soc_ok, plugged, phase, sec_left);
		clean_dcache(SCREEN.base, SCREEN.base + SCREEN.stride * SCREEN.height);
		frames++;
		phase = (phase + 4) % 100;

		if (!(thumb_done & 1) && elapsed >= 2200) {
			chmode_save_thumb(0);
			thumb_done |= 1;
		}
		if (!(thumb_done & 2) && elapsed >= 4200) {
			chmode_save_thumb(1);
			thumb_done |= 2;
		}
		delay_us(80000);
	}

	print("charger mode: exit (%s), frames=%d polls=%d SOC=%d flags=%x mv=%d\n", exit_why, (uint64_t)frames,
	    (uint64_t)polls, (uint64_t)charger_shared.soc_percent, (uint64_t)charger_shared.flags,
	    (uint64_t)charger_shared.voltage_mv);
	chmode_fill_rect(0, 0, (int64_t)SCREEN.width, (int64_t)SCREEN.height, 0);
	{
		uint32_t c = chmode_rgb(255, 255, 255);

		chmode_text_center((int64_t)SCREEN.width / 2, (int64_t)SCREEN.height * 48 / 100, "BOOTING", 8, c);
	}
	clean_dcache(SCREEN.base, SCREEN.base + SCREEN.stride * SCREEN.height);
	if (!chmode_keep_logdump) flush_log();
}
