/* SM8475 IFE-lite0. cam_vfe_lite68x.h: RDI0 WM0, MID 8, composite
 * group 1, done shift 0. Poll sticky status locally; SPI 469 stays masked.
 * CSID packs RAW10. WM passes 128-bit words in line mode, without UBWC. */
/* LITE_EXT_CSID: buffer completion belongs to CSID, not VFE BUS. */
#define CAPE_CSID_DONE 2u
#define CAPE_DONE_GROUPS 0x1fu /* lite68x: five composite groups, no done shift */
#define CAPE_CSID_TOP_DONE 0x2000u
#define CAPE_BUS_ERRORS 0xd0000000u
static const struct ctab_mode cape_modes[] = {
	{4080,3060,0,0,4,0,37,686080000,5888,3164,30002,RAW10_DT},
	{2592,1952,0,0,4,0,33,542720000,4644,6302,30000,RAW10_DT}
};
static volatile bool cape_wm;
static unsigned cape_controls;
static unsigned cape_count = 60;

static void
cape_dma_abort(void)
{
	if (cape_wm) {
		wr(crx.csid + 0x1400, 0);
		wr(crx.csid + 0x504, 0);
		wr(crx.csid + 0x90, 0);
	}
}

static void
cape_select(unsigned index)
{
	hw_index = index;
	hw = &sensors[index];
	darwin_mode = &cape_modes[index];
	darwin_mode_n = 1;
	darwin_line_ns = (uint32_t)(1000000000000ull / ((uint64_t)darwin_mode->fps_milli * darwin_mode->frame_length));
	darwin_ask.lines = darwin_mode->frame_length / 2;
	darwin_ask.gain = 2 * GAIN_UNITY;
	darwin_ask.frame_lines = 0;
	darwin_ask.pending = false;
}

static bool
cape_write_reg(const struct cape_sensor *s, unsigned reg, uint16_t v, unsigned bytes)
{
	return !cape_abort && cape_transfer(s, reg, bytes, false, &v) == CAPE_MATCH;
}

/* Linear gain units in RWFRAME1. IMX596's register uses 1024 - 1024/gain.
 * 16x analog ceiling for bring-up. Both modules use 0104 group hold. */
static unsigned cape_af_moves;
static uint32_t cape_af_last = 0x12c;

static void
cape_af_up(const struct cape_sensor *s)
{
	af_position = HAKIOS_CAMERA_NO_FOCUS;
	cape_af_moves = 0;
	if (s->front || level != 5) { return; }
	if (!cape_af_write(s, 0x02, 0x01)) {
		if (!cape_vaf(true)) {
			say("cam8475: GT9764 NACK and ldoc7 unavailable, no AF\n");
			return;
		}
		wait_ms(2);
		if (!cape_af_write(s, 0x02, 0x01)) {
			say("cam8475: GT9764 NACK after ldoc7=3.1V, no AF\n");
			(void)cape_vaf(false);
			return;
		}
	}
	if (!cape_af_write(s, 0x02, 0x00)) { goto fail; }
	wait_ms(1);
	if (!cape_af_write(s, 0x02, 0x02) || !cape_af_write(s, 0x06, 0x40) ||
	    !cape_af_write(s, 0x07, 0x07) || !cape_af_write(s, 0x03, 0x190)) { goto fail; }
	wait_ms(20);
	uint32_t init_pos = (cape_af_last >= 120 && cape_af_last <= 824) ? cape_af_last : 0x12c;
	if (!cape_af_write(s, 0x03, (uint16_t)init_pos)) { goto fail; }
	af_position = init_pos;
	say("cam8475: GT9764 VCM up pos=%u ldoc7=%u\n", af_position, cape_vaf_on);
	return;
fail:
	say("cam8475: GT9764 VCM init failed, no AF\n");
	af_position = HAKIOS_CAMERA_NO_FOCUS;
	if (cape_vaf_on) { (void)cape_vaf(false); }
}

static void
cape_af_move(const struct cape_sensor *s, uint32_t pos)
{
	if (s->front || af_position == HAKIOS_CAMERA_NO_FOCUS || cape_abort) { return; }
	if (pos > 1023) { pos = 1023; }
	if (pos != af_position && cape_af_write(s, 0x03, (uint16_t)pos)) {
		af_position = pos;
		cape_af_last = pos;
		if (++cape_af_moves <= 3 || !(cape_af_moves % 20)) {
			say("cam8475: GT9764 VCM move pos=%u n=%u\n", af_position, cape_af_moves);
		}
	}
}

static void
cape_af_down(const struct cape_sensor *s)
{
	if (!s->front && af_position != HAKIOS_CAMERA_NO_FOCUS && !cape_abort) {
		while (af_position > 0) {
			uint32_t next = af_position > 48 ? af_position - 48 : 0;
			if (!cape_af_write(s, 0x03, (uint16_t)next)) { break; }
			af_position = next;
			wait_ms(2);
		}
		(void)cape_af_write(s, 0x02, 0x01);
	}
	af_position = HAKIOS_CAMERA_NO_FOCUS;
	if (cape_vaf_on) { (void)cape_vaf(false); }
}

static bool
cape_control(const struct cape_sensor *s, bool first)
{
	lck_mtx_lock(&darwin_lock);
	bool do_exp = first || (darwin_ask.pending && !darwin_next.from);
	bool do_af = !first && !do_exp && darwin_ask.focus_pending;
	uint32_t lines = darwin_ask.lines, gain = darwin_ask.gain, length = darwin_ask.frame_lines;
	uint32_t fpos = darwin_ask.focus;
	if (do_exp) { darwin_ask.pending = false; }
	if (do_af) { darwin_ask.focus_pending = false; }
	lck_mtx_unlock(&darwin_lock);
	if (do_af) { cape_af_move(s, fpos); return true; }
	if (!do_exp) { return true; }
	exposure_limits(&lines, &gain, &length);
	unsigned code = s->front ? 1024 - (1024 * GAIN_UNITY + gain - 1) / gain : gain;
	bool ok = cape_write_reg(s, 0x104, 1, 1) && cape_write_reg(s, 0x340, length, 2) &&
	    cape_write_reg(s, 0x202, lines, 2) && cape_write_reg(s, 0x204, code, 2);
	ok &= cape_write_reg(s, 0x104, 0, 1);
	if (!ok) { return false; }
	darwin_next.lines = lines;
	darwin_next.gain = gain;
	darwin_next.frame_lines = length;
	darwin_next.from = first ? 0 : darwin_frames_done + 2;
	if (first) { darwin_now = darwin_next; }
	darwin_longest_lines = MAX(length, darwin_now.frame_lines);
	if (first) { cape_controls = 0; }
	if (first || ++cape_controls == 1 || !(cape_controls % 60)) {
		say("cam8475: %s exposure %s lines=%u gain=%u code=%u frame=%u\n",
		    s->name, first ? "init" : "update", lines, gain, code, length);
	}
	return true;
}

static uint32_t
cape_iova(unsigned place_n)
{
	return (uint32_t)(FRAME_ADDRESSES + place_n * ring_place_bytes);
}

static void
cape_ack(vm_offset_t c, uint32_t complete, uint32_t bus, uint32_t top, uint32_t path, uint32_t rx)
{
	if (bus) {
		wr(c + 0x1220, bus);
		wr(c + 0x1230, 1);
	}
	if (top) {
		wr(c + 0x1030, top);
		wr(c + 0x1038, 1);
	}
	if (complete & CAPE_CSID_DONE) {
		wr(c + 0x94, CAPE_CSID_DONE);
		wr(c + 0x84, CAPE_CSID_TOP_DONE);
	}
	if ((complete & CAPE_CSID_DONE) || path || rx) {
		wr(c + 0xf4, path);
		wr(c + 0xa4, rx);
		wr(c + 0x14, 1);
	}
}

static bool
cape_arm(vm_offset_t c)
{
	unsigned stride = RAW10_STRIDE(darwin_mode->width);
	uint32_t shape = (darwin_mode->height << 16) | (stride / 16);
	uint32_t version = rd(c + 0x1000), bus = rd(c + 0x1200);
	uint32_t tm = rd(c + 0x80), dm = rd(c + 0x90);
	uint32_t b0 = rd(c + 0x1218), b1 = rd(c + 0x121c);
	uint32_t t0 = rd(c + 0x1024), t1 = rd(c + 0x1028);
	say("cam8475: CSID arm csid_top_mask=%#x csid_done_mask=%#x\n", tm, dm);
	if (!version || !bus || version == ~0u || bus == ~0u || !cape_map.cb ||
	    tm || (dm & CAPE_DONE_GROUPS) || b0 || b1 || t0 || t1) {
		say("cam8475: IFE unavailable top=%#x bus=%#x mapped=%u csid_top_mask=%#x csid_done_mask=%#x\n",
		    version, bus, cape_map.cb != 0, tm, dm);
		say("cam8475: IFE masks 0x1218=%#x 0x121c=%#x 0x1024=%#x 0x1028=%#x\n", b0, b1, t0, t1);
		return false;
	}
	for (unsigned i = 0; i < 6; i++) {
		if (rd(c + 0x1400 + 0x100 * i) & 1) { return false; }
	}
	cape_ack(c, CAPE_CSID_DONE, ~0u, ~0u, ~0u, ~0u);
	if (!cape_wait(c + 0x8c, CAPE_CSID_DONE, 0, "CSID stale DONE")) { return false; }
	wr(c + 0x1460, 0); /* no prefetch across a guard */
	wr(c + 0x1468, 0);
	wr(c + 0x1418, 0);
	wr(c + 0x140c, shape);
	wr(c + 0x1410, 0);
	wr(c + 0x1414, stride);
	wr(c + 0x1430, 0);
	wr(c + 0x1434, 1);
	wr(c + 0x1438, 0);
	wr(c + 0x143c, 1);
	wr(c + 0x1404, cape_iova(0));
	wr(c + 0x1408, ring_frame_bytes);
	if (cape_abort) { return false; }
	cape_dma_idle = false;
	cape_wm = true;
	/* Enable only the child source. TOP mask and GIC remain disabled. */
	wr(c + 0x90, CAPE_CSID_DONE);
	dm = rd(c + 0x90);
	tm = rd(c + 0x80);
	if ((dm & CAPE_DONE_GROUPS) != CAPE_CSID_DONE || tm) {
		say("cam8475: CSID DONE mask mismatch csid_top_mask=%#x csid_done_mask=%#x\n", tm, dm);
		return false;
	}
	wr(c + 0x1400, 1);
	say("cam8475: %s WM0 %ux%u stride=%u words=%u incr=%u bayer=%u iova=%#x\n",
	    hw->chip, darwin_mode->width, darwin_mode->height, stride, stride / 16, ring_frame_bytes,
	    hw->bayer, cape_iova(0));
	return cape_wait(c + 0x1400, 1, 1, "WM0 enable") &&
	       rd(c + 0x140c) == shape && rd(c + 0x1414) == stride && rd(c + 0x1408) == ring_frame_bytes;
}

/* Sample the start and end of every line, excluding the alignment padding.
 * A canary at the logical end catches short overruns before the unmapped gap. */
static bool
cape_sample(unsigned n, uint32_t *hash)
{
	vm_offset_t a = ring + n * ring_place_bytes;
	unsigned w = darwin_mode->width, stride = RAW10_STRIDE(w);
	hakios_cache_invalidate(a + ring_frame_bytes, a + ring_frame_bytes + 64);
	const uint8_t *b = (const uint8_t *)a;
	for (unsigned i = 0; i < 64; i++) {
		if (b[ring_frame_bytes + i] != 0xa5) { return false; }
	}
	if (!hash) { return true; }
	/* One range per row boundary covers the preceding tail, alignment
	 * padding and next head. Keep camdev_read's full invalidation intact. */
	unsigned bytes = w * 5 / 4;
	hakios_cache_invalidate(a, a + 8);
	for (unsigned y = 0; y < darwin_mode->height; y++) {
		vm_offset_t line = a + y * stride;
		hakios_cache_invalidate(line + bytes - 8,
		    y + 1 == darwin_mode->height ? line + bytes : line + stride + 8);
	}
	uint32_t h = 2166136261u;
	uint8_t any = 0, diff = 0;
	unsigned rows = 0;
	for (unsigned y = 0; y < darwin_mode->height; y++) {
		/* At least one changed endpoint on each initially poisoned row. */
		uint8_t touched = 0;
		for (unsigned x = 0; x < 16; x++) {
			uint8_t v = b[y * stride + (x < 8 ? x : w * 5 / 4 - 16 + x)];
			touched |= v ^ 0xa5;
			any |= v;
			diff |= v ^ b[0];
			h = (h ^ v) * 16777619u;
		}
		rows += touched != 0;
	}
	*hash = h;
	return any && diff && rows == darwin_mode->height;
}

/* Hold the completed buffer until another address has completed. Thus a
 * missed RUP or a repeated address cannot publish the active DMA target.
 * Never queue a place while uiomove owns it. Caller holds darwin_lock. */
static int
cape_queue(int active, int *held)
{
	int n = -1;
	for (int i = 0; i < RING; i++) {
		if (i == active || i == *held || place[i].state == PLACE_READING) { continue; }
		if (n < 0 || place[i].sequence < place[n].sequence) { n = i; }
	}
	if (n < 0 && *held >= 0) {
		n = *held;
		*held = -1;
		darwin_writes_late++;
	}
	if (n >= 0) { place[n].state = PLACE_QUEUED; }
	return n;
}

static bool cape_drain(vm_offset_t, bool, bool, bool);

/* Stop the RDI producer at the target completion, before logging, cache
 * sampling or sensor I2C. A coincident SOF still owes us a completion. */
static bool
cape_stop_target(vm_offset_t c, bool pending, bool front)
{
	wr(c + 0x504, 0);
	if (!cape_wait(c + 0x504, 1, 0, "RDI0 stop")) { return false; }
	if ((pending || (rd(c + 0xec) & 16)) && !cape_drain(c, pending, front, false)) { return false; }
	wr(c + 0x1400, 0);
	return cape_wait(c + 0x1400, 1, 0, "WM0 target stop") && cape_drain(c, false, front, true);
}

static bool
cape_flow(const struct cape_sensor *s, vm_offset_t c, bool *recovered)
{
	int active = 0, next = -1, held = -1;
	const char *stop = NULL;
	bool started = false, ok = true, changed = false;
	uint32_t prior = 0, hash = 0, bad = 0, done = 0, seen = 0;
	uint32_t first_complete = 0, first_bus = 0, first_addr = 0, samples = 0;
	uint64_t last = darwin_ms(), poll = last, gap = 0;
	*recovered = false;
	lck_mtx_lock(&darwin_lock);
	darwin_streaming = level == 5;
	darwin_wanted = false;
	darwin_last_read = last;
	place[0].state = PLACE_WRITING;
	lck_mtx_unlock(&darwin_lock);
	while (!cape_abort) {
		uint64_t now = darwin_ms();
		bool finish = false;
		if (now - poll > gap) { gap = now - poll; }
		poll = now;
		if (level == 5 && !stop) {
			lck_mtx_lock(&darwin_lock);
			if (darwin_switch_to) { stop = "switch"; }
			else if (cape_closing || !darwin_open) { stop = "close"; }
			else if (now > darwin_last_read + IDLE_MS && !darwin_readers) { stop = "idle"; }
			lck_mtx_unlock(&darwin_lock);
			/* Finish an in-flight frame at DONE. Otherwise stop in the gap. */
			if (stop && !started) {
				ok = cape_stop_target(c, false, s->front);
				if (!ok || !done) { break; }
				finish = true;
				goto review;
			}
		}
		uint32_t path = rd(c + 0xec), rx = rd(c + 0x9c);
		uint32_t bus = rd(c + 0x1228), top = rd(c + 0x1020);
		uint32_t complete = rd(c + 0x8c);
		uint32_t consumed = (complete & CAPE_CSID_DONE) ? rd(c + 0x1470) : 0;
		bool double_sof = started && (path & 16) && !(complete & CAPE_CSID_DONE);
		bool timeout = now - last > MAX(FRAME_TIMEOUT_MS, 2ull * darwin_longest_lines * darwin_line_ns / 1000000);
		cape_ack(c, complete, bus, top, path, rx);
		if ((bus & CAPE_BUS_ERRORS) || (path & 0x10086004) ||
		    (rx & (s->front ? 0x1fff800 : 0x1bff800)) ||
		    (cape_sr(cape_map.cb + SMMU_CB_FSR) & SMMU_FSR_ALL)) {
			say("cam8475: fault bus=%#x top=%#x rx=%#x path=%#x fsr=%#x\n", bus, top, rx, path,
			    cape_sr(cape_map.cb + SMMU_CB_FSR));
			ok = false;
			break;
		}
		if (double_sof || timeout) {
			/* Lost timing is never a good frame. Require the last observed
			 * SOF to retire at its expected address before allowing cleanup. */
			bool pending = (path & 16) || (started && !(complete & CAPE_CSID_DONE));
			int target = started && (path & 16) ? next : active;
			uint32_t before = rd(c + 0x1470), cfg = rd(c + 0x1400);
			bool valid = !(complete & CAPE_CSID_DONE) || (started && consumed == cape_iova(active));
			uint32_t ccif = rd(c + 0x1264), overflow = rd(c + 0x1268), size = rd(c + 0x1270);
			uint32_t fsr = cape_sr(cape_map.cb + SMMU_CB_FSR), bus1 = rd(c + 0x122c), csid_top = rd(c + 0x7c);
			valid &= !ccif && !overflow && !size && !(fsr & SMMU_FSR_ALL);
			bool quiet = cape_stop_target(c, pending, s->front);
			uint32_t after = rd(c + 0x1470), expected = target >= 0 ? cape_iova(target) : 0;
			*recovered = quiet && valid && (cfg & 1) &&
			    (!pending || (target >= 0 && after == expected));
			for (unsigned i = 0; *recovered && i < RING; i++) {
				if (!cape_sample(i, NULL)) {
					*recovered = false;
					say("cam8475: invalid recovery guard slot=%u\n", i);
				}
			}
			say("cam8475: WM0 %s done=%u csid_done=%#x bus0=%#x top=%#x path=%#x consumed_addr=%#x wm0_cfg=%#x pending=%u recovered=%u\n",
			    double_sof ? "double SOF" : "timeout", done, complete, bus, top, path, before, cfg, pending, *recovered);
			say("cam8475: WM0 after=%#x expected=%#x csid_top=%#x bus1=%#x smmu_fsr=%#x ccif=%#x overflow=%#x size=%#x\n",
			    after, expected, csid_top, bus1, fsr, ccif, overflow, size);
			ok = false;
			break;
		}
		if (complete & CAPE_CSID_DONE) {
			uint32_t addr = consumed;
			if (!started || addr != cape_iova(active) || rd(c + 0x1264) || rd(c + 0x1268) ||
			    rd(c + 0x1270) || rd(c + 0x248) || rd(c + 0x244)) {
				say("cam8475: bad WM0 done addr=%#x expected=%#x ccif=%#x overflow=%#x size=%#x\n",
				    addr, cape_iova(active), rd(c + 0x1264), rd(c + 0x1268), rd(c + 0x1270));
				ok = false;
				break;
			}
			finish = stop || (level == 4 && done + 1 == cape_count);
			if (finish && !cape_stop_target(c, (path & 16) != 0, s->front)) {
				say("cam8475: WM0 target stop failed path=%#x bus=%#x size=%#x\n",
				    rd(c + 0xec), rd(c + 0x1228), rd(c + 0x1270));
				ok = false;
				break;
			}
			if (!done) {
				first_complete = complete;
				first_bus = bus;
				first_addr = addr;
			}
			seen |= 1u << active;
			started = false;
			last = now;
			done++;
			lck_mtx_lock(&darwin_lock);
			darwin_frames_done++;
			if (darwin_next.from && darwin_frames_done >= darwin_next.from) {
				darwin_now = darwin_next;
				darwin_next.from = 0;
				darwin_longest_lines = darwin_now.frame_lines;
			}
			if (held >= 0 && level == 5) {
				place[held].state = PLACE_READY;
				wakeup(&darwin_frames_done);
			}
			held = -1;
			if (next >= 0 && place_written(active, next)) {
				place[active].state = PLACE_WRITING;
				held = active;
				active = next;
				next = -1;
				place[active].state = PLACE_WRITING;
			}
			lck_mtx_unlock(&darwin_lock);
		}
		if (!finish && (path & 16)) {
			started = true;
			lck_mtx_lock(&darwin_lock);
			next = cape_queue(active, &held);
			lck_mtx_unlock(&darwin_lock);
			if (next >= 0) {
				wr(c + 0x1404, cape_iova(next));
				wr(c + 0x1408, ring_frame_bytes);
				wr(c + 0x18, 0x100010); /* CSID RDI0 RUP + AUP */
			}
		}
review:
		/* DONE may precede SOF by a poll or arrive with it. Review only
		 * after RUP/AUP, or after the target stop. Never read a held
		 * buffer that cape_queue recycled under reader pressure. */
		if (done && (finish || (path & 16))) {
			bool sample = done <= 3 || !(done % (level == 4 ? 15 : 60)) || (level == 4 && finish);
			if ((level == 4 && held < 0) || (held >= 0 && !cape_sample(held, sample ? &hash : NULL))) {
				say("cam8475: invalid RAW10 payload or guard slot=%d\n", held);
				ok = false;
				break;
			}
			if (held >= 0 && sample) {
				if (samples && prior != hash) { changed = true; }
				prior = hash;
				samples++;
			}
			if (done == 1) {
				say("cam8475: WM0 first csid_done=%#x bus0=%#x consumed_addr=%#x\n",
				    first_complete, first_bus, first_addr);
			}
			if (done == 1 || !(done % 60)) {
				say("cam8475: %s done=%u addr=%#x hash=%#x changed=%u\n", s->name, done,
				    held >= 0 ? cape_iova(held) : 0, held >= 0 ? hash : 0, changed);
			}
			if (finish) { break; }
			if (level == 5 && !cape_control(s, false)) { ok = false; break; }
		}
		sleep_us(200);
	}
	if (stop) {
		say("cam8475: live stop reason=%s stopped=%u\n", stop, ok && !cape_abort);
	}
	say("cam8475: WM0 samples=%u frames=%u max_poll_gap_ms=%llu\n", samples, done, (unsigned long long)gap);
	if (level == 4 && (done != cape_count || (done > 1 && !changed))) { ok = false; }
	if (rd(c + 0x248) || rd(c + 0x244)) { ok = false; }
	if (level == 4 && done >= 3 && seen != 7) { ok = false; }
	if (!ok || cape_abort) { bad++; }
	lck_mtx_lock(&darwin_lock);
	darwin_streaming = false;
	cape_closing = false;
	for (unsigned i = 0; i < RING; i++) {
		if (place[i].state != PLACE_READING) { place[i].state = PLACE_FREE; }
	}
	lck_mtx_unlock(&darwin_lock);
	say("cam8475: %s DMA frames=%u changed=%u errors=%u crc=%u ecc=%u slots=%u\n",
	    s->name, done, changed, bad, rd(c + 0x248), rd(c + 0x244), seen);
	return bad == 0;
}

/* After stream-off the CSID latches can span the entire I2C stop script.
 * A lone trailing DONE retires no user buffer. Require a full frame of
 * quiet, then check again with WM disabled before masking completion. */
static bool
cape_drain(vm_offset_t c, bool pending, bool front, bool disabled)
{
	uint64_t start = now_us(), last = start;
	uint64_t frame = ((uint64_t)darwin_longest_lines * darwin_line_ns + 999) / 1000;
	uint64_t quiet_us = disabled ? 1000 : frame + 1000;
	unsigned quiet = 0, sofs = 0, dones = 0;
	uint32_t path = 0, bus = 0, complete = 0, fsr = 0, rx = 0;
	uint32_t ccif = 0, overflow = 0, size = 0, crc = 0, ecc = 0;
	const char *reason = "abort";
	while (!cape_abort) {
		path = rd(c + 0xec);
		bus = rd(c + 0x1228);
		complete = rd(c + 0x8c);
		fsr = cape_sr(cape_map.cb + SMMU_CB_FSR);
		rx = rd(c + 0x9c);
		ccif = rd(c + 0x1264);
		overflow = rd(c + 0x1268);
		size = rd(c + 0x1270);
		crc = rd(c + 0x248);
		ecc = rd(c + 0x244);
		uint64_t now = now_us();
		bool sof = (path & 16) != 0, done = (complete & CAPE_CSID_DONE) != 0;
		if ((bus & 0x80000000u) && size) { reason = "image-size"; break; }
		if (bus & CAPE_BUS_ERRORS) { reason = "bus"; break; }
		if (path & 0x10086004) { reason = "path"; break; }
		if (fsr & SMMU_FSR_ALL) { reason = "smmu"; break; }
		if (rx & (front ? 0x1fff800 : 0x1bff800)) { reason = "rx"; break; }
		if (ccif || overflow || size) { reason = "wm-error"; break; }
		if (crc || ecc) { reason = "crc-ecc"; break; }
		if (disabled && (sof || done)) { reason = "late-event"; break; }
		if (now - start >= 2 * frame + 50000) {
			reason = pending ? "pending-timeout" : "activity-timeout";
			break;
		}
		if (sof) { sofs++; }
		if (done) {
			if (!pending && !sof && dones) { reason = "extra-done"; break; }
			dones++;
			/* With an older SOF outstanding, simultaneous SOF starts another frame. */
			pending = pending && sof;
		} else if (sof) {
			if (pending) { reason = "double-sof"; break; }
			pending = true;
		}
		cape_ack(c, complete, bus, 0, path, rx);
		/* EOF, RUP and non-error bus status alone do not start a frame. */
		if (pending || sof || done) {
			last = now;
			quiet = 0;
		} else if (++quiet >= 3 && now - last >= quiet_us && !cape_abort) {
			if (!disabled) {
				say("cam8475: drain quiet sof=%u done=%u elapsed_us=%llu\n",
				    sofs, dones, (unsigned long long)(now - start));
			}
			return true;
		}
		sleep_us(500);
	}
	say("cam8475: drain FAIL reason=%s disabled=%u pending=%u path=%#x bus=%#x complete=%#x fsr=%#x elapsed_us=%llu\n",
	    reason, disabled, pending, path, bus, complete, fsr, (unsigned long long)(now_us() - start));
	say("cam8475: drain rx=%#x ccif=%#x overflow=%#x size=%#x crc=%u ecc=%u sof=%u done=%u\n",
	    rx, ccif, overflow, size, crc, ecc, sofs, dones);
	return false;
}

/* Diagnostic only. Never publish or free a buffer based on these samples. */
static bool
cape_poison64(vm_offset_t a)
{
	hakios_cache_invalidate(a, a + 64);
	for (unsigned i = 0; i < 64; i++) {
		if (((volatile const uint8_t *)a)[i] != 0xa5) { return false; }
	}
	return true;
}

static bool
cape_dma_run(const struct cape_sensor *s, vm_offset_t c, unsigned phy)
{
	bool recovered = false;
	bool ok = cape_control(s, true) && cape_arm(c) && cape_route(c, phy);
	if (ok) {
		ok = CAPE_RUN(s, on) && cape_flow(s, c, &recovered);
		bool stopped = CAPE_RUN(s, off);
		say("cam8475: %s stream-off=%u\n", s->name, stopped);
		cape_cleanup_failed |= !stopped;
		ok &= stopped;
		/* Front off has no poll. Allow its last frame to drain. */
		if (s->front) { wait_ms(5 + (uint64_t)darwin_longest_lines * darwin_line_ns / 1000000); }
	}
	if (cape_wm) {
		/* Successful capture already stopped both blocks before sensor stream-off.
		 * Any new SOF/DONE or size violation now disqualifies detach. */
		bool drained = (ok || (recovered && !cape_cleanup_failed)) &&
		    cape_drain(c, false, s->front, true);
		/* Keep the DONE source visible through the post-stop samples. */
		wr(c + 0x1400, 0);
		wr(c + 0x504, 0);
		bool stopped = cape_wait(c + 0x1400, 1, 0, "WM0 stop");
		bool quiet = drained && stopped && cape_drain(c, false, s->front, true);
		wr(c + 0x90, 0);
		cape_dma_idle = quiet && !cape_abort && !(rd(c + 0x504) & 1) &&
		    !(rd(c + 0xec) & 0x10086014) && !(rd(c + 0x1228) & CAPE_BUS_ERRORS) &&
		    !(rd(c + 0x90) & CAPE_DONE_GROUPS) && !(rd(c + 0x8c) & CAPE_CSID_DONE);
		if (!cape_dma_idle && stopped) {
			/* Exclude RAW10 stride padding from the last payload sample. */
			unsigned w = darwin_mode->width;
			vm_offset_t end = ring + ring_frame_bytes - RAW10_STRIDE(w) + w * 5 / 4;
			say("cam8475: WM0 ring0 head_a5=%u tail_a5=%u guard_a5=%u\n",
			    cape_poison64(ring), cape_poison64(end - 64), cape_poison64(ring + ring_frame_bytes));
		}
		say("cam8475: WM0 drained=%u disabled=%u idle=%u\n", drained, stopped, cape_dma_idle);
		cape_cleanup_failed |= !cape_dma_idle;
		cape_wm = false;
	}
	return ok && !cape_cleanup_failed;
}

static bool
cape_session(void)
{
	const struct cape_sensor *s = &cape_sensors[hw_index];
	uint32_t saved = 0;
	bool taken = false, ok = false, clean = true;
	unsigned stride = RAW10_STRIDE(darwin_mode->width);
	if (cape_cleanup_failed || cape_map.cb || !cape_dma_idle || ring || page_tables) { return false; }
	if (!ring_alloc(stride * darwin_mode->height)) { return false; }
	for (unsigned i = 0; i < RING; i++) {
		vm_offset_t tail = ring + i * ring_place_bytes + ring_frame_bytes;
		vm_offset_t head = tail - ring_frame_bytes;
		memset((void *)head, 0xa5, ring_frame_bytes + 64);
		hakios_cache_flush(head, tail + 64);
	}
	lck_mtx_lock(&darwin_lock);
	bzero(place, sizeof(place));
	darwin_frames_done = darwin_given = darwin_writes_late = 0;
	cape_delivered = 0;
	darwin_wanted = false;
	lck_mtx_unlock(&darwin_lock);
	if (cape_tables() && cape_clocks(&saved, &taken) && cape_rx_up()) {
		if (cape_stage < 3) {
			ok = true;
		} else {
			if (cape_up(s) && cape_probe(s)) {
				cape_af_up(s);
				ok = cape_receive(s);
				cape_af_down(s);
			}
			clean = cape_down();
		}
	}
	clean &= cape_rx_down();
	if (taken && clean) {
		wr(camcc + CAPE_TOP, saved);
		clean &= cape_wait(camcc + CAPE_TOP + 4, 1u << 15, 1u << 15, "TITAN_TOP down");
	}
	if (clean && !cape_cleanup_failed && cape_dma_idle && cape_detach()) {
		ring_free();
	} else {
		/* A still reachable table or buffer must not return to the VM. */
		clean = false;
		cape_cleanup_failed = true;
		say("cam8475: DMA quarantine, ring retained\n");
	}
	ok &= clean && !cape_abort;
	say("cam8475: cam=%u %s cleanup=%s %s\n", level, s->name, clean ? "OK" : "FAILED", ok ? "PASS" : "FAIL");
	return ok;
}

static void
cape_capture(void)
{
	uint32_t slot = level == 4 ? 2 : 0, secs = level == 4 ? 45 : 0;
	(void)PE_parse_boot_argn("cam_slot", &slot, sizeof(slot));
	(void)PE_parse_boot_argn("cam_after", &secs, sizeof(secs));
	(void)PE_parse_boot_argn("cam_frames", &cape_count, sizeof(cape_count));
	if (level == 5) { cape_bank = 7; cape_stage = 3; }
	(void)PE_parse_boot_argn("cam_cb", &cape_bank, sizeof(cape_bank));
	(void)PE_parse_boot_argn("cam_smmu", &cape_stage, sizeof(cape_stage));
	(void)PE_parse_boot_argn("cam_cut", &cape_cut, sizeof(cape_cut));
	if (cape_bank < 6 || cape_bank > 73 || !cape_stage || cape_stage > 3 ||
	    (cape_bank == 6 && cape_stage != 1) || (level == 5 && cape_stage != 3) ||
	    (cape_stage == 2 ? (!cape_cut || cape_cut > 15) : cape_cut != 0)) {
		say("cam8475: require cam_cb=6..73 (6 RO only), cam_smmu=1/2/3, cam_cut=1..15 only for stage 2\n");
		return;
	}
	if (cape_stage < 3 && slot == 2) { slot = 0; }
	if (slot > 2 || secs > 3600 || !cape_count || cape_count > 3000) {
		say("cam8475: invalid capture arguments\n");
		return;
	}
	sensor_count = 2;
	for (unsigned i = 0; i < sensor_count; i++) {
		sensors[i].chip = cape_sensors[i].name;
		sensors[i].bayer = i ? 3 : 2; /* module BGGR / GBRG -> RWFRAME1 */
		sensors[i].gain_unity = 32;
		sensors[i].gain_max = 512;
	}
	cape_select(slot == 1 ? 1 : 0);
	if (level == 5) {
		camdev_make();
		if (!camdev_made) { give_up("cannot create camera node"); return; }
		say("cam8475: /dev/hakios-camera ready ring=3 mode=1 back=0 front=1\n");
	}
	say("cam8475: cam=%u capture slot=%u after=%u count=%u\n", level, slot, secs, cape_count);
	if (secs) { wait_ms(secs * 1000); }
	if (cape_abort || !cape_prepare()) { give_up("Cape resources"); return; }
	if (level == 4) {
		for (unsigned i = 0; i < sensor_count; i++) {
			if (slot != 2 && slot != i) { continue; }
			cape_select(i);
			if (!cape_session()) { return; }
		}
		say("cam8475: cam=4 complete PASS\n");
		return;
	}
	while (!broken && !cape_abort) {
		lck_mtx_lock(&darwin_lock);
		while (!cape_abort && !darwin_switch_to && !(darwin_open && darwin_wanted)) {
			(void)msleep(DARWIN_OPEN_CHANNEL, &darwin_lock, PZERO, "cape-idle", NULL);
		}
		if (darwin_switch_to) {
			cape_select(darwin_switch_to - 1);
			darwin_switch_to = 0;
			say("cam8475: switch sensor=%u mode=1\n", hw_index);
		}
		bool run = darwin_open && darwin_wanted && !cape_abort;
		lck_mtx_unlock(&darwin_lock);
		if (run && !cape_session()) {
			lck_mtx_lock(&darwin_lock);
			if (cape_cleanup_failed) {
				give_up("Cape session");
			} else {
				say("cam8475: live session recovered cleanly, keeping /dev/hakios-camera alive\n");
			}
			wakeup(&darwin_frames_done);
			lck_mtx_unlock(&darwin_lock);
		}
	}
}
