/* liuqin / Cape, cam=1..5. Included once by camera.c.
 * Source: liuqin DTBO #7 + QTI V3.4.0 module tables (sensorDriverData).
 * Fixed GPIO-I2C pairs verified with both sensor IDs on liuqin. */
#include "rpmh.h"

struct cape_sensor {
	const char *name;
	unsigned reset, analog, digital, mclk, pin, cmd, branch;
	unsigned sda, scl;
	uint16_t reg, id;
	bool front;
};

static const struct cape_sensor cape_sensors[] = {
	{ "S5KJN1", 126, 52, 85, 2, 102, 0x15038, 0x15050, 112, 113, 0, 0x38e1, false },
	{ "IMX596", 127, 119, 74, 5, 105, 0x1508c, 0x150a4, 110, 111, 0x16, 0x0596, true },
};

#define CAPE_TOP 0x131dc
#define CAPE_AHB 0x36004
#define CAPE_XO  0x36020
#define CAPE_CFG_MASK 0x371fu /* mode, source and HID */
#define CAPE_GPIO_MASK 0x3ffu

struct cape_pin {
	unsigned n;
	uint32_t cfg, io;
};
struct cape_state {
	const struct cape_sensor *s;
	struct cape_pin reset, analog, digital, mclk;
	uint32_t old_cfg;
	bool cfg_changed, gated, vio, dig, ana, pins;
};
static struct cape_state cape;
static uint32_t cape_l1;
static uint32_t cape_l7;
static bool cape_vaf_on;
static volatile bool cape_abort;

/* cam=2 runs only on cape_thread. Do not sleep in the panic path, in
 * SMMU critical sections or between GPIO-I2C edges. A console marker and
 * delay give the USB worker time to run, not a host acknowledgement. */
static uint32_t cape_step = 1, cape_limit = 13, cape_scan;
static unsigned cape_seq;
static vm_offset_t cape_diag_phy[2], cape_diag_csid;

static void
cape_mark(const char *stage, unsigned index, unsigned offset)
{
	if (level != 2 || leaving || cape_abort) { return; }
	say("cam8475: D%u step=%u %s i=%u off=0x%x\n", ++cape_seq, cape_step, stage, index, offset);
	wait_ms(50);
}

static unsigned
cape_before(vm_offset_t a, const char *op, uint32_t v, const char *file, unsigned line)
{
	if (level != 2 || leaving || cape_abort) { return 0; }
	const char *block;
	unsigned off, base;
	if (a - camcc < 0x20000) {
		block = "CAMCC"; base = 0x0ade0000; off = a - camcc;
	} else if (a - gcc < 0x40000) {
		block = "GCC"; base = GCC_PHYS; off = a - gcc;
	} else if (cape_diag_csid && a - cape_diag_csid < 0xa00) {
		block = "CSID0"; base = 0x0acc6000; off = a - cape_diag_csid;
	} else if (cape_diag_phy[0] && a - cape_diag_phy[0] < 0x2000) {
		block = "PHY3"; base = 0x0acea000; off = a - cape_diag_phy[0];
	} else if (cape_diag_phy[1] && a - cape_diag_phy[1] < 0x2000) {
		block = "PHY2"; base = 0x0ace8000; off = a - cape_diag_phy[1];
	} else {
		return 0; /* TLMM */
	}
	unsigned seq = ++cape_seq;
	say("cam8475: D%u PRE %s %s off=0x%x pa=0x%x arg=%#x %s L%u\n",
	    seq, op, block, off, base + off, v, file, line);
	wait_ms(50);
	return seq;
}

static void
cape_after(unsigned seq, uint32_t v)
{
	if (!seq) { return; }
	__asm__ volatile("dsb sy" ::: "memory");
	say("cam8475: D%u POST raw=%#x\n", seq, v);
}

static uint32_t
cape_diag_read(vm_offset_t a, const char *file, unsigned line)
{
	unsigned seq = cape_before(a, "R", 0, file, line);
	uint32_t v = rd(a);
	cape_after(seq, v);
	return v;
}

static void
cape_diag_write(vm_offset_t a, uint32_t v, const char *file, unsigned line)
{
	unsigned seq = cape_before(a, "W", v, file, line);
	wr(a, v);
	cape_after(seq, v); /* write issued and barrier completed; not a readback */
}

#define CAPE_RD(a) cape_diag_read((a), __FILE_NAME__, __LINE__)
#define CAPE_WR(a, v) cape_diag_write((a), (v), __FILE_NAME__, __LINE__)
#define cape_wait(a, m, v, w) cape_poll((a), (m), (v), (w), __FILE_NAME__, __LINE__)

static bool
cape_poll(vm_offset_t addr, uint32_t mask, uint32_t want, const char *what, const char *file, unsigned line)
{
	unsigned seq = cape_before(addr, "POLL", mask, file, line);
	uint32_t v = 0;
	for (unsigned i = 0; i < 2000; ++i) {
		v = rd(addr);
		if (v != ~0u && (v & mask) == want) {
			cape_after(seq, v);
			return true;
		}
		spin_us(1);
	}
	cape_after(seq, v);
	say("cam8475: timeout %s raw=%#x mask=%#x want=%#x\n", what, v, mask, want);
	return false;
}

static bool
cape_vote(const char *name, uint32_t addr, uint32_t value)
{
	if (!addr || leaving || (cape_abort && !(addr == cape_l1 + 4 && value == 0))) {
		return false;
	}
	if (level == 2) {
		say("cam8475: RPMh PRE %s addr=%#x data=%u\n", name, addr, value);
		cape_mark("RPMH_SEND", 0, addr);
	}
	const char *why = hakios_rpmh_send_shared(rsc, RSC_TCS_BASE, &addr, &value, 1, false);
	say("cam8475: RPMh %s addr=%#x data=%u %s\n", name, addr, value, why ? why : "done");
	cape_mark("RPMH_RETURN", 0, addr);
	return why == NULL;
}

/* Only this function can disable a VRM. Never use it for a shared supply. */
static bool
cape_io(bool on)
{
	if (on) {
		if (!cape_vote("ldoc1 mV", cape_l1, 1800)) {
			return false;
		}
		cape.vio = true; /* a timed-out enable may have reached the PMIC */
	}
	bool ok = cape_vote("ldoc1 enable", cape_l1 + 4, on ? 1 : 0);
	if (!on && ok) {
		cape.vio = false;
	}
	return ok;
}

static bool
cape_vaf(bool on)
{
	if (!cape_l7) {
		return false;
	}
	if (on) {
		if (!cape_vote("ldoc7 mode", cape_l7 + 8, 7) || !cape_vote("ldoc7 mV", cape_l7, 3100)) {
			return false;
		}
		cape_vaf_on = true;
	}
	bool ok = cape_vote("ldoc7 enable", cape_l7 + 4, on ? 1 : 0);
	if (!on && ok) {
		cape_vaf_on = false;
	}
	return ok;
}

static bool
cape_shared(void)
{
	/* Treat types 12 and 6 as one pair, without assuming their individual
	 * enumeration. Same mV and VRM mode as liuqin_wifi_pcie.c. No release. */
	const char *names[] = { "smpc1", "smpb12" };
	const uint32_t mv[] = { 1900, 1350 };
	for (unsigned i = 0; i < 2; i++) {
		uint32_t a = hakios_cmd_db_address(cmd_db, CMD_DB_SIZE, names[i]);
		if (!a || a == cape_l1 || !cape_vote(names[i], a + 8, 7) ||
		    !cape_vote(names[i], a, mv[i]) || !cape_vote(names[i], a + 4, 1)) {
			say("cam8475: failed shared vote %s\n", names[i]);
			return false;
		}
	}
	return true;
}

static void
cape_save(struct cape_pin *p, unsigned n)
{
	p->n = n;
	p->cfg = rd(GPIO_CFG(n));
	p->io = rd(GPIO_IO(n)) & 2u;
}

static void
cape_restore(const struct cape_pin *p)
{
	wr(GPIO_IO(p->n), p->io);
	wr(GPIO_CFG(p->n), p->cfg);
}

static bool
cape_output(const struct cape_pin *p, bool high)
{
	uint32_t value = high ? 2u : 0u;
	wr(GPIO_IO(p->n), value);
	wr(GPIO_CFG(p->n), (p->cfg & ~CAPE_GPIO_MASK) | CFG_OUTPUT);
	spin_us(2);
	bool ok = (rd(GPIO_CFG(p->n)) & CAPE_GPIO_MASK) == CFG_OUTPUT &&
	    (rd(GPIO_IO(p->n)) & 2u) == value;
	say("cam8475: gpio%u=%u %s\n", p->n, high, ok ? "latched" : "FAILED");
	return ok;
}

/* camcc-waipio.ko + camcc-sm8450.c. The 19.2 MHz entry uses BI_TCXO
 * (mux 0), divider 1 (HID 1), no M/N. Leave all PLLs unchanged. */
static bool
cape_update(unsigned cmd, uint32_t cfg)
{
	CAPE_WR(camcc + cmd + 4, cfg);
	CAPE_WR(camcc + cmd, CAPE_RD(camcc + cmd) | 1u);
	return cape_wait(camcc + cmd, 1, 0, "RCG_UPDATE") &&
	    cape_wait(camcc + cmd + 4, CAPE_CFG_MASK, cfg & CAPE_CFG_MASK, "RCG_CFG");
}

static bool
cape_mclk_on(void)
{
	const struct cape_sensor *s = cape.s;
	vm_offset_t cb = camcc + s->branch;
	if ((CAPE_RD(cb) & 1) || (CAPE_RD(camcc + s->cmd) & 1)) {
		say("cam8475: MCLK%u owned or updating\n", s->mclk);
		return false;
	}
	cape.old_cfg = CAPE_RD(camcc + s->cmd + 4);
	if (cape.old_cfg == ~0u) {
		return false;
	}
	cape.cfg_changed = true;
	if (!cape_update(s->cmd, (cape.old_cfg & ~CAPE_CFG_MASK) | 1u)) {
		return false;
	}
	cape.gated = true;
	CAPE_WR(cb, CAPE_RD(cb) | 1u);
	if (!cape_wait(cb, 0x80000001u, 1, "MCLK_CBCR") ||
	    !cape_wait(camcc + s->cmd, 1u << 31, 0, "MCLK root")) {
		return false;
	}
	uint32_t mux = CFG_FUNCTION(1) | CFG_DRIVE_MA(4);
	CAPE_WR(GPIO_CFG(s->pin), (cape.mclk.cfg & ~CAPE_GPIO_MASK) | mux);
	if (!cape_wait(GPIO_CFG(s->pin), CAPE_GPIO_MASK, mux, "MCLK mux")) {
		return false;
	}
	say("cam8475: %s MCLK%u gpio%u TCXO=19200000 cfg=%#x cbcr=%#x\n",
	    s->name, s->mclk, s->pin, CAPE_RD(camcc + s->cmd + 4), CAPE_RD(cb));
	return true;
}

static bool
cape_down(void)
{
	const struct cape_sensor *s = cape.s;
	bool ok = true;
	if (!cape.pins) {
		return true;
	}
	if (cape.gated) {
		vm_offset_t cb = camcc + s->branch;
		CAPE_WR(cb, CAPE_RD(cb) & ~1u);
		ok &= cape_wait(cb, 1, 0, "MCLK disable");
		if (s->front) {
			spin_us(1000);
		}
	}
	cape_restore(&cape.mclk);
	if (cape.cfg_changed && ok && !(CAPE_RD(camcc + s->cmd) & 1)) {
		ok &= cape_update(s->cmd, cape.old_cfg);
	} else if (cape.cfg_changed) {
		ok = false;
	}
	ok &= cape_output(&cape.reset, false);
	spin_us(1000);
	/* Reverse only completed/attempted private steps. Never release shared votes. */
	if (cape.ana) {
		ok &= cape_output(&cape.analog, false);
		spin_us(s->front ? 100 : 2000);
	}
	if (s->front && cape.vio) {
		ok &= cape_io(false);
	}
	if (cape.dig) {
		ok &= cape_output(&cape.digital, false);
		spin_us(100);
	}
	if (!s->front && cape.vio) {
		ok &= cape_io(false);
	}
	cape_restore(&cape.analog);
	cape_restore(&cape.digital);
	cape_restore(&cape.reset);
	cape.pins = false;
	spin_us(1000);
	say("cam8475: %s power-down %s shared retained\n", s->name, ok ? "OK" : "FAILED");
	return ok;
}

static bool
cape_up(const struct cape_sensor *s)
{
	cape = (struct cape_state){ .s = s };
	cape_save(&cape.reset, s->reset);
	cape_save(&cape.digital, s->digital);
	cape_save(&cape.analog, s->analog);
	cape_save(&cape.mclk, s->pin);
	if ((cape.analog.io && (cape.analog.cfg & CFG_OUTPUT)) ||
	    (cape.digital.io && (cape.digital.cfg & CFG_OUTPUT)) ||
	    (cape.reset.io && (cape.reset.cfg & CFG_OUTPUT)) ||
	    ((cape.analog.cfg | cape.digital.cfg | cape.reset.cfg) & 0x3c) ||
	    ((cape.mclk.cfg & 0x3c) && (cape.mclk.cfg & 0x3c) != CFG_FUNCTION(1)) ||
	    (CAPE_RD(camcc + s->branch) & 1)) {
		say("cam8475: %s pins or clock already in use\n", s->name);
		return false;
	}
	if (!cape_shared()) {
		return false;
	}
	wait_ms(s->front ? 1 : 2);
	cape.pins = true;
	if (!cape_output(&cape.reset, false)) {
		return false;
	}
	if (!s->front) {
		wait_ms(1);
		if (!cape_io(true)) {
			return false;
		}
	}
	cape.dig = true;
	if (!cape_output(&cape.digital, true)) {
		return false;
	}
	spin_us(100);
	if (s->front && !cape_io(true)) {
		return false;
	}
	cape.ana = true;
	if (!cape_output(&cape.analog, true)) {
		return false;
	}
	spin_us(100);
	wait_ms(s->front ? 2 : 1);
	if (cape_abort || !cape_output(&cape.reset, true)) {
		return false;
	}
	if (!s->front) {
		wait_ms(1);
	}
	if (cape_abort || !cape_mclk_on()) {
		return false;
	}
	wait_ms(s->front ? 11 : 12);
	return true;
}

/* Use open drain only. Preserve EGPIO ownership on every edge (208/209)
 * and distinguish a stuck clock from an address NACK. Never issue a
 * register data write or an unwedge train on an unidentified bus. */
struct cape_bus {
	struct cape_pin data, clock;
	bool fault;
};

static void
cape_line(struct cape_pin *p, bool release)
{
	uint32_t cfg = (p->cfg & ~CAPE_GPIO_MASK) | CFG_PULL_UP;
	if (p->cfg & (1u << 11)) {
		cfg |= 1u << 12;
	}
	wr(GPIO_CFG(p->n), cfg | (release ? 0 : CFG_OUTPUT));
}

static void
cape_high(struct cape_bus *b)
{
	cape_line(&b->clock, true);
	for (unsigned i = 0; i < 100; ++i) {
		i2c_gpio_half_bit();
		if (i2c_gpio_level(b->clock.n)) {
			return;
		}
	}
	b->fault = true;
}

static void
cape_start(struct cape_bus *b)
{
	cape_line(&b->data, true);
	i2c_gpio_half_bit();
	cape_high(b);
	if (!i2c_gpio_level(b->data.n) || b->fault) {
		b->fault = true;
		return;
	}
	cape_line(&b->data, false);
	i2c_gpio_half_bit();
	cape_line(&b->clock, false);
	i2c_gpio_half_bit();
}

static unsigned
cape_bit(struct cape_bus *b, bool out)
{
	if (b->fault) {
		return 1;
	}
	cape_line(&b->data, out);
	i2c_gpio_half_bit();
	cape_high(b);
	unsigned v = i2c_gpio_level(b->data.n);
	cape_line(&b->clock, false);
	i2c_gpio_half_bit();
	return v;
}

static bool
cape_byte(struct cape_bus *b, uint8_t v)
{
	for (unsigned mask = 128; mask; mask >>= 1) {
		cape_bit(b, (v & mask) != 0);
	}
	return !cape_bit(b, true) && !b->fault;
}

enum cape_result { CAPE_NACK, CAPE_BAD_BUS, CAPE_BAD_ID, CAPE_MATCH };

static enum cape_result
cape_transfer(const struct cape_sensor *s, uint16_t reg, unsigned bytes, bool readback, uint16_t *id)
{
	unsigned sda = s->sda, scl = s->scl;
	struct cape_bus b = {0};
	enum cape_result result = CAPE_BAD_BUS;
	cape_save(&b.data, sda);
	cape_save(&b.clock, scl);
	if (((b.data.cfg & CFG_OUTPUT) && !(b.data.cfg & 0x3c)) ||
	    ((b.clock.cfg & CFG_OUTPUT) && !(b.clock.cfg & 0x3c))) {
		return CAPE_BAD_BUS;
	}
	cape_line(&b.data, true);
	cape_line(&b.clock, true);
	wr(GPIO_IO(sda), 0);
	wr(GPIO_IO(scl), 0);
	i2c_gpio_half_bit();
	if (!i2c_gpio_level(sda) || !i2c_gpio_level(scl)) {
		goto restore;
	}
	cape_start(&b);
	if (!cape_byte(&b, 0x20)) {
		result = CAPE_NACK;
	} else if (cape_byte(&b, reg >> 8) && cape_byte(&b, reg & 255)) {
		if (!readback) {
			if ((bytes == 1 || cape_byte(&b, *id >> 8)) && cape_byte(&b, *id & 255)) {
				result = CAPE_MATCH;
			}
			goto stop;
		}
		cape_start(&b);
		if (cape_byte(&b, 0x21)) {
			uint16_t v = 0;
			for (unsigned byte = 0; byte < bytes; byte++) {
				for (unsigned bit = 0; bit < 8; bit++) {
					v = (uint16_t)((v << 1) | cape_bit(&b, true));
				}
				cape_bit(&b, byte + 1 == bytes);
			}
			*id = v;
			result = CAPE_MATCH;
		}
	}
stop:
	cape_line(&b.data, false);
	i2c_gpio_half_bit();
	cape_high(&b);
	cape_line(&b.data, true);
	i2c_gpio_half_bit();
	if (b.fault || !i2c_gpio_level(sda) || !i2c_gpio_level(scl)) {
		result = CAPE_BAD_BUS;
	}
restore:
	cape_restore(&b.data);
	cape_restore(&b.clock);
	return result;
}

static bool
cape_af_write(const struct cape_sensor *s, uint8_t reg, uint16_t val)
{
	unsigned sda = s->sda, scl = s->scl;
	struct cape_bus b = {0};
	bool ok = false;
	cape_save(&b.data, sda);
	cape_save(&b.clock, scl);
	if (((b.data.cfg & CFG_OUTPUT) && !(b.data.cfg & 0x3c)) ||
	    ((b.clock.cfg & CFG_OUTPUT) && !(b.clock.cfg & 0x3c))) {
		return false;
	}
	cape_line(&b.data, true);
	cape_line(&b.clock, true);
	wr(GPIO_IO(sda), 0);
	wr(GPIO_IO(scl), 0);
	i2c_gpio_half_bit();
	if (!i2c_gpio_level(sda) || !i2c_gpio_level(scl)) {
		goto restore;
	}
	cape_start(&b);
	if (cape_byte(&b, 0x18) && cape_byte(&b, reg)) {
		if (reg == 0x03) {
			ok = cape_byte(&b, (uint8_t)((val >> 8) & 3)) && cape_byte(&b, (uint8_t)(val & 255));
		} else {
			ok = cape_byte(&b, (uint8_t)(val & 255));
		}
	}
	cape_line(&b.data, false);
	i2c_gpio_half_bit();
	cape_high(&b);
	cape_line(&b.data, true);
	i2c_gpio_half_bit();
	if (b.fault || !i2c_gpio_level(sda) || !i2c_gpio_level(scl)) {
		ok = false;
	}
restore:
	cape_restore(&b.data);
	cape_restore(&b.clock);
	return ok;
}

static bool
cape_probe(const struct cape_sensor *s)
{
	uint16_t id = 0;
	enum cape_result result = cape_transfer(s, s->reg, 2, true, &id);
	if (result == CAPE_MATCH && id != s->id) {
		result = CAPE_BAD_ID;
	}
	say("cam8475: %s A SDA=%u SCL=%u addr=0x10 reg=0x%04x id=0x%04x expected=0x%04x %s\n",
	    s->name, s->sda, s->scl, s->reg, id, s->id,
	    result == CAPE_NACK ? "NACK" : result == CAPE_MATCH ? "MATCH" :
	    result == CAPE_BAD_ID ? "ID_MISMATCH" : "BUS_ERROR");
	return result == CAPE_MATCH;
}

#include "camera_cape_rx.h"

static bool
cape_clocks(uint32_t *saved, bool *taken)
{
	/* GCC camera AHB and XO are critical clocks on SM8450/8475. Keep enabled. */
	const unsigned gates[] = { CAPE_AHB, CAPE_XO };
	for (unsigned i = 0; i < 2; i++) {
		vm_offset_t a = gcc + gates[i];
		uint32_t v = CAPE_RD(a);
		if (v == ~0u) {
			return false;
		}
		CAPE_WR(a, v | 1u);
		if (!cape_wait(a, 0x80000001u, 1, "GCC camera")) {
			return false;
		}
	}
	/* cape-camcc probe, camcc-waipio.ko +0xb3c: permanent GDSC clock. */
	if (level >= 2) {
		vm_offset_t clk = camcc + 0x1320c;
		uint32_t before = CAPE_RD(clk);
		if (before == ~0u) { return false; }
		CAPE_WR(clk, before | 1u);
		spin_us(10);
		say("cam8475: GDSC_CLK off=0x1320c before=%#x after=%#x\n", before, CAPE_RD(clk));
		if (!cape_wait(clk, 1, 1, "GDSC_CLK off=0x1320c")) { return false; }
	}
	*saved = CAPE_RD(camcc + CAPE_TOP);
	if (*saved == ~0u) {
		return false;
	}
	if (*saved & 1u) {
		/* Wait fields 2/2/15, software collapse cleared. */
		*taken = true;
		CAPE_WR(camcc + CAPE_TOP, (*saved & ~0xfff001u) | 0x22f000u);
	}
	if (!cape_wait(camcc + CAPE_TOP + 4, 1u << 16, 1u << 16, "TITAN_TOP up")) {
		return false;
	}
	if (*taken) {
		CAPE_WR(camcc + CAPE_TOP, CAPE_RD(camcc + CAPE_TOP) | (1u << 11));
	}
	say("cam8475: TITAN_TOP gdsc=%#x cfg=%#x\n", CAPE_RD(camcc + CAPE_TOP), CAPE_RD(camcc + CAPE_TOP + 4));
	return true;
}

static bool
cape_prepare(void)
{
	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	gcc = ml_io_map(GCC_PHYS, 0x40000);
	camcc = ml_io_map(0x0ade0000, 0x20000);
	rsc = ml_io_map(RSC_PHYS, 0x10000);
	cmd_db = (const struct cmd_db_header *)ml_io_map_unmappable(CMD_DB_PHYS, CMD_DB_SIZE, VM_WIMG_WCOMB);
	if (!tlmm || !gcc || !camcc || !rsc || !cmd_db) {
		return false;
	}
	cape_l1 = hakios_cmd_db_address(cmd_db, CMD_DB_SIZE, "ldoc1");
	cape_l7 = hakios_cmd_db_address(cmd_db, CMD_DB_SIZE, "ldoc7");
	uint32_t bob = hakios_cmd_db_address(cmd_db, CMD_DB_SIZE, "bobc1");
	uint32_t mmcx = 0;
	/* Match the Cape MMCX proxy/initial level, not the minimum voter level. */
	int idx = rail_position("mmcx.lvl", 0x180, &mmcx);
	if (!cape_l1 || !bob || idx < 0 || !mmcx) {
		say("cam8475: missing CMD-DB ldoc1=%#x bobc1=%#x mmcx=%d\n", cape_l1, bob, idx);
		return false;
	}
	/* Shared AVDD parent: keep its configured voltage, never request disable. */
	return cape_vote("mmcx.lvl", mmcx, (uint32_t)idx) && cape_vote("bobc1 enable", bob + 4, 1);
}

/* On the way back to the loader other CPUs may be stopped. No sleeping,
 * mutex acquisition or shared RPMh changes in this emergency path. */
static void
cape_dma_abort(void);

static void
cape_quiesce(void)
{
	cape_abort = true;
	if (level >= 4) { cape_dma_abort(); }
	if (cape.pins && cape.s) {
		if (cape.gated) {
			vm_offset_t cb = camcc + cape.s->branch;
			wr(cb, rd(cb) & ~1u);
		}
		wr(GPIO_IO(cape.reset.n), 0);
		spin_us(1000);
		if (cape.ana) {
			wr(GPIO_IO(cape.analog.n), 0);
		}
		if (cape.dig) {
			wr(GPIO_IO(cape.digital.n), 0);
		}
	}
}

#include "camera_cape_dma.h"

static void
cape_thread(__unused void *parameter, __unused wait_result_t result)
{
	if (level >= 4) {
		cape_capture();
		thread_terminate(current_thread());
		return;
	}
	uint32_t secs = level == 2 ? 45 : 20, saved = 0;
	unsigned matched = 0;
	bool taken = false, clean = true;
	(void)PE_parse_boot_argn("cam_after", &secs, sizeof(secs));
	if (secs > 3600) {
		secs = 3600;
	}
	uint32_t slot = level == 2 ? 0 : 2;
	if (level == 2) {
		(void)PE_parse_boot_argn("cam_step", &cape_step, sizeof(cape_step));
		(void)PE_parse_boot_argn("cam_gates", &cape_limit, sizeof(cape_limit));
		(void)PE_parse_boot_argn("cam_scan", &cape_scan, sizeof(cape_scan));
	}
	if (level >= 2) {
		(void)PE_parse_boot_argn("cam_slot", &slot, sizeof(slot));
		say("cam8475: cam=%u liuqin after=%us slot=%u\n", level, secs, slot);
	} else {
		say("cam8475: cam=1 liuqin after=%us ID only\n", secs);
	}
	if (level == 2 && (slot > 2 || cape_step > 5 || !cape_limit || cape_limit > 13 ||
	    (cape_step != 1 && cape_limit != 13) || cape_scan > 1 || (cape_scan && cape_step != 2))) {
		say("cam8475: invalid diagnostic arguments FAIL\n");
		thread_terminate(current_thread());
		return;
	}
	wait_ms(secs * 1000);
	bool passed = false;
	if (level == 2) {
		say("cam8475: DIAG step=%u gates=%u slot=%u scan=%u\n", cape_step, cape_limit, slot, cape_scan);
		cape_mark("START", 0, 0);
	}
	if (slot <= 2 && !cape_abort && cape_prepare() && cape_clocks(&saved, &taken) &&
	    (level == 1 || cape_rx_up())) {
		if (level == 2 && cape_step < 5) {
			passed = cape_isolate(slot);
		} else {
			for (unsigned i = 0; i < 2 && !cape_abort; i++) {
				if (slot != 2 && slot != i) { continue; }
				const struct cape_sensor *s = &cape_sensors[i];
				bool up = cape_up(s);
				if (up && cape_probe(s) && (level == 1 || cape_receive(s))) {
					matched++;
				}
				clean = cape_down();
				if (!clean || !up || (level >= 2 && matched != (slot == 2 ? i + 1 : 1))) {
					say("cam8475: %s abort up=%u cleanup=%u\n", s->name, up, clean);
					break;
				}
			}
		}
	}
	if (level >= 2) {
		cape_mark("CLEANUP", 0, 0);
		clean &= cape_rx_down();
		clean &= !cape_cleanup_failed;
	}
	if (taken && (level == 1 || clean)) {
		CAPE_WR(camcc + CAPE_TOP, saved);
		clean &= cape_wait(camcc + CAPE_TOP + 4, 1u << 15, 1u << 15, "TITAN_TOP down");
	}
	if (level == 2) {
		if (cape_step == 5) { passed = matched == (slot == 2 ? 2u : 1u); }
		say("cam8475: DIAG step=%u sensors=%u cleanup=%s %s\n", cape_step, matched,
		    clean ? "OK" : "FAILED", passed && clean && !cape_abort ? "PASS" : "FAIL");
		wait_ms(50);
	} else if (level >= 2) {
		unsigned want = slot == 2 ? 2 : 1;
		say("cam8475: cam=%u done verified=%u/%u cleanup=%s %s\n", level, matched, want,
		    clean ? "OK" : "FAILED", matched == want && clean && !cape_abort ? "PASS" : "FAIL");
	} else {
		say("cam8475: done matched=%u/2 cleanup=%s %s\n", matched, clean ? "OK" : "FAILED",
	    matched == 2 && clean && !cape_abort ? "PASS" : "FAIL");
	}
	thread_terminate(current_thread());
}
