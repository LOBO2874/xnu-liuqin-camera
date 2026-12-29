/* liuqin, cam=2..3 diagnostics and cam=4..5 DMA. IRQ status polled. */
#define CAPE_N(a) (sizeof(a) / sizeof((a)[0]))
struct cape_op { uint16_t reg, val; uint8_t bytes, op; uint32_t delay; };
struct cape_lane { uint16_t off, val, delay, skew; };
#include "camera_mode1.h"

/* Keep trap-visible base and data in registers (as in liuqin_wifi_pcie). */
static __attribute__((noinline)) uint32_t
cape_sr(vm_offset_t addr)
{
	uint32_t v;
	__asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(addr) : "memory");
	return v;
}

static __attribute__((noinline)) void
cape_sw(vm_offset_t addr, uint32_t v)
{
	__asm__ volatile("str %w0, [%1]\n dsb sy" :: "r"(v), "r"(addr) : "memory");
}

static unsigned cape_stage, cape_cut;

/* Stage 2 only. Keep the sleepable allocator mutex across the transaction:
 * an incomplete CB has no valid SMR to reserve it. Never sleep in DMA. */
static void
cape_diag_pause(void)
{
	if (cape_stage == 2) { wait_ms(50); }
}

static bool
cape_sync(vm_offset_t cb, unsigned bank)
{
	say("cam8475: TLB PRE TLBIASID CB=%u\n", bank);
	cape_diag_pause();
	cape_sw(cb + SMMU_CB_TLBIASID, bank);
	say("cam8475: TLB POST TLBIASID PRE TLBSYNC\n");
	cape_diag_pause();
	cape_sw(cb + SMMU_CB_TLBSYNC, 1);
	say("cam8475: TLB POST TLBSYNC PRE TLBSTATUS\n");
	cape_diag_pause();
	for (unsigned i = 0; i < 2000; i++) {
		if (!(cape_sr(cb + SMMU_CB_TLBSTATUS) & 1)) {
			say("cam8475: TLB POST TLBSTATUS idle=1\n");
			return true;
		}
		spin_us(1);
	}
	say("cam8475: TLB POST TLBSTATUS idle=0\n");
	return false;
}

/* Only cam=4/5 program a DMA translation. */
static bool cape_cleanup_failed;
/* The active SMR reserves this CB while the SMMU mutex is released.
 * Leave the spare pages between places unmapped. */
static struct cape_mapping {
	vm_offset_t cb, route, smr, addr[10];
	uint32_t bank, ctl, m, r, old[10];
	uint64_t root;
} cape_map;

static bool
cape_tables(void)
{
	if (!ring || ring_bytes > (64u << 20) || (ring_place_bytes & 4095) ||
	    kmem_alloc(kernel_map, &page_tables, ring_tables_bytes, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) { return false; }
	uint64_t *root = (void *)page_tables;
	root[FRAME_ADDRESSES >> 30] = kvtophys(page_tables + 4096) | 3;
	for (uint64_t off = 0; off < ring_bytes; off += 4096) {
		if (off % ring_place_bytes >= ring_frame_bytes) { continue; }
		unsigned i = off >> 21;
		vm_offset_t leaf = page_tables + (2 + i) * 4096;
		uint64_t pa = kvtophys(ring + off);
		if (!pa || pa >> 36 || (pa & 4095) || !kvtophys(leaf)) { return false; }
		root[512 + i] = kvtophys(leaf) | 3;
		((uint64_t *)leaf)[(off >> 12) & 511] = pa | CAM_PTE;
	}
	hakios_cache_flush(page_tables, page_tables + ring_tables_bytes);
	return true;
}

/* liuqin bring-up: one explicitly opted-in candidate, never walk CB pages.
 * A free route does not establish firmware permission. */
static unsigned cape_bank;
#define CAPE_SLOT 8u
#define CAPE_SMR 0x84600800u
static bool cape_dma_idle = true;

/* Same narrow, directional exceptions as ArmSmmu4KContext.c.
 * Camera IOVAs have zero top byte. SEP, AS and PASIZE must still match.
 * CB5 on liuqin reads 0x127 for 0x1127. Never ignore SCTLR.M. */
static uint32_t
cape_compare_mask(vm_offset_t addr, uint32_t want)
{
	if (addr == cape_map.cb + SMMU_CB_TCR2) { return ~0x60u | want; }
	if (addr == cape_map.cb) { return ~(want & 0x1000u); }
	return ~0u;
}

static bool
cape_put(vm_offset_t addr, uint32_t v)
{
	unsigned off = (unsigned)(addr - cape_map.smr + SMMU_SMR(CAPE_SLOT));
	uint32_t mask = cape_compare_mask(addr, v);
	say("cam8475: SMMU PRE W off=%#x want=%#x\n", off, v);
	cape_diag_pause();
	cape_sw(addr, v);
	if (cape_stage == 2) {
		say("cam8475: SMMU STORE DONE PRE R off=%#x\n", off);
		cape_diag_pause();
	}
	uint32_t got = cape_sr(addr);
	bool ok = !((got ^ v) & mask);
	say("cam8475: SMMU POST W off=%#x raw=%#x mask=%#x ok=%u\n", off, got, mask, ok);
	if (!ok) { say("cam8475: SMMU mismatch off=%#x want=%#x raw=%#x\n", off, v, got); }
	return ok;
}

/* Called under hakios_smmu_lock. Also check for new aliases before detach. */
static bool
cape_routes(vm_offset_t base, bool attached)
{
	if ((cape_sr(base) & 0x409) != 0x400 || cape_sr(base + SMMU_IDR0) != 0x4c017e71 ||
	    cape_sr(base + SMMU_IDR1) != 0x6000004b) { return false; }
	for (unsigned i = 0; i < 113; i++) {
		uint32_t m = cape_sr(base + SMMU_SMR(i));
		if (attached && i == CAPE_SLOT) {
			if (m != CAPE_SMR || cape_sr(base + SMMU_S2CR(i)) != cape_bank) { return false; }
			continue;
		}
		if (!(m >> 31)) { continue; }
		uint32_t r = cape_sr(base + SMMU_S2CR(i));
		if (i == CAPE_SLOT || m == ~0u || r == ~0u || (r & 255) == cape_bank ||
		    !((m ^ 0x800) & 0x7fff & ~((m >> 16) | 0x460))) {
			say("cam8475: conflict slot=%u smr=%#x s2cr=%#x\n", i, m, r);
			return false;
		}
	}
	return true;
}

/* Retire an unreachable CB. Never replay boot attributes (in particular
 * CBAR TYPE=0). dirty counts attempted writes, including a failed store. */
static bool
cape_cb_restore(struct cape_mapping *m, unsigned dirty, bool route, bool enabled)
{
	say("cam8475: RB PRE SMR dirty=%u route=%u enabled=%u\n", dirty, route, enabled);
	cape_diag_pause();
	uint32_t smr = cape_sr(m->smr);
	say("cam8475: RB POST SMR raw=%#x\n", smr);
	if (smr != m->m || (route && !cape_put(m->route, m->r))) { return false; }
	/* Never replay a disabled bank's unknown boot SCTLR. Disable before
	 * clearing table pointers. No TLBI for an incomplete, never-enabled CB. */
	if (!cape_put(m->cb, 0) || (enabled && !cape_sync(m->cb, m->bank))) { return false; }
	/* Leave CBA2R/CBAR, TCR2/TCR and MAIR programmed. Only TTBR0
	 * can point into our allocation. Clear touched halves before free.
	 * TTBR1 was zero on entry and only ever programmed with zero. */
	say("cam8475: RB retire dirty=%u keep_attrs=1\n", dirty);
	cape_diag_pause();
	if (dirty >= 6 && !cape_put(m->cb + SMMU_CB_TTBR0 + 4, 0)) { return false; }
	if (dirty >= 5 && !cape_put(m->cb + SMMU_CB_TTBR0, 0)) { return false; }
	if (cape_sr(m->cb + SMMU_CB_TTBR0) || cape_sr(m->cb + SMMU_CB_TTBR0 + 4) ||
	    cape_sr(m->cb + SMMU_CB_TTBR1) || cape_sr(m->cb + SMMU_CB_TTBR1 + 4)) { return false; }
	say("cam8475: RB PRE verify saved_ctl=%#x\n", m->ctl);
	cape_diag_pause();
	uint32_t ctl = cape_sr(m->cb);
	say("cam8475: RB POST SCTLR=%#x PRE S2CR\n", ctl);
	cape_diag_pause();
	uint32_t r = cape_sr(m->route);
	say("cam8475: RB POST S2CR=%#x PRE SMR\n", r);
	cape_diag_pause();
	smr = cape_sr(m->smr);
	say("cam8475: RB POST SMR=%#x PRE FSR\n", smr);
	cape_diag_pause();
	uint32_t fsr = cape_sr(m->cb + SMMU_CB_FSR);
	bool ok = ctl == 0 && r == m->r && smr == m->m && !(fsr & SMMU_FSR_ALL);
	say("cam8475: RB POST FSR=%#x verified=%u\n", fsr, ok);
	if (!ok) { return false; }
	m->cb = 0;
	return true;
}

static bool
cape_detach(void)
{
	struct cape_mapping *m = &cape_map;
	if (!m->cb) { return true; }
	if (!cape_dma_idle || cape_cleanup_failed || cape_abort) { return false; }
	lck_mtx_lock(&hakios_smmu_lock);
	bool ok = false;
	uint32_t fsr = ~0u;
	if (cape_stage == 2) {
		say("cam8475: CUT reached=15 CB=%u PRE detach\n", cape_bank);
		cape_diag_pause();
	}
	if (!cape_routes(m->smr - SMMU_SMR(CAPE_SLOT), true) ||
	    ((cape_sr(m->cb) ^ SMMU_SCTLR_ON) & cape_compare_mask(m->cb, SMMU_SCTLR_ON)) ||
	    cape_sr(m->cb + SMMU_CB_TTBR0) != (uint32_t)m->root ||
	    cape_sr(m->cb + SMMU_CB_TTBR0 + 4) != m->root >> 32) { goto out; }
	fsr = cape_sr(m->cb + SMMU_CB_FSR);
	/* Some firmware ignores FAULT. Never substitute bypass or tear down
	 * translations reachable through a route we cannot contain. */
	if ((fsr & SMMU_FSR_ALL) || !cape_put(m->route, 2u << 16) ||
	    !cape_sync(m->cb, m->bank) || !cape_put(m->smr, m->m)) { goto out; }
	ok = cape_cb_restore(m, CAPE_N(m->addr), true, true);
out:
	lck_mtx_unlock(&hakios_smmu_lock);
	say("cam8475: DMA detach fsr=%#x restored=%u\n", fsr, ok);
	cape_diag_pause();
	return ok;
}

static bool
cape_context(vm_offset_t base)
{
	if (cape_bank < 6 || cape_bank > 73 || (cape_bank == 6 && cape_stage != 1)) { return false; }
	if (level < 4 || SMMU_PHYS != 0x15000000 || !page_tables || cape_map.cb || cape_cleanup_failed || cape_abort) { return false; }
	vm_offset_t cb = base + 0x80000 + (cape_bank << 12), gr = base + 4096;
	uint64_t pa = kvtophys(page_tables);
	if (!pa || pa >> 36 || (pa & 4095)) { return false; }
	uint64_t root = pa | ((uint64_t)cape_bank << 48);
	const vm_offset_t addr[] = { gr + SMMU_CBA2R(cape_bank), gr + SMMU_CBAR(cape_bank),
		cb + SMMU_CB_TCR2, cb + SMMU_CB_TCR, cb + SMMU_CB_TTBR0, cb + SMMU_CB_TTBR0 + 4,
		cb + SMMU_CB_TTBR1, cb + SMMU_CB_TTBR1 + 4, cb + SMMU_CB_MAIR0, cb + SMMU_CB_MAIR1 };
	const uint32_t val[] = { 1, SMMU_CBAR_STAGE_1, SMMU_TCR2, SMMU_TCR_39_BITS,
		(uint32_t)root, root >> 32, 0, 0, SMMU_MAIR0, 0 };
	struct cape_mapping snap = { .bank = cape_bank, .route = base + SMMU_S2CR(CAPE_SLOT),
		.smr = base + SMMU_SMR(CAPE_SLOT), .root = root };
	memcpy(snap.addr, addr, sizeof(addr));
	say("cam8475: PRE R CB=%u slot=%u SCTLR pa=%#x\n", cape_bank, CAPE_SLOT,
	    (unsigned)(SMMU_PHYS + cb - base));
	wait_ms(50);
	lck_mtx_lock(&hakios_smmu_lock);
	bool eligible = !cape_abort && cape_routes(base, false);
	if (eligible) { snap.ctl = cape_sr(cb); }
	lck_mtx_unlock(&hakios_smmu_lock);
	if (!eligible) { return false; }
	say("cam8475: POST R CB=%u SCTLR=%#x\n", cape_bank, snap.ctl);
	wait_ms(50);
	/* CB7 is qualified for DMA with any disabled SCTLR. */
	if ((snap.ctl & 1) || ((cape_bank == 6 || (cape_stage == 3 && cape_bank != 7)) &&
	    snap.ctl != 0 && snap.ctl != 0xe0)) {
		say("cam8475: skip CB=%u unexpected SCTLR=%#x\n", cape_bank, snap.ctl);
		return false;
	}

	bool ok = false, route = false, enabled = false;
	unsigned dirty = 0;
	lck_mtx_lock(&hakios_smmu_lock);
	if (cape_abort || !cape_routes(base, false) || cape_sr(cb) != snap.ctl) { goto out; }
	uint32_t fsr = cape_sr(cb + SMMU_CB_FSR);
	uint32_t status = cape_sr(cb + SMMU_CB_TLBSTATUS);
	snap.m = cape_sr(snap.smr);
	snap.r = cape_sr(snap.route);
	if ((snap.m >> 31) || snap.r == ~0u) { goto out; }
	for (unsigned i = 0; i < CAPE_N(addr); i++) { snap.old[i] = cape_sr(addr[i]); }
	lck_mtx_unlock(&hakios_smmu_lock);
	say("cam8475: CB snapshot CB=%u slot=%u smr=%#x route=%#x cba2r=%#x cbar=%#x stage=%u\n",
	    cape_bank, CAPE_SLOT, snap.m, snap.r, snap.old[0], snap.old[1], cape_stage);
	say("cam8475: CB state CB=%u SCTLR=%#x FSR=%#x TLBSTATUS=%#x TCR2=%#x TCR=%#x\n",
	    cape_bank, snap.ctl, fsr, status, snap.old[2], snap.old[3]);
	say("cam8475: CB tables CB=%u TTBR0=%#x:%#x TTBR1=%#x:%#x MAIR0=%#x MAIR1=%#x\n",
	    cape_bank, snap.old[5], snap.old[4], snap.old[7], snap.old[6], snap.old[8], snap.old[9]);
	if ((fsr & SMMU_FSR_ALL) || (status & 1)) {
		say("cam8475: skip CB=%u fault or busy\n", cape_bank);
		return false;
	}
	/* A disabled bank with an existing translation base may be dormant. */
	if (snap.old[4] || snap.old[5] || snap.old[6] || snap.old[7]) {
		say("cam8475: CB has existing TTBR, refusing reuse\n");
		return false;
	}
	if (cape_stage == 1) {
		say("cam8475: RO candidate CB=%u slot=%u permission=unknown\n", cape_bank, CAPE_SLOT);
		return !cape_abort;
	}
	say("cam8475: SMMU plan CB=%u slot=%u stage=%u cut=%u\n", cape_bank, CAPE_SLOT, cape_stage, cape_cut);
	say("cam8475: PRE W CB=%u slot=%u SCTLR=0\n", cape_bank, CAPE_SLOT);
	wait_ms(50);
	lck_mtx_lock(&hakios_smmu_lock);
	if (cape_abort || !cape_routes(base, false) || cape_sr(snap.smr) != snap.m ||
	    cape_sr(snap.route) != snap.r || cape_sr(cb) != snap.ctl ||
	    (cape_sr(cb + SMMU_CB_FSR) & SMMU_FSR_ALL) || (cape_sr(cb + SMMU_CB_TLBSTATUS) & 1)) { goto out; }
	for (unsigned i = 0; i < CAPE_N(addr); i++) {
		if (cape_sr(addr[i]) != snap.old[i]) { goto out; }
	}
	struct cape_mapping *m = &cape_map;
	*m = snap;
	m->cb = cb;
	if (!cape_put(cb, 0)) { goto rollback; }
	if (cape_cut == 1) { goto limit; }
	while (dirty < CAPE_N(addr)) {
		unsigned i = dirty++;
		if (!cape_put(addr[i], val[i])) { goto rollback; }
		if (cape_cut == dirty + 1) { goto limit; }
	}
	if (!cape_sync(cb, cape_bank)) { cape_cleanup_failed = true; goto out; }
	if (cape_abort) { goto rollback; }
	/* Never leave a TLBI outstanding just to stop at a checkpoint. */
	if (cape_cut == 12) { goto limit; }
	enabled = true;
	if (!cape_put(cb, SMMU_SCTLR_ON)) { goto rollback; }
	if (cape_cut == 13) { goto limit; }
	route = true;
	if (!cape_put(m->route, cape_bank) || cape_abort || !cape_routes(base, false) ||
	    cape_sr(m->smr) != m->m || (cape_sr(cb + SMMU_CB_FSR) & SMMU_FSR_ALL)) { goto rollback; }
	if (cape_cut == 14) { goto limit; }
	if (!cape_put(m->smr, CAPE_SMR)) {
		/* An indeterminate publication may already have admitted DMA. */
		if (cape_sr(m->smr) != m->m) { cape_cleanup_failed = true; goto out; }
		goto rollback;
	}
	ok = true;
	goto out;
limit:
	ok = !cape_abort;
	say("cam8475: CUT reached=%u CB=%u PRE restore\n", cape_cut, cape_bank);
	cape_diag_pause();
rollback:
	say("cam8475: RB PRE routes dirty=%u\n", dirty);
	cape_diag_pause();
	bool owned = cape_routes(base, false);
	say("cam8475: RB POST routes owned=%u\n", owned);
	cape_cleanup_failed = !owned || !cape_cb_restore(m, dirty, route, enabled);
	ok = ok && !cape_cleanup_failed && !cape_abort;
out:
	lck_mtx_unlock(&hakios_smmu_lock);
	if (ok && !cape_map.cb) {
		say("cam8475: CUT done=%u CB=%u restored=1\n", cape_cut, cape_bank);
		cape_diag_pause();
	} else if (ok) {
		say("cam8475: map sid=0x800 mask=0x460 CB=%u slot=%u bytes=%llu\n",
		    cape_bank, CAPE_SLOT, ring_bytes);
		cape_diag_pause();
	} else {
		say("cam8475: SMMU rejected dirty=%u quarantine=%u\n", dirty, cape_cleanup_failed);
	}
	return ok;
}


/* SM8475 Lucid OLE PLL0, main/even/odd 1200/600/400 MHz. */
static const uint32_t cape_pll[] = { 0x4444003e, 0x8000, 0x8400, 5,
	0x20485699, 0x00182261, 0x82aa299c, 0, 3, 0x9000, 0x34 };
static const struct { unsigned cmd, cfg; } cape_roots[] = {
	{0x10034, 0x20e}, {0x10018, 0x20b}, {0x13194, 0x203}, {0x1104c, 0x105},
	{0x15124, 0x301}, {0x1514c, 0x301}, {0x13000, 0x301}, {0x13024, 0x301}
};
static const unsigned cape_branches[] = { 0x13164, 0x131f0, 0x1316c, 0x131ac,
	0x13020, 0x13048, 0x13018, 0x13044, 0x1303c, 0x1513c, 0x15140, 0x15164, 0x15168 };
static const char *const cape_gate_name[] = {
	"cpas_ahb", "core_ahb", "cpas_fast", "camnoc", "cpas_lite", "lite_ahb", "lite",
	"lite_cphy", "lite_csid", "timer2", "phy2", "timer3", "phy3"
};
static const unsigned cape_parent[] = {0, 0, 1, 2, 6, 0, 6, 3, 7, 4, 3, 5, 3};

/* cam=2 never walks context banks or changes any global/stream register.
 * Only the first global page is mapped. No waits or console calls while
 * holding the shared lock. Optional scan is a sequence of snapshots. */
static uint32_t
cape_observe(vm_offset_t base, unsigned off)
{
	unsigned seq = ++cape_seq;
	say("cam8475: D%u PRE R SMMU off=0x%x pa=0x%x\n", seq, off, 0x15000000u + off);
	wait_ms(50);
	lck_mtx_lock(&hakios_smmu_lock);
	uint32_t v = cape_sr(base + off);
	lck_mtx_unlock(&hakios_smmu_lock);
	cape_after(seq, v);
	return v;
}

static bool
cape_audit(void)
{
	cape_mark("SMMU_RO_ENTER", 0, 0);
	vm_offset_t base = ml_io_map(SMMU_PHYS, 0x1000);
	if (!base) { return false; }
	uint32_t cr = cape_observe(base, SMMU_SCR0);
	uint32_t id0 = cape_observe(base, SMMU_IDR0);
	uint32_t id1 = cape_observe(base, SMMU_IDR1);
	unsigned count = id0 & 255, banks = id1 & 255;
	say("cam8475: SMMU RO cr=%#x idr=%#x/%#x slots=%u banks=%u scan=%u\n",
	    cr, id0, id1, count, banks, cape_scan);
	if ((cr & 9) || !count || count > 128 || banks < 3 || banks > 78 ||
	    (id1 >> 28) != 6 || cape_abort) { return false; }
	for (unsigned i = 0; cape_scan && i < count; i++) {
		if (cape_abort) { return false; }
		uint32_t m = cape_observe(base, SMMU_SMR(i));
		if (!(m >> 31)) { continue; }
		if (m == ~0u) { return false; }
		uint32_t r = cape_observe(base, SMMU_S2CR(i));
		bool overlap = !((m ^ 0x800) & 0x7fff & ~((m >> 16) | 0x460));
		say("cam8475: RO slot=%u smr=%#x s2cr=%#x cb=%u overlap=%u\n",
		    i, m, r, r & 255, overlap);
		if (overlap || r == ~0u) { return false; }
	}
	cape_mark("SMMU_RO_EXIT", 0, 0);
	return true;
}


/* Re-read the dependency chain before any new class of MMIO. GCC HF/SF
 * are BRANCH_HALT_SKIP with HWCG; check enable, never force HWCG off. */
static bool
cape_ready(void)
{
	cape_mark("RECHECK", 0, CAPE_TOP);
	uint32_t cfg_top = CAPE_RD(camcc + CAPE_TOP + 4);
	uint32_t top = CAPE_RD(camcc + CAPE_TOP);
	uint32_t pll = CAPE_RD(camcc);
	uint32_t gdsc_clk = CAPE_RD(camcc + 0x1320c);
	if (cfg_top == ~0u || !(cfg_top & (1u << 16)) || (top & 1) ||
	    pll == ~0u || (pll & 0x80000001) != 0x80000001 ||
	    gdsc_clk == ~0u || !(gdsc_clk & 1)) { return false; }
	const unsigned g[] = { CAPE_AHB, CAPE_XO, 0x36010, 0x36018 };
	for (unsigned i = 0; i < CAPE_N(g); i++) {
		uint32_t raw = CAPE_RD(gcc + g[i]);
		if (raw == ~0u || !(raw & 1) || (i < 2 && (raw >> 31))) { return false; }
	}
	for (unsigned i = 0; i < CAPE_N(cape_branches); i++) {
		unsigned off = cape_branches[i];
		uint32_t v = CAPE_RD(camcc + off);
		if (v == ~0u || (off != 0x131f0 && (v & 0x80000001u) != 1)) {
			say("cam8475: unstable gate i=%u off=0x%x raw=%#x\n", i, off, v);
			return false;
		}
	}
	for (unsigned i = 0; i < CAPE_N(cape_roots); i++) {
		unsigned off = cape_roots[i].cmd;
		uint32_t cmd = CAPE_RD(camcc + off);
		uint32_t cfg = CAPE_RD(camcc + off + 4);
		if ((cmd & 0x80000001) || (cfg & CAPE_CFG_MASK) != cape_roots[i].cfg) {
			say("cam8475: unstable root i=%u off=0x%x cmd=%#x cfg=%#x\n", i, off, cmd, cfg);
			return false;
		}
	}
	return !cape_abort;
}


static bool
cape_root_update(unsigned i, uint32_t cfg)
{
	unsigned cmd = cape_roots[i].cmd;
	cape_mark("ROOT", i, cmd);
	if (cape_update(cmd, cfg)) { return true; }
	say("cam8475: root timeout i=%u off=0x%x cmd=%#x cfg=%#x want=%#x\n",
	    i, cmd, CAPE_RD(camcc + cmd), CAPE_RD(camcc + cmd + 4), cfg);
	return false;
}

static unsigned cape_gate_count;

static bool
cape_gate(unsigned i, bool enable)
{
	unsigned off = cape_branches[i], parent = cape_roots[cape_parent[i]].cmd;
	vm_offset_t g = camcc + off;
	cape_mark(enable ? "GATE_ON" : "GATE_OFF", i, off);
	uint32_t before = CAPE_RD(g);
	if (before == ~0u || (enable && (before & 1))) {
		say("cam8475: gate unavailable i=%u off=0x%x raw=%#x\n", i, off, before);
		return false;
	}
	if (enable) { cape_gate_count++; }
	CAPE_WR(g, enable ? before | 1u : before & ~1u);
	/* Cape CORE_AHB alone uses clk_branch2_ops with halt_check=2.
	 * The vendor waits 10 us after updating bit 0. A zero readback
	 * is diagnostic only, including at the downstream recheck. */
	bool delay = off == 0x131f0;
	if (delay) { spin_us(10); }
	uint32_t mask = enable ? 0x80000001u : 1u;
	bool ok = delay || cape_wait(g, mask, enable ? 1 : 0, "CAMCC gate");
	uint32_t raw = CAPE_RD(g);
	ok &= raw != ~0u && (delay || (raw & mask) == (enable ? 1u : 0u));
	if (enable || !ok || level == 2) {
		say("cam8475: gate %s i=%u off=0x%x %s on=%u before=%#x raw=%#x root=0x%x\n",
		    !ok ? "timeout" : delay ? "delay" : "OK", i, off, cape_gate_name[i], enable,
		    before, raw, parent);
	}
	cape_mark(ok ? "GATE_DONE" : "GATE_FAIL", i, off);
	return ok;
}

static struct {
	uint32_t mode, pll[CAPE_N(cape_pll)], cfg[CAPE_N(cape_roots)];
	unsigned changed, owned, axi;
	bool started;
	vm_offset_t csid, phy[2];
} crx;

static bool
cape_pll_start(void)
{
	uint32_t m = CAPE_RD(camcc), u = CAPE_RD(camcc + 0x18);
	if (m == ~0u || (u & (1u << 25))) { return false; }
	if ((m & 0x80000001) || CAPE_RD(camcc + 4)) {
		return (m & 0x80000001) == 0x80000001 && (CAPE_RD(camcc + 0x10) & 0xffff) == 62 &&
		       (CAPE_RD(camcc + 0x14) & 0xffff) == 0x8000 && (u & 0xfc07) == 0x8407;
	}
	crx.mode = m;
	crx.started = true;
	for (unsigned i = 0; i < CAPE_N(cape_pll); i++) {
		crx.pll[i] = CAPE_RD(camcc + 16 + 4 * i);
		CAPE_WR(camcc + 16 + 4 * i, cape_pll[i]);
	}
	CAPE_WR(camcc + 4, 0);
	CAPE_WR(camcc, m | 4);
	CAPE_WR(camcc + 4, 1);
	if (!cape_wait(camcc, 1u << 31, 1u << 31, "PLL0 lock")) { return false; }
	CAPE_WR(camcc + 0x18, 0x8407);
	CAPE_WR(camcc, CAPE_RD(camcc) | 1);
	return cape_wait(camcc, 0x80000001, 0x80000001, "PLL0 out");
}

static bool
cape_rx_up(void)
{
	const char *rails[] = { "ldoc10", "ldob5" };
	const unsigned mv[] = { 1200, 880 };
	if (!cape_shared()) { return false; }
	for (unsigned i = 0; i < 2; i++) {
		uint32_t a = hakios_cmd_db_address(cmd_db, CMD_DB_SIZE, rails[i]);
		if (!a || a == cape_l1 || !cape_vote(rails[i], a + 8, 7) ||
		    !cape_vote(rails[i], a, mv[i]) || !cape_vote(rails[i], a + 4, 1)) { return false; }
		cape_mark("AXI_ON", i, 0x36010 + i * 8);
		vm_offset_t g = gcc + 0x36010 + i * 8;
		uint32_t v = CAPE_RD(g);
		if (v == ~0u) { return false; }
		if (!(v & 1)) {
			crx.axi |= 1u << i;
			CAPE_WR(g, v | 1);
			if (!cape_wait(g, 1, 1, "GCC AXI")) { return false; }
		}
	}
	if (level == 2 && !cape_step) { return true; }
	unsigned limit = level == 2 ? cape_limit : CAPE_N(cape_branches);
	for (unsigned i = 0; i < limit; i++) {
		cape_mark("GATE_CHECK", i, cape_branches[i]);
		if (CAPE_RD(camcc + cape_branches[i]) & 1) {
			say("cam8475: busy gate i=%u off=0x%x\n", i, cape_branches[i]);
			return false;
		}
	}
	cape_mark("PLL_START", 0, 0);
	if (!cape_pll_start()) {
		say("cam8475: PLL0 failed mode=%#x user=%#x\n", CAPE_RD(camcc), CAPE_RD(camcc + 0x18));
		return false;
	}
	for (unsigned i = 0; i < CAPE_N(cape_roots); i++) {
		unsigned cmd = cape_roots[i].cmd;
		uint32_t v = CAPE_RD(camcc + cmd + 4);
		if (v == ~0u) { return false; }
		crx.cfg[i] = v;
		crx.changed++;
		if (!cape_root_update(i, (v & ~CAPE_CFG_MASK) | cape_roots[i].cfg)) { return false; }
	}
	for (unsigned i = 0; i < limit; i++) {
		bool ok = cape_gate(i, true);
		crx.owned = cape_gate_count;
		if (!ok) { return false; }
	}
	say("cam8475: PLL0=%#x roots=8 gates=%u OK\n", CAPE_RD(camcc), limit);
	if (level == 2) {
		if (cape_step == 1) { return limit < 13 || cape_ready(); }
		if (!cape_ready() || !cape_audit()) { return false; }
		if (cape_step == 2) { return true; }
	} else if (level >= 4) {
		static vm_offset_t base;
		if (!base) { base = ml_io_map(SMMU_PHYS, 0xd0000); }
		if (!base) { return false; }
		if (!cape_ready() || !cape_context(base)) { return false; }
		if (cape_stage < 3) { return true; }
	} else {
		say("cam8475: SMMU skipped (no DMA)\n");
	}
	if (level == 2 && cape_step == 3) { return true; }
	if (!crx.csid) {
		cape_mark("CSID_MAP", 0, 0);
		crx.csid = ml_io_map(0x0acc6000, level == 2 ? 0x1000 : 0x2800);
	}
	if (level == 2) {
		cape_diag_csid = crx.csid;
		return crx.csid != 0;
	}
	if (!crx.phy[0]) { crx.phy[0] = ml_io_map(0x0acea000, 0x2000); }
	if (!crx.phy[1]) { crx.phy[1] = ml_io_map(0x0ace8000, 0x2000); }
	return crx.csid && crx.phy[0] && crx.phy[1];
}

static bool
cape_rx_down(void)
{
	bool ok = true;
	cape_gate_count = 0;
	while (crx.owned) {
		ok &= cape_gate(--crx.owned, false);
	}
	while (crx.changed && ok) {
		unsigned i = --crx.changed;
		ok &= cape_root_update(i, crx.cfg[i]);
	}
	if (crx.started && ok) {
		CAPE_WR(camcc, CAPE_RD(camcc) & ~1u);
		CAPE_WR(camcc + 0x18, CAPE_RD(camcc + 0x18) & ~7u);
		CAPE_WR(camcc + 4, 0);
		CAPE_WR(camcc, crx.mode);
		for (unsigned i = 0; i < CAPE_N(cape_pll); i++) {
			CAPE_WR(camcc + 16 + 4 * i, crx.pll[i]);
		}
		ok &= cape_wait(camcc, 1, 0, "PLL0 off");
	}
	for (unsigned i = 0; i < 2; i++) {
		if (crx.axi & (1u << i)) {
			vm_offset_t g = gcc + 0x36010 + 8 * i;
			CAPE_WR(g, CAPE_RD(g) & ~1u);
			ok &= cape_wait(g, 1, 0, "AXI off");
		}
	}
	crx.axi = 0;
	crx.started = false;
	return ok;
}

static bool
cape_script(const struct cape_sensor *s, const struct cape_op *ops, unsigned count)
{
	for (unsigned i = 0; i < count; i++) {
		const struct cape_op *p = &ops[i];
		uint16_t v = p->val;
		uint64_t end = now_us() + p->delay;
		for (;;) {
			if (cape_abort || cape_transfer(s, p->reg, p->bytes, p->op == 4, &v) != CAPE_MATCH ||
			    (p->op == 4 && now_us() >= end && v != p->val)) {
				say("cam8475: %s script error index=%u reg=%#x op=%u\n", s->name, i, p->reg, p->op);
				return false;
			}
			if (!p->op || v == p->val) { break; }
			sleep_us(500);
		}
		if (!p->op && p->delay) { sleep_us(p->delay); }
	}
	return true;
}
#define CAPE_RUN(s, block) ((s)->front ? cape_script(s, imx596_##block, CAPE_N(imx596_##block)) : \
	cape_script(s, s5kjn1_##block, CAPE_N(s5kjn1_##block)))

static bool
cape_phy_map(unsigned i)
{
	cape_mark("PHY_MAP", 3 - i, 0);
	if (!crx.phy[i]) {
		crx.phy[i] = ml_io_map(i ? 0x0ace8000 : 0x0acea000, 0x2000);
	}
	cape_diag_phy[i] = crx.phy[i];
	return crx.phy[i] != 0;
}

static void
cape_phy_reset(vm_offset_t p)
{
	cape_mark("PHY_RESET", p == crx.phy[0] ? 3 : 2, 0x1014);
	CAPE_WR(p + 0x1014, 0);
	CAPE_WR(p + 0x1000, 1);
	spin_us(1);
}

static bool
cape_phy_start(vm_offset_t p, unsigned settle, bool skew)
{
	CAPE_WR(p + 0x1014, 0xd5);
	CAPE_WR(p + 0x1084, 0);
	CAPE_WR(p + 0x1018, 1);
	CAPE_WR(p + 0x101c, 0x7a);
	for (unsigned i = 0; i < CAPE_N(cape_lanes); i++) {
		const struct cape_lane *l = &cape_lanes[i];
		if (l->skew && !skew) { continue; }
		CAPE_WR(p + l->off, l->val == 0x100 ? settle : l->val);
		if (l->delay) { spin_us(l->delay); }
	}
	/* No GIC handler. Leave PHY IRQ outputs masked and poll the CSID. */
	for (unsigned i = 0; i < 11; i++) { CAPE_WR(p + 0x102c + 4 * i, 0); }
	CAPE_WR(p + 0x1000, 2);
	spin_us(100);
	return cape_wait(p + 0x1014, 0xff, 0xd5, "DPHY lanes") &&
	       cape_wait(p + 8, 255, settle, "DPHY settle");
}

static bool
cape_csid_reset(vm_offset_t c)
{
	cape_mark("CSID_RESET", 0, 0x80);
	if (level >= 4) {
		say("cam8475: CSID pre-reset csid_top_mask=%#x csid_done_mask=%#x\n",
		    CAPE_RD(c + 0x80), CAPE_RD(c + 0x90));
	}
	CAPE_WR(c + 0x80, 0);
	CAPE_WR(c + 0x84, ~0u);
	CAPE_WR(c + 0x14, 1);
	if (!cape_wait(c + 0x7c, 1, 0, "CSID stale reset")) { return false; }
	CAPE_WR(c + 0xc, 0x11);
	CAPE_WR(c + 0x10, 2);
	bool ok = cape_wait(c + 0x7c, 1, 1, "CSID reset");
	if (level >= 4) {
		say("cam8475: CSID post-reset csid_top_mask=%#x csid_done_mask=%#x\n",
		    CAPE_RD(c + 0x80), CAPE_RD(c + 0x90));
		CAPE_WR(c + 0x80, 0);
		CAPE_WR(c + 0x90, 0);
		CAPE_WR(c + 0x94, ~0u);
	}
	CAPE_WR(c + 0xa0, 0);
	CAPE_WR(c + 0xf0, 0);
	CAPE_WR(c + 0xa4, ~0u);
	CAPE_WR(c + 0xf4, ~0u);
	CAPE_WR(c + 0x84, ~0u);
	CAPE_WR(c + 0x14, 1);
	return ok;
}

/* 0..2 stop before any Titan access. Separate the two targets: a
 * PHY-only trial can't hang in the old first CSID version read. */
static bool
cape_isolate(unsigned slot)
{
	if (cape_step < 3) { return true; }
	if (!cape_ready()) { return false; }
	if (cape_step == 4) {
		cape_mark("CSID_VERSION", 0, 0);
		uint32_t v = CAPE_RD(crx.csid);
		say("cam8475: CSID0 version=%#x read-only\n", v);
		return v && v != ~0u;
	}
	for (unsigned i = 0; i < 2; i++) {
		if (slot < 2 && i != slot) { continue; }
		if (!cape_phy_map(i)) { return false; }
		cape_mark("PHY_ONLY", 3 - i, 0x1014);
		uint32_t v = CAPE_RD(crx.phy[i] + 0x1014);
		say("cam8475: PHY%u lanes=%#x read-only\n", 3 - i, v);
		if (v != 0) { return false; }
	}
	return true;
}

static bool
cape_route(vm_offset_t c, unsigned phy)
{
	uint32_t rx = ((phy + 1) << 20) | 0x32103;
	uint32_t raw = (0x2b << 16) | (2 << 12);
	wr(c + 0x500, raw);
	wr(c + 0x510, 0x8012);
	wr(c + 0x540, 1);
	wr(c + 0x540, 0);
	wr(c + 0x558, 0);
	wr(c + 0x55c, 1);
	wr(c + 0x560, 0);
	wr(c + 0x564, 1);
	wr(c + 0x500, raw | 0x80000000);
	wr(c + 0x514, 9);
	wr(c + 0x18, 0x100010);
	wr(c + 0x200, rx);
	wr(c + 0x204, 0x41);
	wr(c + 0x504, 1);
	return cape_wait(c + 0x200, 0x00ffffff, rx, "CSID RX");
}

static bool
cape_packets(const struct cape_sensor *s, vm_offset_t c)
{
	unsigned sof = 0, eof = 0;
	uint32_t rx = 0, path = 0;
	uint64_t end = now_us() + 15000000;
	bool valid = true;
	while (!cape_abort && now_us() < end && eof < 300) {
		uint32_t a = rd(c + 0x9c), b = rd(c + 0xec);
		rx |= a;
		path |= b;
		if (a || b) {
			wr(c + 0xa4, a);
			wr(c + 0xf4, b);
			wr(c + 0x14, 1);
		}
		if ((a & (s->front ? 0x1fff800 : 0x1bff800)) || (b & 0x10086004)) { valid = false; break; }
		if ((b & 0x18) == 0x18 && sof > eof) {
			eof++;
			sof++;
		} else {
			if (b & 16) { sof++; }
			if (b & 8) { eof++; }
		}
		if (eof > sof || sof > eof + 1) { valid = false; break; }
		sleep_us(200);
	}
	uint32_t pkts = rd(c + 0x240), ecc = rd(c + 0x244), crc = rd(c + 0x248);
	say("cam8475: %s SOF=%u EOF=%u packets=%u ECC=%u CRC=%u rx=%#x rdi=%#x\n",
	    s->name, sof, eof, pkts, ecc, crc, rx, path);
	return valid && eof == 300 && sof == eof && pkts != ~0u && pkts >= 300 && !ecc && !crc && !cape_abort;
}

static bool cape_dma_run(const struct cape_sensor *s, vm_offset_t c, unsigned phy);

static bool
cape_receive(const struct cape_sensor *s)
{
	if (level == 2) {
		if (cape_step != 5 || !cape_ready() || !cape_phy_map(s->front)) { return false; }
		cape_mark("CSID_VERSION", 0, 0);
	}
	vm_offset_t p = crx.phy[s->front], c = crx.csid;
	unsigned phy = s->front ? 2 : 3, settle = s->front ? 33 : 37;
	uint32_t version = CAPE_RD(c), skew = 0;
	(void)PE_parse_boot_argn("cam_skew", &skew, sizeof(skew));
	say("cam8475: %s PHY%u settle=%u skew=%u CSID-lite0 version=%#x\n",
	    s->name, phy, settle, skew, version);
	if (!version || version == ~0u) { return false; }
	if (level == 2) {
		cape_mark("PHY_LANES", phy, 0x1014);
		uint32_t lanes = CAPE_RD(p + 0x1014);
		if (lanes != 0) {
			say("cam8475: PHY%u not idle lanes=%#x\\n", phy, lanes);
			return false;
		}
	}
	cape_phy_reset(p);
	bool ok = cape_csid_reset(c);
	if (ok && level >= 3) {
		uint16_t x = 0, y = 0;
		ok = CAPE_RUN(s, init) && CAPE_RUN(s, res1) &&
		    cape_transfer(s, 0x34c, 2, true, &x) == CAPE_MATCH &&
		    cape_transfer(s, 0x34e, 2, true, &y) == CAPE_MATCH &&
		    x == (s->front ? 2592 : 4080) && y == (s->front ? 1952 : 3060);
		say("cam8475: %s mode1=%ux%u RAW10 VC0 DT2b\n", s->name, x, y);
	}
	if (ok) { ok = cape_phy_start(p, settle, skew != 0); }
	if (ok && level >= 4) {
		ok = cape_dma_run(s, c, phy);
	} else if (ok && level == 3 && (ok = cape_route(c, phy))) {
		ok = CAPE_RUN(s, on) && cape_packets(s, c);
		bool stopped = CAPE_RUN(s, off);
		say("cam8475: %s stream-off=%u\n", s->name, stopped);
		cape_cleanup_failed |= !stopped;
		ok &= stopped;
		wr(c + 0x504, 0);
	}
	cape_cleanup_failed |= !cape_csid_reset(c);
	ok &= !cape_cleanup_failed;
	cape_phy_reset(p);
	say("cam8475: %s RX %s\n", s->name, ok ? "OK" : "FAIL");
	return ok;
}
