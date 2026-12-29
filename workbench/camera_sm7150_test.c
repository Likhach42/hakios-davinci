/*
 * Host test of camera.c's SM7150 (Xiaomi Mi 9T / davinci) path against models of its three TLMM tiles,
 * an SPMI PMIC GPIO peripheral, RPMh's V2 sequencer (VRM commands) and a 16-bit-register I2C sensor.
 * It uses the real generated "davinci" board row (board.dts / soc.dtsi tables) and runs the driver's
 * power-up, chip-ID read, cam_stream sequence and power-down directly. Every loop is bounded.
 *
 * Scenarios (one per process):
 *   tele_probe_and_stream             VRM rails (ldoc9/bobc1/smpc8/ldoa16), PMIC GPIO8 high then exact
 *                                     restore, MCLK3 branch and RCG on SOUTH pin 16, reset on SOUTH
 *                                     pin 24 (north tile untouched), chip ID 0x885a match,
 *                                     init/res/on/off writes with stream readback, clean power-down.
 *   tele_ov8865_id                    Sensor answers 0x8865 (OV8865): I2C presence OK, exact flag
 *                                     false, cam_stream skips sensor tables, clean power-down.
 *   tele_no_ack                       Sensor absent: power_up succeeds, read_chip_id fails in bounded
 *                                     time, power_down still withdraws every VRM vote.
 *   tele_partial_vdig_gpio_denied     PMIC GPIO8 owned by another system: power_up fails at VDIG,
 *                                     PMIC GPIO8 gets zero model writes, power_down switches off the
 *                                     CUSTOM1 (ldoc9), VANA (bobc1) and VDIG (smpc8) rails.
 *   ultra_probe                       S5K3L6 on CCI pins 27/28, slave 0x20, chip ID 0x30c6 at 0x0000,
 *                                     VDIG_EN on NORTH TLMM pin 29 (multi-tile check), PMIC GPIO8
 *                                     untouched, clean power-down.
 *   cam4_refused_sm7150               hakios_camera_init() with cam=4 on davinci refuses and resets
 *                                     level to 0 without allocating DMA buffers or starting work.
 */
#include <unistd.h>

#include "fakekernel.h"
#include "spmi_model.h"

extern char log_text[];
extern const char *board;
extern const char *boot_args;

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }
vm_offset_t ml_io_map_wcomb(vm_offset_t phys __unused, vm_size_t size __unused) { static uint8_t zero[0x10000]; return (vm_offset_t)zero; }
uint64_t kvtophys(vm_offset_t va) { return va; }

int
kmem_alloc(void *map, vm_offset_t *address, vm_size_t size, int flags, int tag)
{
	return kmem_alloc_contig(map, address, size, PAGE_MASK, 0, 0, flags, tag);
}

static const uint8_t *table_file;
static uint64_t table_size;

const uint8_t *
hakios_wifi_file(const char *name __unused, uint64_t *size)
{
	*size = table_size;
	return table_file;
}

void hakios_rpmh_lock(void) { }
void hakios_rpmh_unlock(void) { }
void hakios_spmi_lock(void) { }
void hakios_spmi_unlock(void) { }
struct fake_lock hakios_smmu_lock = { PTHREAD_MUTEX_INITIALIZER };

#pragma GCC diagnostic ignored "-Wformat"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/camera.c"
#undef printf
#include "cmd_db_image.h"

uint64_t loader_recording[3];

_Static_assert(sizeof(struct ctab_head) == 40, "RWCTAB02 header is 40 bytes");
_Static_assert(sizeof(struct ctab_mode) == 48, "RWCTAB02 mode record is 48 bytes");
_Static_assert(sizeof(struct ctab_entry) == 12, "RWCTAB02 entry is 12 bytes");

/* ---- MMIO cell store and RPMh V2 TCS model ---------------------------------------------------------- */

#define CELLS           32768
static struct { vm_offset_t address; uint32_t value; } cells[CELLS];

static uint32_t *
cell(vm_offset_t address)
{
	unsigned at = (unsigned)((address >> 2) * 2654435761u) % CELLS;

	while (cells[at].address != 0 && cells[at].address != address) {
		at = (at + 1) % CELLS;
	}
	cells[at].address = address;
	return &cells[at].value;
}

static const struct hakios_board *board_ptr;

static bool
in_rsc(vm_offset_t address)
{
	return board_ptr->rpmh.rsc != 0 && address >= board_ptr->rpmh.rsc && address < board_ptr->rpmh.rsc + 0x10000;
}

static uint32_t rsc_irq_status;

static struct { uint32_t addr, val; } vrm_writes[512];
static unsigned vrm_writes_n, vrm_requests_n;

static uint32_t
rsc_rd(vm_offset_t address)
{
	uint32_t off = (uint32_t)(address - board_ptr->rpmh.rsc);

	if (off == 0) {
		return 0x00020000;          /* RSC_DRV_ID major 2 -> rpmh.h uses RPMH_LAYOUT_V2 */
	}
	if (off == board_ptr->rpmh.tcs_offset + 0x04) {
		return rsc_irq_status;
	}
	if (off == board_ptr->rpmh.tcs_offset + 0x18) {
		return 1;                   /* TCS_STATUS idle */
	}
	return *cell(address);
}

static void
rsc_wr(vm_offset_t address, uint32_t value)
{
	uint32_t off = (uint32_t)(address - board_ptr->rpmh.rsc);
	uint32_t tcs = board_ptr->rpmh.tcs_offset;

	*cell(address) = value;
	if (off == tcs + 0x08) {
		rsc_irq_status &= ~value;
		return;
	}
	if (off == tcs + 0x14 && (value & TCS_CONTROL_TRIGGER) && (value & TCS_CONTROL_ENABLE)) {
		uint32_t n = (*cell(board_ptr->rpmh.rsc + tcs + 0x1c)) & 0xf;

		vrm_requests_n++;
		for (uint32_t i = 0; i < n && vrm_writes_n < 512; i++) {
			uint32_t cmd = board_ptr->rpmh.rsc + tcs + 0x30 + 20 * i;

			vrm_writes[vrm_writes_n].addr = *cell(cmd + 4);
			vrm_writes[vrm_writes_n].val = *cell(cmd + 8);
			vrm_writes_n++;
		}
		rsc_irq_status |= 1;        /* RPMh answers slot set 0 */
	}
}

static int
vrm_value_of(const char *name, uint32_t reg_offset)
{
	uint32_t base = hakios_cmd_db_address(DB, SIZE, name);

	for (int i = (int)vrm_writes_n - 1; i >= 0; i--) {
		if (vrm_writes[i].addr == base + reg_offset) {
			return (int)vrm_writes[i].val;
		}
	}
	return -1;
}

static bool
vrm_seen(const char *name, uint32_t reg_offset, uint32_t value)
{
	uint32_t base = hakios_cmd_db_address(DB, SIZE, name);

	for (unsigned i = 0; i < vrm_writes_n; i++) {
		if (vrm_writes[i].addr == base + reg_offset && vrm_writes[i].val == value) {
			return true;
		}
	}
	return false;
}

/* ---- I2C slave model on the current cci_bus SDA/SCL pins (open drain, 16-bit register addresses) ---- */

static uint8_t sensor_regs[65536];
static uint16_t cur_reg;
static unsigned addr_stage, rx_byte_index, i2c_bit_count;
static uint8_t i2c_shift, tx_byte;
static int tx_next_bit;
static bool i2c_active, i2c_reading, slave_sda_low, sensor_absent;
enum { S_BITS, S_ACK, S_TX, S_MASTER_ACK, S_READ_DONE } i2c_state;
static bool last_sda = true, last_scl = true;
static unsigned sensor_writes, stream_high_writes;
static uint8_t last_stream_value;

static vm_offset_t
south_addr(unsigned pin, unsigned reg_off)
{
	return board_ptr->pins.tlmm_south + 0x1000UL * pin + reg_off;
}

static void
i2c_lines(bool *sda, bool *scl)
{
	unsigned sda_pin = cci_bus.pins.sda, scl_pin = cci_bus.pins.scl;
	uint32_t sda_cfg = *cell(south_addr(sda_pin, 0)), sda_io = *cell(south_addr(sda_pin, 4));
	uint32_t scl_cfg = *cell(south_addr(scl_pin, 0)), scl_io = *cell(south_addr(scl_pin, 4));
	bool msda_low = (sda_cfg & CFG_OUTPUT) && !(sda_io & 2);
	bool mscl_low = (scl_cfg & CFG_OUTPUT) && !(scl_io & 2);

	*sda = !(msda_low || slave_sda_low);
	*scl = !mscl_low;
}

static void
tx_first_bit(void)
{
	tx_byte = sensor_regs[cur_reg];
	slave_sda_low = (tx_byte & 0x80) == 0;
	tx_next_bit = 6;
	i2c_state = S_TX;
}

static void
i2c_tick(void)
{
	bool sda, scl;

	i2c_lines(&sda, &scl);
	if (last_scl && scl && last_sda && !sda) {
		/* START or repeated START (SCL high, SDA high->low) */
		i2c_active = true;
		i2c_state = S_BITS;
		i2c_bit_count = 0;
		i2c_shift = 0;
		rx_byte_index = 0;
		slave_sda_low = false;
	} else if (last_scl && scl && !last_sda && sda) {
		/* STOP (SCL high, SDA low->high) */
		i2c_active = false;
		i2c_state = S_READ_DONE;
		slave_sda_low = false;
	} else if (i2c_active && !last_scl && scl) {
		if (i2c_state == S_BITS) {
			i2c_shift = (uint8_t)((i2c_shift << 1) | (sda ? 1 : 0));
			i2c_bit_count++;
		}
	} else if (i2c_active && last_scl && !scl) {
		switch (i2c_state) {
		case S_BITS:
			if (i2c_bit_count == 8) {
				uint8_t b = i2c_shift;
				uint8_t slave7 = (uint8_t)(ctab->slave >> 1);

				if (rx_byte_index == 0) {
					if (b == (uint8_t)(slave7 << 1) && !sensor_absent) {
						i2c_reading = false;
						addr_stage = 0;
						i2c_state = S_ACK;
						slave_sda_low = true;       /* ACK driven for the ACK clock high */
					} else if (b == (uint8_t)((slave7 << 1) | 1) && !sensor_absent) {
						i2c_reading = true;
						i2c_state = S_ACK;
						slave_sda_low = true;
					} else {
						slave_sda_low = false;
						i2c_active = false;
						i2c_state = S_READ_DONE;
					}
					rx_byte_index++;
				} else if (!i2c_reading) {
					sensor_writes++;
					if (ctab->address_bytes == 2) {
						if (addr_stage == 0) {
							cur_reg = (uint16_t)((uint16_t)b << 8);
							addr_stage = 1;
						} else if (addr_stage == 1) {
							cur_reg = (uint16_t)((cur_reg & 0xff00) | b);
							addr_stage = 2;
						} else {
							sensor_regs[cur_reg] = b;
							if (cur_reg == 0x0100) {
								last_stream_value = b;
								if (b == 1) {
									stream_high_writes++;
								}
							}
							cur_reg++;
						}
					} else {
						if (addr_stage == 0) {
							cur_reg = b;
							addr_stage = 1;
						} else {
							sensor_regs[cur_reg] = b;
							if (cur_reg == 0x0100) {
								last_stream_value = b;
								if (b == 1) {
									stream_high_writes++;
								}
							}
							cur_reg++;
						}
					}
					slave_sda_low = true;           /* ACK */
					i2c_state = S_ACK;
					rx_byte_index++;
				} else {
					slave_sda_low = false;          /* master byte phase on read only ends via S_MASTER_ACK */
					i2c_state = S_READ_DONE;
				}
			}
			break;
		case S_ACK:
			/* falling edge at the end of the ACK clock: release ACK, start next byte/bit */
			slave_sda_low = false;
			if (i2c_reading) {
				tx_first_bit();
			} else {
				i2c_state = S_BITS;
				i2c_bit_count = 0;
				i2c_shift = 0;
			}
			break;
		case S_TX:
			if (tx_next_bit >= 0) {
				slave_sda_low = (tx_byte & (1u << tx_next_bit)) == 0;
				tx_next_bit--;
			} else {
				slave_sda_low = false;              /* release SDA for master's ACK/NACK */
				i2c_state = S_MASTER_ACK;
			}
			break;
		case S_MASTER_ACK:
			/* falling edge at end of master's ACK/NACK clock: sda reflects master alone (slave released it) */
			if (!sda) {
				cur_reg++;
				tx_first_bit();
			} else {
				slave_sda_low = false;
				i2c_state = S_READ_DONE;
			}
			break;
		case S_READ_DONE:
			slave_sda_low = false;
			break;
		}
	}
	i2c_lines(&sda, &scl);
	last_sda = sda;
	last_scl = scl;
}

/* ---- SPMI model peripherals ------------------------------------------------------------------------- */

static struct spmi_peripheral pg8 = { .id = 0x4c7 };
static struct spmi_peripheral pg_decoy = { .id = 0x4c8 };
static uint8_t pg8_initial[5];
static const uint8_t pg8_regs[5] = { 0x41, 0x42, 0x40, 0x44, 0x46 };

/* ---- rd/wr dispatch --------------------------------------------------------------------------------- */

static bool
tlmm_address(vm_offset_t address, unsigned *pin, bool *is_io, bool *is_south)
{
	static const unsigned n = 3;
	uint32_t bases[3] = { board_ptr->pins.tlmm, board_ptr->pins.tlmm_south, board_ptr->pins.tlmm_west };

	for (unsigned i = 0; i < n; i++) {
		if (bases[i] != 0 && address >= bases[i] && address < (uint64_t)bases[i] + 0x100000) {
			*pin = (unsigned)(address - bases[i]) >> 12;
			*is_io = ((address - bases[i]) & 0xfff) == 4;
			*is_south = i == 1;
			return true;
		}
	}
	return false;
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	unsigned pin;
	bool is_io, is_south;

	if (spmi_model_has(address)) {
		return spmi_model_rd(address);
	}
	if (in_rsc(address)) {
		return rsc_rd(address);
	}
	if (tlmm_address(address, &pin, &is_io, &is_south) && is_io) {
		uint32_t io = *cell(address), cfg = *cell(address - 4);
		uint32_t bit0 = (io & 2) || (cfg & 3) == 3 ? 1u : 0u;

		if (is_south && (pin == cci_bus.pins.sda || pin == cci_bus.pins.scl)) {
			bool sda, scl;

			i2c_lines(&sda, &scl);
			bit0 = pin == cci_bus.pins.sda ? (sda ? 1u : 0u) : (scl ? 1u : 0u);
		}
		return (io & 2) | bit0;
	}
	return *cell(address);
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	const struct hakios_board *b = board_ptr;
	unsigned pin;
	bool is_io, is_south;

	if (spmi_model_has(address)) {
		spmi_model_wr(address, value);
		return;
	}
	if (in_rsc(address)) {
		rsc_wr(address, value);
		return;
	}
	if (address == b->camera.camcc + b->camera.top_gdsc) {
		*cell(address) = (value & ~1u) | ((value & 1u) ? 0 : 0x80000000u);
		return;
	}
	for (unsigned i = 0; i < b->camera.mclk_count; i++) {
		if (address == b->camera.camcc + b->camera.mclk_rcg[i]) {
			*cell(address) = value & ~1u;       /* RCG update bit clears itself */
			return;
		}
	}
	*cell(address) = value;
	if (tlmm_address(address, &pin, &is_io, &is_south)) {
		(void)pin; (void)is_io; (void)is_south;
		i2c_tick();
	}
}

vm_offset_t
ml_io_map_unmappable(vm_offset_t phys, vm_size_t size __unused, unsigned int flags __unused)
{
	if (board_ptr != NULL && phys == board_ptr->rpmh.cmd_db) {
		return (vm_offset_t)(uintptr_t)image.bytes;     /* real host memory for cmd_db.h's direct pointer reads */
	}
	return phys;
}

/* ---- setup and scenarios ---------------------------------------------------------------------------- */

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static struct hakios_board b_copy;
static uint8_t tab_buf[16384];
static size_t tab_at;

static void
tab_bytes(const void *p, size_t n)
{
	CHECK(tab_at + n <= sizeof(tab_buf), "table buffer fits");
	if (tab_at + n <= sizeof(tab_buf)) {
		memcpy(tab_buf + tab_at, p, n);
		tab_at += n;
	}
}

static void
tab_block(const char *name, const struct ctab_entry *entries, uint32_t n)
{
	char named[8] = { 0 };

	memcpy(named, name, strlen(name) < 8 ? strlen(name) : 8);
	tab_bytes(named, 8);
	tab_bytes(&n, 4);
	if (n != 0) {
		tab_bytes(entries, n * sizeof(*entries));
	}
}

/* Synthetic RWCTAB02 with the real davinci modules' power kinds/delays and short init/res/on/off tables */
static void
make_table(bool ultra)
{
	static const struct ctab_entry up[] = {
		{ .address = 6, .data = 1, .delay_us = 5000 },       /* CUSTOM1 -> ldoc9 */
		{ .address = 1, .data = 1, .delay_us = 0 },          /* VANA -> bobc1 */
		{ .address = 3, .data = 1, .delay_us = 0 },          /* VIO -> ldoa16 */
		{ .address = 2, .data = 1, .delay_us = 0 },          /* VDIG -> smpc8 + VDIG_EN GPIO */
		{ .address = 0, .data = 19200, .delay_us = 10000 },  /* MCLK 19.2 MHz */
		{ .address = 8, .data = 1, .delay_us = 2000 },       /* RESET high */
	};
	static const struct ctab_entry down[] = {
		{ .address = 8, .data = 0, .delay_us = 1000 },
		{ .address = 0, .data = 0, .delay_us = 1000 },
		{ .address = 2, .data = 0, .delay_us = 0 },
		{ .address = 3, .data = 0, .delay_us = 0 },
		{ .address = 1, .data = 0, .delay_us = 20000 },
		{ .address = 6, .data = 0, .delay_us = 0 },
	};
	static const struct ctab_entry init_ov[] = {
		{ .address = 0x0103, .data = 1, .address_bytes = 2, .data_bytes = 1, .operation = 0, .delay_us = 0 },
		{ .address = 0x3500, .data = 0x00, .address_bytes = 2, .data_bytes = 1, .operation = 0, .delay_us = 0 },
		{ .address = 0x0100, .data = 0, .address_bytes = 2, .data_bytes = 1, .operation = 0, .delay_us = 0 },
	};
	static const struct ctab_entry res_ov[] = {
		{ .address = 0x3501, .data = 0x9a, .address_bytes = 2, .data_bytes = 1, .operation = 0, .delay_us = 0 },
	};
	static const struct ctab_entry init_sam[] = {
		{ .address = 0x0a02, .data = 0x3400, .address_bytes = 2, .data_bytes = 2, .operation = 0, .delay_us = 0 },
	};
	static const struct ctab_entry on_ov[] = {
		{ .address = 0x0100, .data = 1, .address_bytes = 2, .data_bytes = 1, .operation = 0, .delay_us = 0 },
	};
	static const struct ctab_entry off_ov[] = {
		{ .address = 0x0100, .data = 0, .address_bytes = 2, .data_bytes = 1, .operation = 0, .delay_us = 0 },
	};
	struct ctab_head head = {
		.magic = { 'R', 'W', 'C', 'T', 'A', 'B', '0', '2' },
		.slave = ultra ? 0x20u : 0x6cu, .address_bytes = 2, .data_bytes = 2,
		.id_address = ultra ? 0u : 0x300bu, .id = ultra ? 0x30c6u : 0x885au, .id_mask = 0xffffffffu,
		.lane_assign = ultra ? 0x3210u : 0x10u, .modes = 1,
	};
	struct ctab_mode mode = {
		.width = ultra ? 4208u : 3264u, .height = ultra ? 3120u : 2448u, .lanes = ultra ? 4u : 2u,
		.cphy = 0, .settle = ultra ? 19u : 14u, .pixel_clock = ultra ? 480000000u : 254400000u,
		.line_length = ultra ? 4896u : 1932u, .frame_length = ultra ? 3260u : 2482u, .fps_milli = 30000, .data_type = 0x2b,
	};
	uint32_t ntables = 4;

	tab_at = 0;
	memset(tab_buf, 0, sizeof(tab_buf));
	tab_bytes(&head, sizeof(head));
	tab_bytes(&mode, sizeof(mode));
	tab_block("pwrup", up, 6);
	tab_block("pwrdn", down, 6);
	tab_bytes(&ntables, 4);
	tab_block("init", ultra ? init_sam : init_ov, ultra ? 1 : 3);
	tab_block("res0", ultra ? init_sam : res_ov, ultra ? 1 : 1);
	tab_block("on", on_ov, 1);
	tab_block("off", off_ov, 1);
	table_file = tab_buf;
	table_size = tab_at;
}

static void
setup_board(int which, uint32_t pg8_owner)
{
	const struct hakios_board *orig;
	struct resource resources[] = {
		{ "ldoa16", 0x41000, NULL, 0 }, { "ldoc9", 0x42000, NULL, 0 },
		{ "smpc8", 0x43000, NULL, 0 }, { "bobc1", 0x44000, NULL, 0 },
	};

	board = "davinci";
	looked = false;
	found = NULL;
	orig = hakios_board();
	CHECK(orig != NULL, "generated table has a davinci row");
	if (orig == NULL) {
		return;
	}
	b_copy = *orig;
	b_copy.rpmh.cmd_db_size = SIZE;
	board_ptr = &b_copy;
	found = &b_copy;
	looked = true;
	boot_args = "";
	level = 2;

	CHECK(b_copy.cameras.sensor_count >= 2, "davinci board.dts lists tele and ultra (%u)", b_copy.cameras.sensor_count);
	CHECK(strcmp(b_copy.soc, "sm7150") == 0, "davinci soc is sm7150 (%s)", b_copy.soc);

	tlmm = ml_io_map(b_copy.pins.tlmm, TLMM_SIZE);
	tlmm_south_map = ml_io_map(b_copy.pins.tlmm_south, TLMM_SIZE);
	tlmm_west_map = ml_io_map(b_copy.pins.tlmm_west, TLMM_SIZE);
	camcc = ml_io_map(b_copy.camera.camcc, 0x20000);
	gcc = ml_io_map(b_copy.clocks.gcc, 0x30000);

	/* SPMI version-5 arbiter blocks */
	spmi.core = b_copy.spmi.core;
	spmi.cnfg = b_copy.spmi.cnfg;
	spmi.observer = b_copy.spmi.observer;
	spmi.channels = b_copy.spmi.channels;
	spmi.ee = 0;
	spmi.version = 0x50000000;
	spmi.channel_map = 0;
	spmi.v7 = false;
	spmi.says_channels = 0;
	spmi.map[0] = 0;
	spmi.owner[0] = 0;
	for (unsigned i = 0; i < SPMI_PERIPHERALS; i++) {
		spmi.peripheral[i] = NULL;
	}
	memset(&pg8.reg, 0, sizeof(pg8.reg));
	pg8.writes = 0;
	pg8.reg[0x04] = 0x10; pg8.reg[0x05] = 0x10;     /* TYPE GPIO, LV/MV subtype */
	pg8.reg[0x41] = 1; pg8.reg[0x42] = 3; pg8.reg[0x40] = 0; pg8.reg[0x44] = 2; pg8.reg[0x46] = 0; /* distinctive found values */
	pg8_initial[0] = pg8.reg[0x41]; pg8_initial[1] = pg8.reg[0x42]; pg8_initial[2] = pg8.reg[0x40];
	pg8_initial[3] = pg8.reg[0x44]; pg8_initial[4] = pg8.reg[0x46];
	pg_decoy.writes = 0;
	pg_decoy.reg[0x04] = 0x10;
	spmi_channel(0, &pg_decoy, 0);
	spmi_channel(3, &pg8, pg8_owner);
	CHECK(hakios_spmi_map(&arb), "SPMI arbiter mapped: %s", log_text);

	empty();
	slave(0, CMD_DB_VRM, resources, 4);

	/* distinctive initial TLMM reset / MCLK pin configs to prove put-back */
	wr(GPIO_CFG(b_copy.cameras.sensors[which].reset), 0x001);
	wr(GPIO_IO(b_copy.cameras.sensors[which].reset), 0x0);
	wr(GPIO_CFG(b_copy.cameras.sensors[which].mclk_pin), CFG_FUNCTION(3) | PULL_UP);
	wr(GPIO_IO(b_copy.cameras.sensors[which].mclk_pin), 0);
	if (which == 1) {
		/* NORTH tile pin 29 initial config/level sentinel */
		wr(GPIO_CFG(29), CFG_FUNCTION(2) | PULL_DOWN);
		wr(GPIO_IO(29), 0);
	}
	last_sda = last_scl = true;
	slave_sda_low = false;
	i2c_active = false;
	i2c_state = S_BITS;

	CHECK(sensors_from_board(), "sensors_from_board: %s", log_text);
	select_sensor((unsigned)which);
	find_pins();
	make_table(which == 1);
}

static void
check_all_rails_off(void)
{
	for (unsigned r = SM_RAIL_LDOA16; r <= SM_RAIL_BOBC1; r++) {
		CHECK(!sm_vrm[r].voted, "rail %u still voted", r);
	}
	CHECK(vrm_seen("ldoc9", 4, 0) && vrm_value_of("ldoc9", 4) == 0, "ldoc9 enable last = %d", vrm_value_of("ldoc9", 4));
	CHECK(vrm_seen("bobc1", 4, 0) && vrm_value_of("bobc1", 4) == 0, "bobc1 enable last = %d", vrm_value_of("bobc1", 4));
	CHECK(vrm_seen("smpc8", 4, 0) && vrm_value_of("smpc8", 4) == 0, "smpc8 enable last = %d", vrm_value_of("smpc8", 4));
	CHECK(vrm_seen("ldoa16", 4, 0) && vrm_value_of("ldoa16", 4) == 0, "ldoa16 enable last = %d", vrm_value_of("ldoa16", 4));
	CHECK(!powered && !mclk_switched && !gdsc_switched, "powered/mclk/gdsc flags all clear");
}

static void
tele_probe_and_stream(void)
{
	setup_board(0, 0);
	sensor_regs[0x300a] = 0x00;
	sensor_regs[0x300b] = 0x88;
	sensor_regs[0x300c] = 0x5a;
	uint32_t reset_cfg0 = rd(GPIO_CFG(hw->reset)), reset_io0 = rd(GPIO_IO(hw->reset));
	uint32_t mclk_cfg0 = rd(GPIO_CFG(hw->mclk_pin));
	unsigned pg8_writes0 = pg8.writes;

	CHECK(ctab_load(), "ctab_load: %s", log_text);
	CHECK(power_up(), "power_up: %s", log_text);
	CHECK(vrm_value_of("ldoc9", 0) == 2856 && vrm_value_of("ldoc9", 8) == 7 && vrm_value_of("ldoc9", 4) == 1,
	      "ldoc9 custom1 voltage/mode/enable: %d/%d/%d", vrm_value_of("ldoc9", 0), vrm_value_of("ldoc9", 8),
	      vrm_value_of("ldoc9", 4));
	CHECK(vrm_value_of("bobc1", 0) == 3032 && vrm_value_of("bobc1", 8) == 6, "bobc1 rounded to 3032 mV mode 6: got %d mode %d",
	      vrm_value_of("bobc1", 0), vrm_value_of("bobc1", 8));
	CHECK(vrm_value_of("smpc8", 0) == 1352 && vrm_value_of("ldoa16", 0) == 1800, "smpc8 1352 and ldoa16 1800");
	CHECK(pg8.reg[0x40] == 1 && pg8.reg[0x44] == 0x80 && (pg8.reg[0x46] & 0x80) != 0,
	      "PMIC GPIO8 output high: mode %#x out %#x en %#x", pg8.reg[0x40], pg8.reg[0x44], pg8.reg[0x46]);
	CHECK(pg_decoy.writes == 0, "decoy SPMI GPIO never written (%u)", pg_decoy.writes);
	CHECK((rd(camcc + b_copy.camera.mclk_branch[3]) & 1) != 0, "MCLK3 branch 0x507c on");
	CHECK(((rd(GPIO_CFG(hw->mclk_pin)) >> 2) & 15) == 1, "MCLK pin function 1 cam_mclk");
	CHECK(*cell(b_copy.pins.tlmm + 0x1000UL * hw->mclk_pin) == 0, "north-tile MCLK address untouched (tile routing)");
	CHECK((rd(GPIO_IO(hw->reset)) & 2) != 0, "reset pin 24 driven high after pwrup");
	CHECK(rd(GPIO_CFG(24)) != 0 && south_addr(24, 0) == GPIO_CFG(24), "reset uses SOUTH tile address");

	CHECK(healthy(), "healthy on SM7150");
	CHECK(read_chip_id(), "read_chip_id OK");
	CHECK(sm_chip_id_exact, "chip ID exact flag set");
	CHECK(strstr(log_text, "SM7150 chip ID MATCH") != NULL, "log has SM7150 chip ID MATCH");

	stream_probe_sm7150();
	CHECK(sensor_regs[0x3501] == 0x9a, "res0 write landed in sensor model (0x3501=%#x)", sensor_regs[0x3501]);
	CHECK(stream_high_writes == 1, "stream-on 0x0100=1 written once (%u)", stream_high_writes);
	CHECK(strstr(log_text, "SM7150 STREAM STATUS") != NULL && strstr(log_text, "STREAMING ON") != NULL,
	      "log has STREAM STATUS and STREAMING ON: %s", log_text);
	CHECK(last_stream_value == 0 && sensor_regs[0x0100] == 0, "stream off at end of probe");

	power_down();
	check_all_rails_off();
	for (unsigned i = 0; i < 5; i++) {
		CHECK(pg8.reg[pg8_regs[i]] == pg8_initial[i], "PMIC GPIO8 reg %#x restored (%#x != %#x)", pg8_regs[i],
		      pg8.reg[pg8_regs[i]], pg8_initial[i]);
	}
	CHECK(rd(GPIO_CFG(hw->reset)) == reset_cfg0 && (rd(GPIO_IO(hw->reset)) & 2) == (reset_io0 & 2),
	      "reset pin cfg/io restored");
	CHECK(rd(GPIO_CFG(hw->mclk_pin)) == mclk_cfg0, "MCLK pin cfg restored");
	CHECK(pg8.writes - pg8_writes0 < 100, "PMIC GPIO8 write count bounded (%u)", pg8.writes - pg8_writes0);
}

static void
tele_ov8865_id(void)
{
	setup_board(0, 0);
	sensor_regs[0x300a] = 0x00;
	sensor_regs[0x300b] = 0x88;
	sensor_regs[0x300c] = 0x65;                     /* OV8865 low byte */
	CHECK(ctab_load() && power_up(), "power_up: %s", log_text);
	CHECK(read_chip_id(), "OV8865 I2C presence accepted");
	CHECK(sm_chip_id_exact, "OV8865 accepted for OV8856 stream tables (sm_chip_id_exact)");
	CHECK(strstr(log_text, "OV8865 chip ID 0x8865") != NULL, "log names OV8865 chip ID 0x8865");
	stream_probe_sm7150();
	CHECK(strstr(log_text, "cam_stream=1 skipped") == NULL, "stream NOT skipped for OV8865");
	CHECK(strstr(log_text, "STREAMING ON") != NULL, "OV8865 streamed ON");
	CHECK(stream_high_writes == 1 && sensor_regs[0x0100] == 0, "stream on once and off at end (%u, %#x)", stream_high_writes, sensor_regs[0x0100]);
	power_down();
	check_all_rails_off();
}

static void
tele_no_ack(void)
{
	setup_board(0, 0);
	sensor_absent = true;
	CHECK(ctab_load() && power_up(), "power_up before sensor probe");
	uint64_t start = mach_absolute_time();

	CHECK(!read_chip_id(), "read_chip_id fails for absent sensor");
	CHECK(!sm_chip_id_exact, "exact ID false");
	CHECK(mach_absolute_time() - start < 2ull * NSEC_PER_SEC, "chip ID retries bounded in time");
	power_down();
	check_all_rails_off();
}

static void
tele_partial_vdig_gpio_denied(void)
{
	setup_board(0, 1);                              /* channel 3 owner 1 != our system 0 */
	CHECK(ctab_load(), "ctab_load");
	CHECK(!power_up(), "power_up fails when PMIC VDIG GPIO is not ours");
	CHECK(pg8.writes == 0, "denied PMIC GPIO got zero successful model writes (%u)", pg8.writes);
	CHECK(sm_vrm[SM_RAIL_LDOC9].voted || vrm_value_of("ldoc9", 4) == 1, "custom1 ldoc9 had been switched on before VDIG");
	power_down();
	check_all_rails_off();
	CHECK(pg8.writes == 0, "cleanup made no writes to another system's PMIC GPIO");
}

static void
ultra_probe(void)
{
	setup_board(1, 0);
	sensor_regs[0] = 0x30;                          /* 0x0000: 0x30, 0x0001: 0xc6 -> 0x30c6 */
	sensor_regs[1] = 0xc6;
	uint32_t north29_cfg0 = rd(GPIO_CFG(29)), north29_io0 = rd(GPIO_IO(29));
	unsigned pg8_writes0 = pg8.writes;

	CHECK(ctab_load(), "ultra ctab_load");
	CHECK(power_up(), "ultra power_up: %s", log_text);
	CHECK(rd(GPIO_CFG(29)) == (CFG_OUTPUT | CFG_DRIVE_MA(2)) && (rd(GPIO_IO(29)) & 2),
	      "ultra VDIG_EN on NORTH TLMM pin 29 high (cfg %#x io %#x)", rd(GPIO_CFG(29)), rd(GPIO_IO(29)));
	CHECK(pg8.writes == pg8_writes0, "ultra did not write tele's PMIC GPIO8");
	CHECK(read_chip_id() && sm_chip_id_exact, "ultra chip ID 0x30c6 read at 0x0000 over pins 27/28");
	power_down();
	check_all_rails_off();
	CHECK(rd(GPIO_CFG(29)) == north29_cfg0 && (rd(GPIO_IO(29)) & 2) == (north29_io0 & 2), "north pin 29 restored");
}

static void
cam4_refused_sm7150(void)
{
	board = "davinci";
	looked = false;
	found = NULL;
	(void)hakios_board();
	/* point hakios_board() at a private copy so level/board edits never touch the const table */
	const struct hakios_board *orig = hakios_board();
	b_copy = *orig;
	board_ptr = &b_copy;
	found = &b_copy;
	looked = true;
	keep = 0;
	keep_bytes = 0;
	level = 0;
	boot_args = "cam=4";
	hakios_camera_init();
	CHECK(level == 0, "cam=4 on SM7150 refused and level reset to 0 (%u)", level);
	CHECK(strstr(log_text, "disabled on SM7150: cam=4") != NULL, "log explains cam=4 not ported to SM7150");
	boot_args = "";
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "tele_probe_and_stream", tele_probe_and_stream },
		{ "tele_ov8865_id", tele_ov8865_id },
		{ "tele_no_ack", tele_no_ack },
		{ "tele_partial_vdig_gpio_denied", tele_partial_vdig_gpio_denied },
		{ "ultra_probe", ultra_probe },
		{ "cam4_refused_sm7150", cam4_refused_sm7150 },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-32s %s (failures %d)\n", argv[1], failures ? "FAILED" : "ok", failures);
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
