/* Part of the loader (included by loader.c, not compiled alone): a small polled
 * DWC3 device driver for the Qualcomm UEFI fallback path.
 *
 * This is a cut-down port of Snapintosh/q1n1's platform/uefi/qcom-dwc3.c
 * (itself from m1n1 / Linux dwc3): firmware has already powered and clocked
 * the controller and tuned the USB2 PHY, so we only halt the old engine,
 * snapshot the registers it left configured, issue a device soft reset,
 * restore those values, and run EP0 + one bulk IN/OUT pair ourselves.
 *
 * The loader's fastboot server uses EP 0x01 OUT and EP 0x81 IN; each send is
 * armed as one TRB with the caller's buffer (up to 1 MiB), and completions are
 * turned back into the polled USB device event interface.
 */
#define DWC3_CORE       0x0a600000UL
#define DWC3_QSCRATCH   0x0a6f8800UL

#define DWC3_GSBUSCFG0           0xc100
#define DWC3_GSBUSCFG1           0xc104
#define DWC3_GCTL                0xc110
#define DWC3_GCTL_CORESOFTRESET  (1u << 11)
#define DWC3_GCTL_U2RSTECN       (1u << 16)
#define DWC3_GTXFIFOSIZ(n)       (0xc300 + (n) * 4)
#define DWC3_DCFG_LPM_CAP        (1u << 22)
#define DWC3_GCTL_PRTCAPDIR(n)   ((uint32_t)(n) << 12)
#define DWC3_GCTL_PRTCAP_DEVICE  2u
#define DWC3_GSNPSID             0xc120
#define DWC3_GUCTL               0xc12c
#define DWC3_GUCTL1              0xc11c
#define DWC3_GUCTL2              0xc19c
#define DWC3_GFLADJ              0xc630
#define DWC3_GUSB2PHYCFG(n)      (0xc200 + (n) * 4)
#define DWC3_GUSB2PHYCFG_PHYSOFTRST (1u << 31)
#define DWC3_GUSB2PHYCFG_SUSPHY   (1u << 6)
#define DWC3_GUSB2PHYCFG_ENBLSLPM (1u << 8)
#define DWC3_DCTL_ULSTCHNGREQ_MASK (0xfu << 5)
#define DWC3_GUSB3PIPECTL(n)     (0xc2c0 + (n) * 4)
#define DWC3_GUSB3PIPECTL_PHYSOFTRST (1u << 31)
#define DWC3_GEVNTADRLO(n)       (0xc400 + (n) * 16)
#define DWC3_GEVNTADRHI(n)       (0xc404 + (n) * 16)
#define DWC3_GEVNTSIZ(n)         (0xc408 + (n) * 16)
#define DWC3_GEVNTSIZ_INTMASK    (1u << 31)
#define DWC3_GEVNTCOUNT(n)       (0xc40c + (n) * 16)
#define DWC3_GEVNTCOUNT_MASK     0xfffcu
#define DWC3_DCFG                0xc700
#define DWC3_DCFG_DEVADDR(a)     ((uint32_t)(a) << 3)
#define DWC3_DCFG_DEVADDR_MASK   DWC3_DCFG_DEVADDR(0x7f)
#define DWC3_DCFG_SPEED_MASK     7u
#define DWC3_DCFG_HIGHSPEED      0u
#define DWC3_DCTL                0xc704
#define DWC3_DCTL_RUN_STOP       (1u << 31)
#define DWC3_DCTL_CSFTRST        (1u << 30)
#define DWC3_DEVTEN              0xc708
#define DWC3_DEVTEN_DISCONNEVTEN (1u << 0)
#define DWC3_DEVTEN_USBRSTEN     (1u << 1)
#define DWC3_DEVTEN_CONNECTDONEEN (1u << 2)
#define DWC3_DSTS                0xc70c
#define DWC3_DSTS_DEVCTRLHLT     (1u << 22)
#define DWC3_DSTS_CONNECTSPD     7u
#define DWC3_DALEPENA            0xc720
#define DWC3_DALEPENA_EP(n)      (1u << (n))
#define DWC3_DEPCMDPAR2(n)       (0xc800 + (n) * 16)
#define DWC3_DEPCMDPAR1(n)       (0xc804 + (n) * 16)
#define DWC3_DEPCMDPAR0(n)       (0xc808 + (n) * 16)
#define DWC3_DEPCMD(n)           (0xc80c + (n) * 16)
#define DWC3_DEPCMD_PARAM(x)     ((uint32_t)(x) << 16)
#define DWC3_DEPCMD_STATUS(v)    (((v) >> 12) & 0x0f)
#define DWC3_DEPCMD_HIPRI_FORCERM (1u << 11)
#define DWC3_DEPCMD_CMDACT       (1u << 10)
#define DWC3_DEPCMD_SETEPCONFIG  0x01
#define DWC3_DEPCMD_SETTRANSFRESOURCE 0x02
#define DWC3_DEPCMD_SETSTALL     0x04
#define DWC3_DEPCMD_CLEARSTALL   0x05
#define DWC3_DEPCMD_STARTTRANSFER 0x06
#define DWC3_DEPCMD_ENDTRANSFER  0x08
#define DWC3_DEPCMD_DEPSTARTCFG  0x09
#define DWC3_DEPCMD_TYPE_CONTROL 0
#define DWC3_DEPCMD_TYPE_BULK    2
#define DWC3_DEPCFG_EP_TYPE(n)   (((uint32_t)(n) & 3) << 1)
#define DWC3_DEPCFG_MAX_PACKET_SIZE(n) (((uint32_t)(n) & 0x7ff) << 3)
#define DWC3_DEPCFG_FIFO_NUMBER(n) (((uint32_t)(n) & 0x1f) << 17)
#define DWC3_DEPCFG_XFER_COMPLETE_EN (1u << 8)
#define DWC3_DEPCFG_XFER_IN_PROGRESS_EN (1u << 9)
#define DWC3_DEPCFG_XFER_NOT_READY_EN (1u << 10)
#define DWC3_DEPCFG_EP_NUMBER(n) (((uint32_t)(n) & 0x1f) << 25)
#define DWC3_TRB_SIZE_MASK       0x00ffffffu
#define DWC3_TRB_CTRL_HWO        (1u << 0)
#define DWC3_TRB_CTRL_LST        (1u << 1)
#define DWC3_TRB_CTRL_CSP        (1u << 3)
#define DWC3_TRB_CTRL_ISP_IMI    (1u << 10)
#define DWC3_TRB_CTRL_IOC        (1u << 11)
#define DWC3_TRBCTL(n)           ((uint32_t)(n) << 4)
#define DWC3_TRBCTL_NORMAL       DWC3_TRBCTL(1)
#define DWC3_TRBCTL_CONTROL_SETUP DWC3_TRBCTL(2)
#define DWC3_TRBCTL_CONTROL_STATUS2 DWC3_TRBCTL(3)
#define DWC3_TRBCTL_CONTROL_STATUS3 DWC3_TRBCTL(4)
#define DWC3_TRBCTL_CONTROL_DATA DWC3_TRBCTL(5)
#define DWC3_DEPEVT_XFERCOMPLETE 1
#define DWC3_DEPEVT_XFERNOTREADY 3
#define DWC3_DEVT_DISCONN        0
#define DWC3_DEVT_USBRST         1
#define DWC3_DEVT_CONNECTDONE    2
#define DWC3_DEPEVT_STATUS_BUSERR (1u << 0)

#define QSCRATCH_GENERAL_CFG     0x08
#define QSCRATCH_HS_PHY_CTRL     0x10
#define UTMI_OTG_VBUS_VALID      (1u << 20)
#define SW_SESSVLD_SEL           (1u << 28)
#define QSCRATCH_SS_PHY_CTRL     0x30
#define LANE0_PWR_PRESENT        (1u << 24)

#define EP0_OUT 0
#define EP0_IN  1
#define BULK_OUT_EP 2   /* USB endpoint 0x01 */
#define BULK_IN_EP  3   /* USB endpoint 0x81 */
#define DWC3_NUM_EP 4
#define DWC3_EVENT_BYTES 4096u
#define DWC3_ARENA_BYTES 16384u
#define DWC3_HS_PACKET 512u
#define DWC3_MAX_XFER (1024 * 1024)

#define EFI_DEVICE_ERROR  (EFI_ERROR_BIT | 7)
#define EFI_UNSUPPORTED   (EFI_ERROR_BIT | 3)
#define EFI_INVALID_PARAMETER (EFI_ERROR_BIT | 2)

struct dwc3_saved_regs {
	uint32_t gsbuscfg0, gsbuscfg1, gctl, guctl, guctl1, guctl2;
	uint32_t gusb2phycfg, gusb3pipectl, gfladj, dcfg, gsnpsid;
};

struct dwc3_ep_state {
	uint8_t in_progress;
	uint8_t *buffer;
	uint8_t *trb;
	uint32_t length;
};

struct dwc3_gadget {
	uint8_t *events;
	uint32_t event_offset;
	uint32_t ep0_state, ep0_three_stage;
	const uint8_t *ep0_buffer;
	uint32_t ep0_length;
	uint8_t *ep0_read_buffer;
	uint32_t ep0_read_length;
	struct dwc3_ep_state ep[DWC3_NUM_EP];
	uint16_t status_word;
	uint8_t configured;
	uint8_t address;
	uint8_t speed;
	uint32_t setup_count, reset_count, connect_count, stall_count, event_count;
	uint32_t command_failures, last_command;
	uint32_t pending_out_valid, pending_out_len;
	uint8_t *pending_out_buf;
	usb_device_descriptor_set *desc_set;
};

struct dwc3_saved_regs dwc3_saved;
struct dwc3_gadget dwc3_g;

static uint8_t dwc3_arena[DWC3_ARENA_BYTES] __attribute__((aligned(4096)));
static uint8_t dwc3_rx_mem[DWC3_MAX_XFER] __attribute__((aligned(4096)));
static uint8_t dwc3_tx_mem[DWC3_MAX_XFER] __attribute__((aligned(4096)));

/* Device events queued for the loader's polled protocol. */
#define DWC3_EVQ 32
static uint32_t dwc3_evq_type[DWC3_EVQ];
static usb_device_event_data dwc3_evq_data[DWC3_EVQ];
static uint32_t dwc3_evq_head, dwc3_evq_tail;
static uint32_t dwc3_trace_setup;

enum {
	DWC3_EP0_IDLE, DWC3_EP0_SETUP, DWC3_EP0_DATA_SEND, DWC3_EP0_DATA_RECV,
	DWC3_EP0_DATA_SEND_DONE, DWC3_EP0_DATA_RECV_DONE, DWC3_EP0_RECV_STATUS,
	DWC3_EP0_RECV_STATUS_DONE, DWC3_EP0_SEND_STATUS, DWC3_EP0_SEND_STATUS_DONE
};

static uint32_t dwc3_rd(uintptr_t a) { return *(volatile uint32_t *)a; }
static void dwc3_wr(uintptr_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static uint32_t dwc3_reg(uint32_t off) { return dwc3_rd(DWC3_CORE + off); }
static void dwc3_wreg(uint32_t off, uint32_t v) { dwc3_wr(DWC3_CORE + off, v); }
static void dwc3_mask(uint32_t off, uint32_t clear, uint32_t set)
{
	dwc3_wreg(off, (dwc3_reg(off) & ~clear) | set);
	__asm__ volatile ("dsb sy" ::: "memory");
}
static void dwc3_dctl_update(uint32_t clear, uint32_t set)
{
	uint32_t v = dwc3_reg(DWC3_DCTL);
	v &= ~DWC3_DCTL_ULSTCHNGREQ_MASK;
	v = (v & ~clear) | set;
	dwc3_wreg(DWC3_DCTL, v);
	__asm__ volatile ("dsb sy" ::: "memory");
}
static uint64_t dwc3_ticks(void)
{
	uint64_t v;
	__asm__ volatile ("mrs %0, cntvct_el0" : "=r" (v));
	return v;
}
static uint64_t dwc3_hz(void)
{
	uint64_t v;
	__asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (v));
	return v ? v : 19200000;
}
static void dwc3_delay_us(uint64_t us)
{
	uint64_t start = dwc3_ticks(), wait = dwc3_hz() * us / 1000000 + 1;
	while (dwc3_ticks() - start < wait) {
		__asm__ volatile ("yield");
	}
}
static int dwc3_wait_bits(uint32_t off, uint32_t mask, uint32_t want, uint32_t ms)
{
	for (uint32_t n = 0; n <= ms * 10; n++) {
		if ((dwc3_reg(off) & mask) == want) {
			return 0;
		}
		dwc3_delay_us(100);
	}
	return -1;
}
static uint32_t get32le(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static void put32le(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static uint64_t dwc3_va_to_pa(uint64_t va)
{
	uint64_t par;
	__asm__ volatile ("at s1e1r, %1\n\tisb\n\tmrs %0, par_el1" : "=r" (par) : "r" (va) : "memory");
	if (par & 1) {
		return 0;
	}
	return (par & 0x0000fffffffff000ULL) | (va & 0xfff);
}

static void dwc3_push_event(uint32_t type, const usb_device_event_data *data)
{
	if (dwc3_evq_tail - dwc3_evq_head >= DWC3_EVQ) {
		return;                 /* drop if the loader stops polling this long */
	}
	dwc3_evq_type[dwc3_evq_tail % DWC3_EVQ] = type;
	dwc3_evq_data[dwc3_evq_tail % DWC3_EVQ] = *data;
	dwc3_evq_tail++;
}
static void dwc3_push_state(uint32_t state)
{
	usb_device_event_data ev;
	memset(&ev, 0, sizeof(ev));
	ev.device_state = state;
	dwc3_push_event(UsbDeviceEventDeviceStateChange, &ev);
}
static void dwc3_push_transfer(uint8_t endpoint, int ok, uint64_t bytes)
{
	usb_device_event_data ev;
	memset(&ev, 0, sizeof(ev));
	ev.transfer.status = ok ? UsbDeviceTransferStatusCompleteOK : UsbDeviceTransferStatusCompleteError;
	ev.transfer.endpoint_index = endpoint;
	ev.transfer.bytes_completed = bytes;
	dwc3_push_event(UsbDeviceEventTransferNotification, &ev);
}

static int dwc3_ep_command(uint8_t ep, uint32_t cmd, uint32_t p0, uint32_t p1, uint32_t p2)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint32_t phy2 = dwc3_reg(DWC3_GUSB2PHYCFG(0));
	uint32_t phy2_bits = phy2 & (DWC3_GUSB2PHYCFG_SUSPHY | DWC3_GUSB2PHYCFG_ENBLSLPM);
	if (phy2_bits) {
		dwc3_wreg(DWC3_GUSB2PHYCFG(0), phy2 & ~phy2_bits);
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	int trace = dwc3_trace_setup && (cmd & 0xf) == DWC3_DEPCMD_STARTTRANSFER;
	if (trace) print("usb: cmd1 par=%x/%x/%x ep=%x\n", (uint64_t)p0, (uint64_t)p1, (uint64_t)p2, (uint64_t)ep);
	dwc3_wreg(DWC3_DEPCMDPAR0(ep), p0);
	dwc3_wreg(DWC3_DEPCMDPAR1(ep), p1);
	dwc3_wreg(DWC3_DEPCMDPAR2(ep), p2);
	__asm__ volatile ("dsb sy" ::: "memory");
	if (trace) print("usb: cmd2 par synced\n");
	dwc3_wreg(DWC3_DEPCMD(ep), cmd | DWC3_DEPCMD_CMDACT);
	if (trace) print("usb: cmd3 posted\n");
	__asm__ volatile ("dsb sy" ::: "memory");
	if (trace) print("usb: cmd4 synced\n");
	if (trace) print("usb: cmd5 depcmd=%x\n", (uint64_t)dwc3_reg(DWC3_DEPCMD(ep)));
	if (dwc3_wait_bits(DWC3_DEPCMD(ep), DWC3_DEPCMD_CMDACT, 0, 500)) {
		d->command_failures++;
		d->last_command = (uint32_t)ep << 24 | (cmd & 0xff) << 16 | 0xffff;
		if (d->command_failures <= 4) {
			print("usb: depcmd ep=%x cmd=%x timeout=%x\n", (uint64_t)ep, (uint64_t)cmd,
			    (uint64_t)dwc3_reg(DWC3_DEPCMD(ep)));
		}
		if (phy2_bits) {
			dwc3_wreg(DWC3_GUSB2PHYCFG(0), dwc3_reg(DWC3_GUSB2PHYCFG(0)) | phy2_bits);
		}
		return -1;
	}
	uint32_t v = dwc3_reg(DWC3_DEPCMD(ep));
	if (phy2_bits) {
		dwc3_wreg(DWC3_GUSB2PHYCFG(0), dwc3_reg(DWC3_GUSB2PHYCFG(0)) | phy2_bits);
	}
	int status = (int)DWC3_DEPCMD_STATUS(v);
	{
		static uint32_t ep0_cmd_trace;
		if (ep <= EP0_IN && ep0_cmd_trace < 120) {
			ep0_cmd_trace++;
			print("usb: ep0 cmd ep=%x c=%x st=%x v=%x s=%x\n", (uint64_t)ep,
			    (uint64_t)(cmd & 0xf), (uint64_t)status, (uint64_t)v,
			    (uint64_t)d->ep0_state);
		}
	}
	if (status) {
		d->command_failures++;
		d->last_command = (uint32_t)ep << 24 | (cmd & 0xff) << 16 | (uint32_t)status;
		if (d->command_failures <= 4) {
			print("usb: depcmd ep=%x cmd=%x status=%x\n", (uint64_t)ep, (uint64_t)cmd,
			    (uint64_t)status);
		}
	}
	return status ? -1 : 0;
}

static int dwc3_ep_configure(uint8_t ep, uint8_t type, uint32_t packet)
{
	uint32_t p0 = DWC3_DEPCFG_EP_TYPE(type) | DWC3_DEPCFG_MAX_PACKET_SIZE(packet);
	if (ep & 1) {
		/* TX FIFO number only applies to IN endpoints: ep>>1. */
		p0 |= DWC3_DEPCFG_FIFO_NUMBER(ep >> 1);
	}
	uint32_t p1 = DWC3_DEPCFG_EP_NUMBER(ep) |
	    DWC3_DEPCFG_XFER_COMPLETE_EN | DWC3_DEPCFG_XFER_NOT_READY_EN;
	if (dwc3_ep_command(ep, DWC3_DEPCMD_SETEPCONFIG, p0, p1, 0)) {
		return -1;
	}
	return dwc3_ep_command(ep, DWC3_DEPCMD_SETTRANSFRESOURCE, 1, 0, 0) ? -1 : 0;
}

static void dwc3_set_stall(uint8_t ep, int stall)
{
	struct dwc3_gadget *d = &dwc3_g;
	if (stall) {
		d->stall_count++;
	}
	dwc3_ep_command(ep, stall ? DWC3_DEPCMD_SETSTALL : DWC3_DEPCMD_CLEARSTALL, 0, 0, 0);
}

static int dwc3_start_setup(void);
static int dwc3_start_bulk_out(uint8_t *buf, uint32_t len);

/* One TRB per endpoint, 64-byte aligned, with the caller's or EP0's buffer. */
static int dwc3_start_trb(uint8_t ep, uint32_t trbctl, uint32_t length)
{
	struct dwc3_gadget *d = &dwc3_g;
	if (d->ep[ep].in_progress) {
		return -1;
	}
	uint8_t *trb = d->ep[ep].trb;
	uint8_t *buffer = d->ep[ep].buffer;
	if (trb == NULL || buffer == NULL) {
		return -1;
	}
	uint64_t address = (uint64_t)(uintptr_t)trb;
	uint64_t bufaddr = (uint64_t)(uintptr_t)buffer;

	/* Make CPU writes (IN data) visible to DMA and discard stale lines (OUT). */
	if (dwc3_trace_setup) print("usb: trb1 buf=%x trb=%x\n", bufaddr, address);
	flush_dcache(bufaddr, bufaddr + (length ? length : 1));
	if (dwc3_trace_setup) print("usb: trb2\n");
	put32le(trb, (uint32_t)bufaddr);
	put32le(trb + 4, (uint32_t)(bufaddr >> 32));
	put32le(trb + 8, length & DWC3_TRB_SIZE_MASK);
	uint32_t ctrl = DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST |
	    DWC3_TRB_CTRL_IOC | trbctl;
	if (ep <= EP0_IN) {
		ctrl |= DWC3_TRB_CTRL_ISP_IMI;
	}
	if (ep == BULK_OUT_EP) {
		ctrl |= DWC3_TRB_CTRL_CSP;
	}
	put32le(trb + 12, ctrl);
	if (dwc3_trace_setup) print("usb: trb3 ctrl=%x size=%x\n", (uint64_t)get32le(trb + 12), (uint64_t)get32le(trb + 8));
	flush_dcache(address, address + 16);
	__asm__ volatile ("dsb sy" ::: "memory");
	if (dwc3_trace_setup) print("usb: trb4\n");

	if (dwc3_ep_command(ep, DWC3_DEPCMD_STARTTRANSFER, (uint32_t)(address >> 32), (uint32_t)address, 0)) {
		return -1;
	}
	d->ep[ep].in_progress = 1;
	d->ep[ep].length = length;
	return 0;
}

static void dwc3_stall_ep0(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	dwc3_set_stall(EP0_OUT, 1);
	d->ep0_state = DWC3_EP0_IDLE;
	if (!d->ep[EP0_OUT].in_progress) {
		dwc3_start_setup();
	}
}
static int dwc3_start_setup(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	static uint32_t traced;
	if (!traced) {
		dwc3_trace_setup = 1;
		traced = 1;
	}
	d->ep0_state = DWC3_EP0_SETUP;
	d->ep[EP0_OUT].buffer = dwc3_arena + 8192;
	int rc = dwc3_start_trb(EP0_OUT, DWC3_TRBCTL_CONTROL_SETUP, 8);
	dwc3_trace_setup = 0;
	return rc;
}
static int dwc3_start_status(uint8_t ep)
{
	struct dwc3_gadget *d = &dwc3_g;
	return dwc3_start_trb(ep, d->ep0_three_stage ? DWC3_TRBCTL_CONTROL_STATUS3 : DWC3_TRBCTL_CONTROL_STATUS2, 0);
}

static int dwc3_get_descriptor(uint16_t value, uint16_t length)
{
	struct dwc3_gadget *d = &dwc3_g;
	usb_device_descriptor_set *set = d->desc_set;
	const uint8_t *p = NULL;
	uint32_t n = 0;
	uint8_t type = (uint8_t)(value >> 8), index = (uint8_t)value;

	if (set == NULL) {
		return -1;
	}
	if (type == 1) {
		p = (const uint8_t *)set->device_descriptor;
		if (p) n = p[0];
	} else if (type == 2) {
		if (set->descriptors && set->descriptors[0]) {
			p = (const uint8_t *)set->descriptors[0];
			n = (uint32_t)p[2] | (uint32_t)p[3] << 8;
		}
	} else if (type == 3) {
		if (index < set->string_count && set->strings && set->strings[index]) {
			p = (const uint8_t *)set->strings[index];
			n = p[0];
		}
	} else if (type == 6) {
		p = (const uint8_t *)set->device_qualifier;
		if (p) n = p[0];
	} else if (type == 15) {
		p = (const uint8_t *)set->bos;
		if (p) n = (uint32_t)p[2] | (uint32_t)p[3] << 8;
	}
	if (p == NULL || n == 0) {
		return -1;
	}
	d->ep0_buffer = p;
	d->ep0_length = n < length ? n : length;
	return 0;
}

static void dwc3_stop_bulk_ep(uint8_t ep)
{
	struct dwc3_gadget *d = &dwc3_g;
	if (d->ep[ep].in_progress) {
		dwc3_ep_command(ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
		    DWC3_DEPCMD_PARAM((dwc3_reg(DWC3_DEPCMD(ep)) >> 16) & 0x7f), 0, 0, 0);
	}
	d->ep[ep].in_progress = 0;
	d->ep[ep].length = 0;
}

static void dwc3_set_configuration(uint16_t value)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint32_t bits = DWC3_DALEPENA_EP(BULK_OUT_EP) | DWC3_DALEPENA_EP(BULK_IN_EP);

	/* Linux dwc3_ep0_set_config: on the first SET_CONFIGURATION reset the
	 * non-control endpoint resources (XferRscIdx=2), reconfigure bulk EPs
	 * and only then enable them in DALEPENA. */
	dwc3_mask(DWC3_DALEPENA, bits, 0);
	dwc3_stop_bulk_ep(BULK_OUT_EP);
	dwc3_stop_bulk_ep(BULK_IN_EP);
	if (value == 0) {
		d->configured = 0;
	} else {
		int rc_sc = dwc3_ep_command(0, DWC3_DEPCMD_DEPSTARTCFG | DWC3_DEPCMD_PARAM(2), 0, 0, 0);
		int rc_out = dwc3_ep_configure(BULK_OUT_EP, DWC3_DEPCMD_TYPE_BULK, DWC3_HS_PACKET);
		int rc_in = dwc3_ep_configure(BULK_IN_EP, DWC3_DEPCMD_TYPE_BULK, DWC3_HS_PACKET);
		print("usb: setcfg %x startcfg=%d depcfg=%d/%d\n", (uint64_t)value,
		    (uint64_t)rc_sc, (uint64_t)rc_out, (uint64_t)rc_in);
		if (rc_sc || rc_out || rc_in) {
			d->configured = 0;
			dwc3_stall_ep0();
			return;
		}
		dwc3_mask(DWC3_DALEPENA, 0, bits);
		d->configured = 1;
	}
	print("usb: setcfg %x dalep=%x cfg=%d\n", (uint64_t)value,
	    (uint64_t)dwc3_reg(DWC3_DALEPENA), (uint64_t)d->configured);
	if (d->configured && d->pending_out_valid) {
		uint8_t *buf = d->pending_out_buf;
		uint32_t len = d->pending_out_len;
		d->pending_out_valid = 0;
		if (dwc3_start_bulk_out(buf, len)) {
			print("usb: setcfg pending bulkout failed\n");
		}
	}
	d->ep0_state = DWC3_EP0_SEND_STATUS;
}

static int dwc3_ep0_start_data_in(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint32_t n = d->ep0_length;
	d->ep[EP0_IN].buffer = dwc3_arena + 8192 + 512;
	if (n > 0 && d->ep0_buffer) {
		memcpy(d->ep[EP0_IN].buffer, d->ep0_buffer, n);
	}
	if (dwc3_start_trb(EP0_IN, DWC3_TRBCTL_CONTROL_DATA, n)) {
		return -1;
	}
	d->ep0_state = DWC3_EP0_DATA_SEND_DONE;
	return 0;
}

static void dwc3_handle_setup(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint64_t bufaddr = (uint64_t)(uintptr_t)d->ep[EP0_OUT].buffer;
	flush_dcache(bufaddr, bufaddr + 512);
	const uint8_t *s = d->ep[EP0_OUT].buffer;
	uint8_t type = s[0], request = s[1];
	uint16_t value = (uint16_t)(s[2] | (uint16_t)s[3] << 8);
	uint16_t index = (uint16_t)(s[4] | (uint16_t)s[5] << 8);
	uint16_t length = (uint16_t)(s[6] | (uint16_t)s[7] << 8);

	d->setup_count++;
	if (d->setup_count <= 20) {
		print("usb: setup %x %x %x %x %x\n", (uint64_t)type, (uint64_t)request,
		    (uint64_t)value, (uint64_t)index, (uint64_t)length);
	}
	d->ep0_three_stage = length != 0;
	if ((type & 0x60) == 0) {
		uint8_t recipient = type & 0x1f;
		if (recipient == 0 && request == 5 && value <= 127 && index == 0 && length == 0) {
			/* SET_ADDRESS */
			dwc3_mask(DWC3_DCFG, DWC3_DCFG_DEVADDR_MASK, DWC3_DCFG_DEVADDR(value));
			d->address = (uint8_t)value;
			d->ep0_state = DWC3_EP0_SEND_STATUS;
		} else if (recipient == 0 && request == 9 && value <= 1 && index == 0 && length == 0) {
			dwc3_set_configuration(value);
		} else if (recipient == 0 && request == 6 && (type & 0x80)) {
			if (dwc3_get_descriptor(value, length)) {
				dwc3_stall_ep0();
			} else {
				d->ep0_state = DWC3_EP0_DATA_SEND;
			}
		} else if (request == 0 && (type & 0x80)) {
			/* GET_STATUS: self-powered device, zero for interface/endpoint. */
			uint16_t status = recipient == 0 ? 1 : 0;
			d->status_word = status;
			d->ep0_buffer = (const uint8_t *)&d->status_word;
			d->ep0_length = length < 2 ? length : 2;
			d->ep0_state = DWC3_EP0_DATA_SEND;
		} else if (request == 8 && (type & 0x80)) {
			/* GET_CONFIGURATION */
			d->status_word = d->configured ? 1 : 0;
			d->ep0_buffer = (const uint8_t *)&d->status_word;
			d->ep0_length = length < 1 ? length : 1;
			d->ep0_state = DWC3_EP0_DATA_SEND;
		} else if (recipient == 1 && request == 10 && (type & 0x80)) {
			/* GET_INTERFACE */
			d->status_word = 0;
			d->ep0_buffer = (const uint8_t *)&d->status_word;
			d->ep0_length = length < 1 ? length : 1;
			d->ep0_state = DWC3_EP0_DATA_SEND;
		} else if (recipient == 2 && (request == 1 || request == 3) && value == 0) {
			/* CLEAR_FEATURE/SET_FEATURE(ENDPOINT_HALT) */
			uint8_t ep = (uint8_t)(((index & 0x7f) << 1) | ((index >> 7) & 1));
			if (ep < DWC3_NUM_EP) {
				dwc3_set_stall(ep, request == 3);
			}
			d->ep0_state = DWC3_EP0_SEND_STATUS;
		} else if (recipient == 1 && request == 11 && index == 0 && length == 0) {
			/* SET_INTERFACE alt 0 */
			if (value) {
				dwc3_stall_ep0();
			} else {
				d->ep0_state = DWC3_EP0_SEND_STATUS;
			}
		} else {
			dwc3_stall_ep0();
		}
		/* Start the data stage right away (Linux dwc3 ep0 flow), instead of
		 * waiting for XferNotReady(CONTROL_DATA); a queued not-ready event
		 * for the already-active endpoint is ignored by the handler. */
		if (d->ep0_state == DWC3_EP0_DATA_SEND &&
		    dwc3_ep0_start_data_in() != 0) {
			dwc3_stall_ep0();
		}
		return;
	}
	dwc3_stall_ep0();
}

static void dwc3_ep0_xfer_done(uint8_t ep)
{
	struct dwc3_gadget *d = &dwc3_g;
	switch (d->ep0_state) {
	case DWC3_EP0_SETUP:
		if (ep == EP0_OUT) {
			dwc3_handle_setup();
		} else {
			dwc3_stall_ep0();
		}
		break;
	case DWC3_EP0_RECV_STATUS_DONE:
	case DWC3_EP0_SEND_STATUS_DONE:
		dwc3_start_setup();
		break;
	case DWC3_EP0_SEND_STATUS:
	case DWC3_EP0_RECV_STATUS:
		/* While waiting for the controller to report the status stage,
		 * a new SETUP completion on EP0 OUT means the host restarted the
		 * control request (for example after a timeout). Parse the new
		 * SETUP packet instead of stalling EP0. */
		if (ep == EP0_OUT) {
			dwc3_handle_setup();
		} else {
			dwc3_stall_ep0();
		}
		break;
	case DWC3_EP0_DATA_SEND_DONE:
		d->ep0_state = DWC3_EP0_RECV_STATUS;
		break;
	case DWC3_EP0_DATA_RECV_DONE: {
		uint64_t bufaddr = (uint64_t)(uintptr_t)d->ep[EP0_OUT].buffer;
		flush_dcache(bufaddr, bufaddr + 512);
		if (d->ep0_read_buffer) {
			memcpy(d->ep0_read_buffer, d->ep[EP0_OUT].buffer,
			    d->ep0_read_length < 64 ? d->ep0_read_length : 64);
		}
		d->ep0_state = DWC3_EP0_SEND_STATUS;
		break;
	}
	default:
		dwc3_stall_ep0();
		break;
	}
}

static void dwc3_ep0_not_ready(uint8_t ep)
{
	struct dwc3_gadget *d = &dwc3_g;
	switch (d->ep0_state) {
	case DWC3_EP0_IDLE:
		if (ep == EP0_OUT) {
			dwc3_start_setup();
		}
		break;
	case DWC3_EP0_DATA_SEND:
		if (ep == EP0_IN) {
			if (dwc3_ep0_start_data_in() != 0) {
				dwc3_stall_ep0();
			}
		}
		break;
	case DWC3_EP0_DATA_RECV:
		if (ep == EP0_OUT) {
			d->ep[EP0_OUT].buffer = dwc3_arena + 8192;
			if (!dwc3_start_trb(EP0_OUT, DWC3_TRBCTL_CONTROL_DATA, 64)) {
				d->ep0_state = DWC3_EP0_DATA_RECV_DONE;
			} else {
				dwc3_stall_ep0();
			}
		}
		break;
	case DWC3_EP0_RECV_STATUS:
		if (ep == EP0_OUT) {
			d->ep[EP0_OUT].buffer = dwc3_arena + 8192;
			if (!dwc3_start_status(EP0_OUT)) {
				d->ep0_state = DWC3_EP0_RECV_STATUS_DONE;
			} else {
				dwc3_stall_ep0();
			}
		}
		break;
	case DWC3_EP0_SEND_STATUS:
		if (ep == EP0_IN) {
			d->ep[EP0_IN].buffer = dwc3_arena + 8192 + 512;
			if (!dwc3_start_status(EP0_IN)) {
				d->ep0_state = DWC3_EP0_SEND_STATUS_DONE;
			} else {
				dwc3_stall_ep0();
			}
		}
		break;
	default:
		break;
	}
}

static int dwc3_start_bulk_out(uint8_t *buf, uint32_t len)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint32_t trb_len;
	if (!d->configured || d->ep[BULK_OUT_EP].in_progress || buf == NULL || len == 0) {
		return -1;
	}
	/* DWC3 requires BUFSIZ of a bulk OUT TRB to be a multiple of
	 * MaxPacketSize; a short host packet still completes it via CSP. */
	trb_len = (len + DWC3_HS_PACKET - 1) & ~(DWC3_HS_PACKET - 1);
	if (trb_len > DWC3_MAX_XFER) {
		trb_len = DWC3_MAX_XFER;
	}
	d->ep[BULK_OUT_EP].buffer = buf;
	return dwc3_start_trb(BULK_OUT_EP, DWC3_TRBCTL_NORMAL, trb_len);
}

static void dwc3_bulk_out_done(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint8_t *trb = d->ep[BULK_OUT_EP].trb;
	uint32_t armed = d->ep[BULK_OUT_EP].length;
	uint32_t remaining = get32le(trb + 8) & DWC3_TRB_SIZE_MASK;
	uint32_t received = remaining <= armed ? armed - remaining : 0;
	uint8_t *buf = d->ep[BULK_OUT_EP].buffer;
	uint64_t addr = (uint64_t)(uintptr_t)buf;
	if (buf != NULL && armed) {
		flush_dcache(addr, addr + armed);
	}
	d->ep[BULK_OUT_EP].length = 0;
	dwc3_push_transfer(0x01, 1, received);
}

static void dwc3_bulk_in_done(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint8_t *trb = d->ep[BULK_IN_EP].trb;
	uint32_t armed = d->ep[BULK_IN_EP].length;
	uint32_t remaining = get32le(trb + 8) & DWC3_TRB_SIZE_MASK;
	uint32_t sent = remaining <= armed ? armed - remaining : 0;
	d->ep[BULK_IN_EP].length = 0;
	dwc3_push_transfer(0x81, 1, sent);
}

static void dwc3_handle_reset(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	d->reset_count++;
	for (uint8_t ep = BULK_OUT_EP; ep < DWC3_NUM_EP; ep++) {
		if (d->ep[ep].in_progress) {
			dwc3_ep_command(ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
			    DWC3_DEPCMD_PARAM((dwc3_reg(DWC3_DEPCMD(ep)) >> 16) & 0x7f), 0, 0, 0);
		}
		d->ep[ep].in_progress = 0;
		d->ep[ep].length = 0;
		dwc3_set_stall(ep, 0);
	}
	for (uint8_t ep = EP0_OUT; ep <= EP0_IN; ep++) {
		if (d->ep[ep].in_progress) {
			dwc3_ep_command(ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
			    DWC3_DEPCMD_PARAM((dwc3_reg(DWC3_DEPCMD(ep)) >> 16) & 0x7f), 0, 0, 0);
		}
		d->ep[ep].in_progress = 0;
		d->ep[ep].length = 0;
	}
	d->configured = 0;
	d->pending_out_valid = 0;
	d->address = 0;
	dwc3_mask(DWC3_DCFG, DWC3_DCFG_DEVADDR_MASK, 0);
	dwc3_wreg(DWC3_DALEPENA, DWC3_DALEPENA_EP(EP0_OUT) | DWC3_DALEPENA_EP(EP0_IN));
	d->ep0_state = DWC3_EP0_IDLE;
	dwc3_push_state(UsbDeviceStateDisconnected);
}

static void dwc3_handle_raw_event(uint32_t e)
{
	struct dwc3_gadget *d = &dwc3_g;
	d->event_count++;
	if (e == 0xaaaaaaaa) {
		return;                 /* unwritten slot: DMA did not land */
	}
	if (e & 1) {
		if (((e >> 1) & 0x7f) != 0) {
			return;         /* not a device event */
		}
		uint32_t type = (e >> 8) & 0xf;
		if (type == DWC3_DEVT_USBRST) {
			dwc3_handle_reset();
		} else if (type == DWC3_DEVT_CONNECTDONE) {
			d->connect_count++;
			d->speed = (uint8_t)(dwc3_reg(DWC3_DSTS) & DWC3_DSTS_CONNECTSPD);
			d->ep[EP0_OUT].in_progress = 0;
			dwc3_start_setup();
			dwc3_push_state(UsbDeviceStateConnected);
		} else if (type == DWC3_DEVT_DISCONN) {
			d->configured = 0;
			d->ep[BULK_OUT_EP].in_progress = 0;
			d->ep[BULK_IN_EP].in_progress = 0;
			d->pending_out_valid = 0;
			dwc3_push_state(UsbDeviceStateDisconnected);
		}
		return;
	}
	uint8_t ep = (uint8_t)((e >> 1) & 0x1f);
	uint8_t kind = (uint8_t)((e >> 6) & 0xf);
	uint8_t status = (uint8_t)((e >> 12) & 0xf);
	if (ep >= DWC3_NUM_EP) {
		return;
	}
	{
		static uint32_t ep0_evt_trace;
		if (ep <= EP0_IN && ep0_evt_trace < 120) {
			ep0_evt_trace++;
			print("usb: ep0 evt e=%x ep=%x k=%x st=%x s=%x ip=%x\n",
			    (uint64_t)e, (uint64_t)ep, (uint64_t)kind,
			    (uint64_t)status, (uint64_t)d->ep0_state,
			    (uint64_t)d->ep[ep].in_progress);
		}
	}
	if (kind == DWC3_DEPEVT_XFERCOMPLETE) {
		int ok = !(status & DWC3_DEPEVT_STATUS_BUSERR);
		d->ep[ep].in_progress = 0;
		if (ep <= EP0_IN) {
			if (ok) {
				dwc3_ep0_xfer_done(ep);
			} else {
				dwc3_stall_ep0();
			}
		} else if (ep == BULK_OUT_EP) {
			if (ok) {
				dwc3_bulk_out_done();
			} else {
				d->ep[ep].length = 0;
				dwc3_push_transfer(0x01, 0, 0);
			}
		} else if (ep == BULK_IN_EP) {
			if (ok) {
				dwc3_bulk_in_done();
			} else {
				d->ep[ep].length = 0;
				dwc3_push_transfer(0x81, 0, 0);
			}
		}
	} else if (kind == DWC3_DEPEVT_XFERNOTREADY) {
		if (d->ep[ep].in_progress) {
			return;
		}
		if (ep <= EP0_IN) {
			dwc3_ep0_not_ready(ep);
		}
	}
}

static void dwc3_poll(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	static uint32_t poll_no;
	uint32_t pn = poll_no++;
	uint32_t count = dwc3_reg(DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
	if (count > DWC3_EVENT_BYTES) {
		count = DWC3_EVENT_BYTES;
	}
	if (count) {
		if (d->event_count < 8) {
			print("usb: poll %x events count=%x\n", (uint64_t)pn, (uint64_t)count);
		}
		flush_dcache((uint64_t)(uintptr_t)d->events, (uint64_t)(uintptr_t)d->events + DWC3_EVENT_BYTES);
		__asm__ volatile ("dmb oshld" ::: "memory");
		for (uint32_t n = 0; n < count; n += 4) {
			uint32_t e = get32le(d->events + d->event_offset);
			if (d->event_count < 8) {
				print("usb: poll %x evt %x\n", (uint64_t)pn, (uint64_t)e);
			}
			dwc3_handle_raw_event(e);
			d->event_offset = (d->event_offset + 4) % DWC3_EVENT_BYTES;
		}
		dwc3_wreg(DWC3_GEVNTCOUNT(0), count);
		__asm__ volatile ("dsb sy" ::: "memory");
	}
	/* Keep console traffic low while waiting: one register snapshot every
	 * 0.5 s also proves whether the CPU is still alive. */
	{
		static uint64_t last_diag;
		static uint32_t diag_count;
		uint64_t now = dwc3_ticks();
		if (d->event_count == 0 && diag_count < 16 &&
		    (!last_diag || now - last_diag > dwc3_hz() / 2)) {
			last_diag = now;
			diag_count++;
			print("usb: poll %x cnt=%x siz=%x devten=%x dsts=%x dctl=%x\n",
			    (uint64_t)pn, (uint64_t)dwc3_reg(DWC3_GEVNTCOUNT(0)),
			    (uint64_t)dwc3_reg(DWC3_GEVNTSIZ(0)), (uint64_t)dwc3_reg(DWC3_DEVTEN),
			    (uint64_t)dwc3_reg(DWC3_DSTS), (uint64_t)dwc3_reg(DWC3_DCTL));
		}
	}
}

static efi_status dwc3_send(uint8_t endpoint, uint64_t size, void *buffer)
{
	struct dwc3_gadget *d = &dwc3_g;
	if (size > DWC3_MAX_XFER || buffer == NULL) {
		return EFI_DEVICE_ERROR;
	}
	if (endpoint == 0x01) {
		if (d->ep[BULK_OUT_EP].in_progress) {
			return EFI_DEVICE_ERROR;
		}
		if (!d->configured) {
			/* The loader arms EP OUT as soon as it sees connect, before
			 * SET_CONFIGURATION; remember it and start it there. */
			d->pending_out_buf = (uint8_t *)buffer;
			d->pending_out_len = (uint32_t)size;
			d->pending_out_valid = 1;
			return 0;
		}
		return dwc3_start_bulk_out((uint8_t *)buffer, (uint32_t)size) ?
		    EFI_DEVICE_ERROR : 0;
	}
	if (endpoint == 0x81) {
		if (d->ep[BULK_IN_EP].in_progress || !d->configured) {
			return EFI_DEVICE_ERROR;
		}
		d->ep[BULK_IN_EP].buffer = (uint8_t *)buffer;
		return dwc3_start_trb(BULK_IN_EP, DWC3_TRBCTL_NORMAL, (uint32_t)size) ?
		    EFI_DEVICE_ERROR : 0;
	}
	return EFI_DEVICE_ERROR;
}

static efi_status EFIAPI dwc3_handle_event(uint32_t *event, uint64_t *size, usb_device_event_data *data)
{
	dwc3_poll();
	if (dwc3_evq_head != dwc3_evq_tail) {
		uint32_t idx = dwc3_evq_head % DWC3_EVQ;
		*event = dwc3_evq_type[idx];
		*data = dwc3_evq_data[idx];
		dwc3_evq_head++;
	} else {
		*event = UsbDeviceEventNoEvent;
		memset(data, 0, sizeof(*data));
	}
	if (size) {
		*size = 0;
	}
	return 0;
}

static efi_status EFIAPI dwc3_allocate_transfer_buffer(uint64_t size, void **buffer)
{
	static int which;
	if (size > DWC3_MAX_XFER || buffer == NULL) {
		return EFI_BUFFER_TOO_SMALL;
	}
	*buffer = which++ == 0 ? dwc3_rx_mem : dwc3_tx_mem;
	return 0;
}
static efi_status EFIAPI dwc3_free_transfer_buffer(void *buffer)
{
	(void)buffer;
	return 0;
}
static efi_status dwc3_stop(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	for (uint8_t ep = BULK_OUT_EP; ep < DWC3_NUM_EP; ep++) {
		if (d->ep[ep].in_progress) {
			dwc3_ep_command(ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
			    DWC3_DEPCMD_PARAM((dwc3_reg(DWC3_DEPCMD(ep)) >> 16) & 0x7f), 0, 0, 0);
		}
		d->ep[ep].in_progress = 0;
		d->ep[ep].length = 0;
	}
	dwc3_wreg(DWC3_DEVTEN, 0);
	dwc3_dctl_update(DWC3_DCTL_RUN_STOP, 0);
	dwc3_wait_bits(DWC3_DSTS, DWC3_DSTS_DEVCTRLHLT, DWC3_DSTS_DEVCTRLHLT, 500);
	dwc3_wr(DWC3_QSCRATCH + QSCRATCH_HS_PHY_CTRL,
	    dwc3_rd(DWC3_QSCRATCH + QSCRATCH_HS_PHY_CTRL) & ~(UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL));
	dwc3_wr(DWC3_QSCRATCH + QSCRATCH_SS_PHY_CTRL,
	    dwc3_rd(DWC3_QSCRATCH + QSCRATCH_SS_PHY_CTRL) & ~LANE0_PWR_PRESENT);
	d->pending_out_valid = 0;
	d->configured = 0;
	dwc3_evq_head = dwc3_evq_tail = 0;
	return 0;
}
static efi_status dwc3_abort_xfer(uint8_t endpoint)
{
	struct dwc3_gadget *d = &dwc3_g;
	uint8_t ep = endpoint == 0x81 ? BULK_IN_EP : endpoint == 0x01 ? BULK_OUT_EP : 0xff;
	if (ep < DWC3_NUM_EP) {
		if (d->ep[ep].in_progress) {
			dwc3_ep_command(ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
			    DWC3_DEPCMD_PARAM((dwc3_reg(DWC3_DEPCMD(ep)) >> 16) & 0x7f), 0, 0, 0);
		}
		d->ep[ep].in_progress = 0;
	}
	return 0;
}
static efi_status dwc3_set_endpoint_stall_state(uint8_t endpoint, uint8_t state)
{
	uint8_t ep = endpoint == 0x81 ? BULK_IN_EP : endpoint == 0x01 ? BULK_OUT_EP : 0xff;
	if (ep < DWC3_NUM_EP) {
		dwc3_set_stall(ep, state != 0);
	}
	return 0;
}

static int dwc3_takeover(void)
{
	struct dwc3_gadget *d = &dwc3_g;
	struct dwc3_saved_regs *s = &dwc3_saved;
	uint32_t id = dwc3_reg(DWC3_GSNPSID);

	if (!id || id == 0xffffffffu) {
		print("usb: dwc3 bad GSNPSID=%x\n", (uint64_t)id);
		return -2;
	}
	/* Snapshot what ConfigUsb / firmware left configured. */
	s->gsbuscfg0 = dwc3_reg(DWC3_GSBUSCFG0);
	s->gsbuscfg1 = dwc3_reg(DWC3_GSBUSCFG1);
	s->gctl = dwc3_reg(DWC3_GCTL);
	s->guctl = dwc3_reg(DWC3_GUCTL);
	s->guctl1 = dwc3_reg(DWC3_GUCTL1);
	s->guctl2 = dwc3_reg(DWC3_GUCTL2);
	s->gusb2phycfg = dwc3_reg(DWC3_GUSB2PHYCFG(0));
	s->gusb3pipectl = dwc3_reg(DWC3_GUSB3PIPECTL(0));
	s->gfladj = dwc3_reg(DWC3_GFLADJ);
	s->dcfg = dwc3_reg(DWC3_DCFG);
	s->gsnpsid = id;
	uint32_t qs_hs = dwc3_rd(DWC3_QSCRATCH + QSCRATCH_HS_PHY_CTRL);
	uint32_t qs_ss = dwc3_rd(DWC3_QSCRATCH + QSCRATCH_SS_PHY_CTRL);
	print("usb: dwc3 pre id=%x gctl=%x dcfg=%x phy2=%x gsbus=%x/%x qs=%x/%x\n",
	    (uint64_t)id, (uint64_t)s->gctl, (uint64_t)s->dcfg, (uint64_t)s->gusb2phycfg,
	    (uint64_t)s->gsbuscfg0, (uint64_t)s->gsbuscfg1, (uint64_t)qs_hs, (uint64_t)qs_ss);

	/* Carve the DMA arena: events, one 64-byte-aligned TRB per endpoint, EP0 buffers. */
	memset(d, 0, sizeof(*d));
	d->events = dwc3_arena;
	d->event_offset = 0;
	memset(d->events, 0xaa, DWC3_EVENT_BYTES);
	flush_dcache((uint64_t)(uintptr_t)d->events, (uint64_t)(uintptr_t)d->events + DWC3_EVENT_BYTES);
	uint8_t *trbs = dwc3_arena + DWC3_EVENT_BYTES;
	for (uint8_t ep = 0; ep < DWC3_NUM_EP; ep++) {
		d->ep[ep].trb = trbs + (uint32_t)ep * 64;
	}
	d->ep[EP0_OUT].buffer = dwc3_arena + 8192;
	d->ep[EP0_IN].buffer = dwc3_arena + 8192 + 512;

	/* Stop firmware's engine, then force VBUS/session-valid for device mode. */
	dwc3_dctl_update(DWC3_DCTL_RUN_STOP, 0);
	dwc3_wait_bits(DWC3_DSTS, DWC3_DSTS_DEVCTRLHLT, DWC3_DSTS_DEVCTRLHLT, 500);
	dwc3_wr(DWC3_QSCRATCH + QSCRATCH_SS_PHY_CTRL,
	    dwc3_rd(DWC3_QSCRATCH + QSCRATCH_SS_PHY_CTRL) | LANE0_PWR_PRESENT);
	dwc3_wr(DWC3_QSCRATCH + QSCRATCH_HS_PHY_CTRL,
	    dwc3_rd(DWC3_QSCRATCH + QSCRATCH_HS_PHY_CTRL) | UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL);
	__asm__ volatile ("dsb sy" ::: "memory");

	/* Device-side soft reset; firmware keeps PHY power, clocks and tuning. */
	dwc3_dctl_update(DWC3_DCTL_RUN_STOP, DWC3_DCTL_CSFTRST);
	if (dwc3_wait_bits(DWC3_DCTL, DWC3_DCTL_CSFTRST, 0, 1000)) {
		print("usb: dwc3 soft reset timeout dctl=%x\n", (uint64_t)dwc3_reg(DWC3_DCTL));
		return -4;
	}
	dwc3_delay_us(50000);

	/* Match the vendor UsbfnDwc3Dxe low-level setup on davinci. */
	dwc3_wreg(DWC3_GSBUSCFG0, s->gsbuscfg0 | 0xeu);
	dwc3_wreg(DWC3_GSBUSCFG1, (s->gsbuscfg1 & ~0xf00u) | 0xe00u);
	dwc3_wreg(DWC3_GUCTL, s->guctl);
	dwc3_wreg(DWC3_GUCTL1, s->guctl1);
	dwc3_wreg(DWC3_GUCTL2, s->guctl2);
	dwc3_wreg(DWC3_GUSB2PHYCFG(0), s->gusb2phycfg &
	    ~(DWC3_GUSB2PHYCFG_PHYSOFTRST | DWC3_GUSB2PHYCFG_SUSPHY | DWC3_GUSB2PHYCFG_ENBLSLPM));
	dwc3_wreg(DWC3_GUSB3PIPECTL(0), s->gusb3pipectl & ~DWC3_GUSB3PIPECTL_PHYSOFTRST);
	dwc3_wreg(DWC3_GFLADJ, s->gfladj);
	/* Vendor init: PWRDNSCALE=2, U2RSTECN, device mode. */
	uint32_t gctl = (s->gctl & 0x7ffffu) | 0x100000u | DWC3_GCTL_U2RSTECN |
	    DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_DEVICE) | 1u /* DSBLCLKGTNG */;
	dwc3_wreg(DWC3_GCTL, gctl);
	dwc3_wreg(DWC3_DCFG, (s->dcfg & ~(DWC3_DCFG_DEVADDR_MASK | DWC3_DCFG_SPEED_MASK | DWC3_DCFG_LPM_CAP)) |
	    DWC3_DCFG_LPM_CAP | DWC3_DCFG_HIGHSPEED);
	/* Vendor init: DCTL HIRD threshold bits (RunStop stays 0 here). */
	{
		uint32_t dctl = dwc3_reg(DWC3_DCTL);
		dctl = (dctl | 0x00f00000u);
		dctl = (dctl & ~(0x1f000000u | DWC3_DCTL_ULSTCHNGREQ_MASK)) | 0x10000000u;
		dwc3_wreg(DWC3_DCTL, dctl);
	}
	/* Vendor init: static TX FIFO layout (FIFO1..6 = 0x184, FIFO7..15 = 0x82). */
	{
		uint32_t f0 = dwc3_reg(DWC3_GTXFIFOSIZ(0));
		uint32_t depth = f0 & 0xffffu;
		if (depth == 0 || depth > 0x400u) {
			depth = 0x82u;
			dwc3_wreg(DWC3_GTXFIFOSIZ(0), depth);
		}
		for (uint32_t i = 1; i < 16; i++) {
			uint32_t size = i < 7 ? 0x184u : 0x82u;
			dwc3_wreg(DWC3_GTXFIFOSIZ(i), (depth << 16) | size);
			depth += size;
		}
		print("usb: dwc3 fifo0=%x depth=%x grx=%x\n", (uint64_t)f0,
		    (uint64_t)depth, (uint64_t)dwc3_reg(0xc380));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	/* Vendor dwc3_msm_qscratch_reg_init: enable master clock for the core's
	 * internal RAMs (QSCRATCH CGCTL bits 3 and 4) or RAM clock gating kills
	 * BAM/GSI and endpoint FIFO accesses. */
	{
		volatile uint32_t *cg = (volatile uint32_t *)(uintptr_t)(DWC3_QSCRATCH + 0x28);
		uint32_t c0 = *cg;
		*cg = c0 | 0x18u;
		__asm__ volatile ("dsb sy" ::: "memory");
		print("usb: cgctl %x->%x\n", (uint64_t)c0, (uint64_t)*cg);
	}
	/* davinci DT has qcom,select-utmi-as-pipe-clk (no USB3 PHY). */
	{
		volatile uint32_t *qg = (volatile uint32_t *)(uintptr_t)(DWC3_QSCRATCH + QSCRATCH_GENERAL_CFG);
		uint32_t q0 = *qg;
		*qg = q0 | (1u << 8);
		__asm__ volatile ("dsb sy" ::: "memory"); dwc3_delay_us(200);
		uint32_t q1 = *qg;
		*qg = q1 | (1u << 0) | (1u << 3);
		__asm__ volatile ("dsb sy" ::: "memory"); dwc3_delay_us(200);
		uint32_t q2 = *qg;
		*qg = q2 & ~(1u << 8);
		__asm__ volatile ("dsb sy" ::: "memory"); dwc3_delay_us(200);
		uint32_t q3 = *qg;
		print("usb: qgen %x->%x->%x->%x gctl_rb=%x\n", (uint64_t)q0, (uint64_t)q1,
		    (uint64_t)q2, (uint64_t)q3, (uint64_t)dwc3_reg(DWC3_GCTL));
	}

	uint64_t ev = (uint64_t)(uintptr_t)d->events;
	dwc3_wreg(DWC3_GEVNTADRLO(0), (uint32_t)ev);
	dwc3_wreg(DWC3_GEVNTADRHI(0), (uint32_t)(ev >> 32));
	/* q1n1 platform polled setup: mask the DWC3 interrupt line (we have no IRQ
	 * handler; an asserted level IRQ would storm as soon as DAIF is unmasked),
	 * but events still queue in the event buffer. Explicitly acknowledge count 0. */
	dwc3_wreg(DWC3_GEVNTSIZ(0), DWC3_GEVNTSIZ_INTMASK | DWC3_EVENT_BYTES);
	dwc3_wreg(DWC3_GEVNTCOUNT(0), 0);
	__asm__ volatile ("dsb sy" ::: "memory");

	if (dwc3_ep_command(0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0)) {
		return -6;
	}
	if (dwc3_ep_configure(EP0_OUT, DWC3_DEPCMD_TYPE_CONTROL, 64) ||
	    dwc3_ep_configure(EP0_IN, DWC3_DEPCMD_TYPE_CONTROL, 64) ||
	    dwc3_ep_configure(BULK_OUT_EP, DWC3_DEPCMD_TYPE_BULK, DWC3_HS_PACKET) ||
	    dwc3_ep_configure(BULK_IN_EP, DWC3_DEPCMD_TYPE_BULK, DWC3_HS_PACKET)) {
		return -7;
	}
	dwc3_wreg(DWC3_DALEPENA, DWC3_DALEPENA_EP(EP0_OUT) | DWC3_DALEPENA_EP(EP0_IN));
	dwc3_wreg(DWC3_DEVTEN, DWC3_DEVTEN_DISCONNEVTEN | DWC3_DEVTEN_USBRSTEN | DWC3_DEVTEN_CONNECTDONEEN);
	__asm__ volatile ("dsb sy" ::: "memory");
	d->ep0_state = DWC3_EP0_IDLE;

	dwc3_dctl_update(0, DWC3_DCTL_RUN_STOP);
	if (dwc3_wait_bits(DWC3_DSTS, DWC3_DSTS_DEVCTRLHLT, 0, 500)) {
		print("usb: dwc3 run timeout dsts=%x dctl=%x\n", (uint64_t)dwc3_reg(DWC3_DSTS),
		    (uint64_t)dwc3_reg(DWC3_DCTL));
		return -9;
	}
	print("usb: dwc3 pa arena=%x/%x ev=%x/%x trb=%x/%x buf=%x/%x\n",
	    (uint64_t)(uintptr_t)dwc3_arena, dwc3_va_to_pa((uint64_t)(uintptr_t)dwc3_arena),
	    (uint64_t)(uintptr_t)d->events, dwc3_va_to_pa((uint64_t)(uintptr_t)d->events),
	    (uint64_t)(uintptr_t)d->ep[EP0_OUT].trb, dwc3_va_to_pa((uint64_t)(uintptr_t)d->ep[EP0_OUT].trb),
	    (uint64_t)(uintptr_t)d->ep[EP0_OUT].buffer, dwc3_va_to_pa((uint64_t)(uintptr_t)d->ep[EP0_OUT].buffer));
	print("usb: dwc3 up id=%x gctl=%x dcfg=%x dctl=%x dsts=%x devten=%x siz=%x cnt=%x phy2=%x qs=%x/%x\n",
	    (uint64_t)id, (uint64_t)dwc3_reg(DWC3_GCTL), (uint64_t)dwc3_reg(DWC3_DCFG),
	    (uint64_t)dwc3_reg(DWC3_DCTL), (uint64_t)dwc3_reg(DWC3_DSTS),
	    (uint64_t)dwc3_reg(DWC3_DEVTEN), (uint64_t)dwc3_reg(DWC3_GEVNTSIZ(0)),
	    (uint64_t)dwc3_reg(DWC3_GEVNTCOUNT(0)),
	    (uint64_t)dwc3_reg(DWC3_GUSB2PHYCFG(0)),
	    (uint64_t)dwc3_rd(DWC3_QSCRATCH + QSCRATCH_HS_PHY_CTRL),
	    (uint64_t)dwc3_rd(DWC3_QSCRATCH + QSCRATCH_SS_PHY_CTRL));
	return 0;
}

static efi_status dwc3_start_ex(usb_device_descriptor_set *set)
{
	int rc = dwc3_takeover();
	if (rc) {
		print("usb: dwc3 takeover failed rc=%d\n", (uint64_t)(-rc));
		return EFI_DEVICE_ERROR;
	}
	/* takeover() zeroes dwc3_g, so install the descriptor set only after it. */
	dwc3_g.desc_set = set;
	return 0;
}

static usb_device_protocol dwc3_usb_protocol = {
	.revision = 1,
	.start = NULL,
	.send = dwc3_send,
	.handle_event = dwc3_handle_event,
	.allocate_transfer_buffer = dwc3_allocate_transfer_buffer,
	.free_transfer_buffer = dwc3_free_transfer_buffer,
	.stop = dwc3_stop,
	.abort_xfer = dwc3_abort_xfer,
	.set_endpoint_stall_state = dwc3_set_endpoint_stall_state,
	.start_ex = dwc3_start_ex,
};
