#ifndef _ANNIBALE_IPA_GSI_INC_
#define _ANNIBALE_IPA_GSI_INC_

/*
 * GSI 5.5 register transport for the IPA AP execution environment (EE 0).
 *
 * Offsets and field layouts match K90 gsim.ko gsihal_reg_objs row 12 (0xc, GSI_VER_5_5, selected by
 * ipam.ko ipa3_get_gsi_ver(0x18)), resolved for EE 0 (window 0x14000..0x25fff). Global registers
 * below 0x14000 (including GSI_CFG and GSI_MCS_CFG) belong to TrustZone PAS 15 on IPA >= 4.0 and are
 * untouched by HLOS. Channel/event allocation follows gsi_alloc_ap_channel()/gsi_alloc_evt_ring():
 * write ALLOCATE, wait for ALLOCATED, program context, and prime the ring.
 */

#define GSI_EE0_MIN_OFF                 0x14000u
#define GSI_REG_STATUS                  0x25000u
#define GSI_REG_CH_CMD                  0x25008u
#define GSI_REG_EV_CH_CMD               0x25010u
#define GSI_REG_HW_PARAM_2              0x25040u
#define GSI_REG_SW_VERSION              0x25044u
#define GSI_REG_HW_PARAM_4              0x25050u
#define GSI_REG_CNTXT_TYPE_IRQ          0x25080u
#define GSI_REG_SRC_GSI_CH_IRQ          0x25090u
#define GSI_REG_SRC_GSI_CH_IRQ_CLR      0x25098u
#define GSI_REG_SRC_EV_CH_IRQ           0x2509cu
#define GSI_REG_SRC_EV_CH_IRQ_CLR       0x250a4u
#define GSI_REG_CNTXT_INTSET            0x25220u
#define GSI_REG_CNTXT_MSI_BASE_LSB      0x25230u
#define GSI_REG_CNTXT_MSI_BASE_MSB      0x25234u
#define GSI_REG_ERROR_LOG               0x25240u
#define GSI_REG_CNTXT_SCRATCH_0         0x25400u
#define GSI_REG_CH_CNTXT_0(k)           (0x14000u + 0x80u * (k))
#define GSI_REG_CH_CNTXT_1(k)           (0x14004u + 0x80u * (k))
#define GSI_REG_CH_CNTXT_2(k)           (0x14008u + 0x80u * (k))
#define GSI_REG_CH_CNTXT_3(k)           (0x1400cu + 0x80u * (k))
#define GSI_REG_CH_CNTXT(k, w)          (0x14000u + 0x80u * (k) + 4u * (w))
#define GSI_REG_CH_QOS(k)               (0x14048u + 0x80u * (k))
#define GSI_REG_CH_SCRATCH(k, w)        (0x14060u + 0x80u * (k) + 4u * (w))
#define GSI_REG_EV_CNTXT_0(k)           (0x1c000u + 0x80u * (k))
#define GSI_REG_EV_CNTXT_1(k)           (0x1c004u + 0x80u * (k))
#define GSI_REG_EV_CNTXT_2(k)           (0x1c008u + 0x80u * (k))
#define GSI_REG_EV_CNTXT_3(k)           (0x1c00cu + 0x80u * (k))
#define GSI_REG_EV_CNTXT_4(k)           (0x1c010u + 0x80u * (k))
#define GSI_REG_EV_CNTXT_5(k)           (0x1c014u + 0x80u * (k))
#define GSI_REG_EV_CNTXT(k, w)          (0x1c000u + 0x80u * (k) + 4u * (w))
#define GSI_REG_EV_CNTXT_8(k)           GSI_REG_EV_CNTXT(k, 8u)
#define GSI_REG_CH_DOORBELL_0(k)        (0x24000u + 0x8u * (k))
#define GSI_REG_CH_DOORBELL_1(k)        (0x24004u + 0x8u * (k))
#define GSI_REG_EV_DOORBELL_0(k)        (0x24800u + 0x8u * (k))
#define GSI_REG_EV_DOORBELL_1(k)        (0x24804u + 0x8u * (k))

#define GSI_STATUS_ENABLED              (1u << 0)
#define GSI_INTR_IRQ                    (1u << 0)
/* CH_CMD / EV_CH_CMD: opcode in bits 31:24, channel id in bits 7:0. */
#define GSI_CMD_ALLOCATE                0x00u
#define GSI_CMD_START                   0x01u
#define GSI_CMD_STOP                    0x02u
#define GSI_CMD_RESET                   0x09u
#define GSI_CMD_DE_ALLOC                0x0au
#define GSI_CMD(op, ch)                 (((uint32_t)(op) << 24) | ((ch) & 0xffu))
/* CNTXT_0 chstate (bits 23:20): gsi_chan_state / gsi_evt_ring_state in vendor gsi.h. */
#define GSI_CHSTATE_SHIFT               20u
#define GSI_CHSTATE_MASK                0xfu
#define GSI_STATE_NOT_ALLOCATED         0u
#define GSI_STATE_ALLOCATED             1u
#define GSI_STATE_STARTED               2u
#define GSI_STATE_STOPPED               3u
#define GSI_STATE_STOP_IN_PROC          4u
#define GSI_STATE_FLOW_CONTROL          5u
#define GSI_STATE_ERROR                 0xfu
/* CH_k_CNTXT_0 (v3.0+): protocol bits 6:0, direction bit 7, EE bits 11:8, chid bits 19:12. */
#define GSI_CH0_PROT_GPI                0x2u
#define GSI_CH0_DIR_TO_GSI              (1u << 7)
#define GSI_CH0_ELEMENT_16B             (16u << 24)
/* CH_k_CNTXT_1 (v3.0+): ring length bits 23:0, erindex bits 31:24. */
#define GSI_CH1_ERINDEX_SHIFT           24u
/* EV_CH_k_CNTXT_0 (v3.0+): chtype bits 6:0, intype bit 7, element size bits 31:24. */
#define GSI_EV0_CHTYPE_GPI_EV           0x2u
#define GSI_EV0_INTYPE_IRQ              (1u << 7)
#define GSI_EV0_ELEMENT_16B             (16u << 24)
/* QOS (v3.0+): wrr_weight bits 3:0, prefetch_mode bits 13:10, empty_thr bits 23:16, db_in_bytes bit 24. */
#define GSI_QOS_WRR_WAN                 1u
#define GSI_QOS_WRR_CMD                 15u
#define GSI_QOS_PREFETCH_ESCAPE_ONLY    (1u << 10)
#define GSI_QOS_PREFETCH_SMART          (2u << 10)
#define GSI_QOS_EMPTY_THR(n)            (((uint32_t)(n) & 0xffu) << 16)
#define GSI_QOS_DB_IN_BYTES             (1u << 24)
#define GSI_QOS_WAN_DEFAULT             (GSI_QOS_DB_IN_BYTES | GSI_QOS_EMPTY_THR(3u) | GSI_QOS_PREFETCH_SMART | GSI_QOS_WRR_WAN)
#define GSI_QOS_CMD_DEFAULT             (GSI_QOS_DB_IN_BYTES | GSI_QOS_PREFETCH_ESCAPE_ONLY | GSI_QOS_WRR_CMD)

#define IPA_GSI_AP_EE                   0u
#define IPA_GSI_WAN_TX_CH               11u
#define IPA_GSI_WAN_RX_CH               1u
#define IPA_GSI_CMD_TX_CH               12u
#define IPA_GSI_MHI_EV_START            9u
#define IPA_GSI_MHI_EV_END              11u
#define IPA_GSI_RING_ALLOC_POLLS        2000u
#define IPA_GSI_STOP_RETRIES            8u

/* Register accessors; the host fixture substitutes a simulated register file. */
#ifndef IPA_GSI_HOST_TEST
static vm_offset_t ipa_gsi_vbase;
static uint32_t
ipa_gsi_rd(uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(ipa_gsi_vbase + off);
	__builtin_arm_dsb(0xf);
	return v;
}
static void
ipa_gsi_wr(uint32_t off, uint32_t v)
{
	__builtin_arm_dsb(0xf);
	*(volatile uint32_t *)(ipa_gsi_vbase + off) = v;
	__builtin_arm_dsb(0xf);
}
#else
uint32_t ipa_gsi_host_rd(uint32_t off);
void ipa_gsi_host_wr(uint32_t off, uint32_t v);
static uint32_t ipa_gsi_rd(uint32_t off) { return ipa_gsi_host_rd(off); }
static void ipa_gsi_wr(uint32_t off, uint32_t v) { ipa_gsi_host_wr(off, v); }
#endif

static uint32_t
annibale_gsi_chstate(uint32_t cntxt0_off)
{
	return (ipa_gsi_rd(cntxt0_off) >> GSI_CHSTATE_SHIFT) & GSI_CHSTATE_MASK;
}

/* GSI 5.5 aligns a ring to the next power of two and allows fewer than 64K elements. */
static bool
ipa_gsi_ring_valid(uint64_t base, uint32_t len)
{
	if (len == 0 || (len & 15u) != 0 || len / 16u >= 65536u) {
		return false;
	}
	uint32_t alignment = 16u;
	while (alignment < len) {
		alignment <<= 1;
	}
	return (base & (alignment - 1u)) == 0;
}

/*
 * Allocate an event ring: ALLOCATE command, wait for ALLOCATED, then program the context and prime
 * the write pointer to the last element. Returns 0 on success, EBUSY on timeout, EINVAL on bad id.
 */
static int
annibale_gsi_evt_ring_alloc(unsigned ring, uint64_t base_pa, uint32_t ring_len)
{
	uint32_t cntxt0 = GSI_REG_EV_CNTXT_0(ring);

	if (ring >= 31u || (ring >= IPA_GSI_MHI_EV_START && ring <= IPA_GSI_MHI_EV_END) ||
	    !ipa_gsi_ring_valid(base_pa, ring_len)) {
		return EINVAL;
	}
	ipa_gsi_wr(GSI_REG_EV_CH_CMD, GSI_CMD(GSI_CMD_ALLOCATE, ring));
	for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
		if (annibale_gsi_chstate(cntxt0) == GSI_STATE_ALLOCATED) {
			break;
		}
		if (i + 1u == IPA_GSI_RING_ALLOC_POLLS) {
			return EBUSY;
		}
	}
	ipa_gsi_wr(cntxt0, GSI_EV0_CHTYPE_GPI_EV | GSI_EV0_INTYPE_IRQ | GSI_EV0_ELEMENT_16B);
	ipa_gsi_wr(GSI_REG_EV_CNTXT_1(ring), ring_len);
	ipa_gsi_wr(GSI_REG_EV_CNTXT_2(ring), (uint32_t)(base_pa & 0xffffffffu));
	ipa_gsi_wr(GSI_REG_EV_CNTXT_3(ring), (uint32_t)(base_pa >> 32));
	/* Zero moderation, MSI vector/address, and DDR RP-update address (gsi_program_evt_ring_ctx()). */
	for (unsigned w = 8u; w <= 13u; w++) {
		ipa_gsi_wr(GSI_REG_EV_CNTXT(ring, w), 0u);
	}
	/* Prime: write pointer to the last element, MSB before LSB (gsi_prime_evt_ring()). */
	uint64_t wp = base_pa + (ring_len - 16u);
	ipa_gsi_wr(GSI_REG_EV_DOORBELL_1(ring), (uint32_t)(wp >> 32));
	ipa_gsi_wr(GSI_REG_EV_DOORBELL_0(ring), (uint32_t)(wp & 0xffffffffu));
	return 0;
}

/*
 * Allocate a WAN channel: ALLOCATE command, wait for ALLOCATED, then program the context. dir_to_gsi
 * selects the AP transmit direction; erindex binds the completion event ring.
 */
static int
annibale_gsi_channel_alloc(unsigned ch, bool dir_to_gsi, unsigned erindex,
    uint64_t base_pa, uint32_t ring_len)
{
	uint32_t cntxt0 = GSI_REG_CH_CNTXT_0(ch);
	uint32_t ch0;

	if (ch >= 36u || !ipa_gsi_ring_valid(base_pa, ring_len) || erindex >= 31u) {
		return EINVAL;
	}
	ipa_gsi_wr(GSI_REG_CH_CMD, GSI_CMD(GSI_CMD_ALLOCATE, ch));
	for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
		if (annibale_gsi_chstate(cntxt0) == GSI_STATE_ALLOCATED) {
			break;
		}
		if (i + 1u == IPA_GSI_RING_ALLOC_POLLS) {
			return EBUSY;
		}
	}
	ch0 = GSI_CH0_PROT_GPI | GSI_CH0_ELEMENT_16B | (dir_to_gsi ? GSI_CH0_DIR_TO_GSI : 0u);
	ipa_gsi_wr(cntxt0, ch0);
	ipa_gsi_wr(GSI_REG_CH_CNTXT_1(ch), (ring_len & 0xffffffu) | (erindex << GSI_CH1_ERINDEX_SHIFT));
	ipa_gsi_wr(GSI_REG_CH_CNTXT_2(ch), (uint32_t)(base_pa & 0xffffffffu));
	ipa_gsi_wr(GSI_REG_CH_CNTXT_3(ch), (uint32_t)(base_pa >> 32));
	ipa_gsi_wr(GSI_REG_CH_QOS(ch), ch == IPA_GSI_CMD_TX_CH ? GSI_QOS_CMD_DEFAULT : GSI_QOS_WAN_DEFAULT);
	for (unsigned w = 0u; w < 4u; w++) {
		ipa_gsi_wr(GSI_REG_CH_SCRATCH(ch, w), 0u);
	}
	return 0;
}

/* Ring the channel doorbell with a new write pointer (MSB then LSB). */
static void
annibale_gsi_ch_doorbell(unsigned ch, uint64_t wp)
{
	ipa_gsi_wr(GSI_REG_CH_DOORBELL_1(ch), (uint32_t)(wp >> 32));
	ipa_gsi_wr(GSI_REG_CH_DOORBELL_0(ch), (uint32_t)(wp & 0xffffffffu));
}

/* Ring the event-ring doorbell to return consumed elements (MSB then LSB). */
static void
annibale_gsi_ev_doorbell(unsigned ring, uint64_t wp)
{
	ipa_gsi_wr(GSI_REG_EV_DOORBELL_1(ring), (uint32_t)(wp >> 32));
	ipa_gsi_wr(GSI_REG_EV_DOORBELL_0(ring), (uint32_t)(wp & 0xffffffffu));
}

/*
 * Start an allocated GSI channel (gsim.ko gsi_start_channel()): issue START, wait for STARTED
 * (or FLOW_CONTROL), then latch DOORBELL_1 (upper 32 bits of the ring write pointer) only.
 * DOORBELL_0 triggers hardware fetch and must remain untouched until TREs are populated; writing
 * DOORBELL_0 at WP == RP == base_pa wraps an empty ring as full and fetches zeroed TREs.
 */
static int
annibale_gsi_channel_start(unsigned ch, uint64_t base_pa)
{
	if (ch >= 36u) {
		return EINVAL;
	}
	ipa_gsi_wr(GSI_REG_CH_CMD, GSI_CMD(GSI_CMD_START, ch));
	for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
		uint32_t st = annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(ch));
		if (st == GSI_STATE_STARTED || st == GSI_STATE_FLOW_CONTROL) {
			break;
		}
		if (i + 1u == IPA_GSI_RING_ALLOC_POLLS) {
			return EBUSY;
		}
	}
	ipa_gsi_wr(GSI_REG_CH_DOORBELL_1(ch), (uint32_t)(base_pa >> 32));
	return 0;
}

/*
 * Verify GSI EE 0 status, hardware channel/event capacities (HW_PARAM_2/4; SW_VERSION is
 * emulator-only and reads 0 on silicon), IRQ mode, MSI base reset, and unallocated channel/event
 * state before programming DMA rings. Leaves MHI-reserved event rings 9..11 untouched.
 */
static inline int
annibale_gsi_ee0_preflight(uint32_t *hw_info_out)
{
	uint32_t status = ipa_gsi_rd(GSI_REG_STATUS);
	uint32_t hw2 = ipa_gsi_rd(GSI_REG_HW_PARAM_2);
	uint32_t hw4 = ipa_gsi_rd(GSI_REG_HW_PARAM_4);
	uint32_t max_ch = hw2 & 0xffu;
	uint32_t max_ev = hw4 & 0xffu;

	if (status == 0xffffffffu || (status & GSI_STATUS_ENABLED) == 0 ||
	    hw2 == 0xffffffffu || max_ch <= IPA_GSI_CMD_TX_CH || max_ch == 0xffu ||
	    hw4 == 0xffffffffu || max_ev <= IPA_GSI_MHI_EV_END || max_ev == 0xffu) {
		return EIO;
	}
	ipa_gsi_wr(GSI_REG_CNTXT_INTSET, GSI_INTR_IRQ);
	ipa_gsi_wr(GSI_REG_CNTXT_MSI_BASE_LSB, 0u);
	ipa_gsi_wr(GSI_REG_CNTXT_MSI_BASE_MSB, 0u);
	ipa_gsi_wr(GSI_REG_ERROR_LOG, 0u);
	if ((ipa_gsi_rd(GSI_REG_CNTXT_INTSET) & GSI_INTR_IRQ) == 0) {
		return EIO;
	}
	if (annibale_gsi_chstate(GSI_REG_EV_CNTXT_0(0)) != GSI_STATE_NOT_ALLOCATED ||
	    annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(IPA_GSI_WAN_TX_CH)) != GSI_STATE_NOT_ALLOCATED ||
	    annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(IPA_GSI_WAN_RX_CH)) != GSI_STATE_NOT_ALLOCATED ||
	    annibale_gsi_chstate(GSI_REG_CH_CNTXT_0(IPA_GSI_CMD_TX_CH)) != GSI_STATE_NOT_ALLOCATED) {
		return EBUSY;
	}
	if (hw_info_out != NULL) {
		*hw_info_out = (max_ev << 16) | max_ch;
	}
	return 0;
}

/*
 * Stop an active GSI channel (gsi_stop_channel()). Retries boundedly across STOP_IN_PROC /
 * FLOW_CONTROL until hardware confirms STOPPED. Returns EBUSY if DMA remains active.
 */
static inline int
annibale_gsi_channel_stop(unsigned ch)
{
	uint32_t cntxt0;

	if (ch >= 36u) {
		return EINVAL;
	}
	cntxt0 = GSI_REG_CH_CNTXT_0(ch);
	for (unsigned attempt = 0; attempt < IPA_GSI_STOP_RETRIES; attempt++) {
		uint32_t st = annibale_gsi_chstate(cntxt0);
		if (st == GSI_STATE_NOT_ALLOCATED || st == GSI_STATE_ALLOCATED ||
		    st == GSI_STATE_STOPPED) {
			return 0;
		}
		ipa_gsi_wr(GSI_REG_CH_CMD, GSI_CMD(GSI_CMD_STOP, ch));
		for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
			st = annibale_gsi_chstate(cntxt0);
			if (st == GSI_STATE_STOPPED || st == GSI_STATE_NOT_ALLOCATED ||
			    st == GSI_STATE_ALLOCATED) {
				return 0;
			}
		}
	}
	return EBUSY;
}

/*
 * SM8750: the AP issues a generic HALT to EE1 (the modem side, Q6) through the same GSI 5.5
 * window, as NX's gsi_generic_modem_cmd() does. EE is encoded in the command's bits 16:13 and
 * the channel in bits 12:5; the result comes back in CNTXT_SCRATCH_0[7:5]. 1 and 2 (success /
 * already halted) both mean the channel is down; 6 is RETRY (draining), retried up to 10 times.
 */
#define GSI_REG_GENERIC_CMD 0x25018u
#define GSI_REG_GLOB_IRQ_STTS 0x25200u
#define GSI_REG_GLOB_IRQ_CLR 0x25208u
#define GSI_REG_CNTXT_SCRATCH_0 0x25400u
static inline int
ipa_gsi_generic_modem_cmd(unsigned ch)
{
	if (ch > 8u) return EINVAL;
	for (unsigned attempt = 0; attempt < 10; attempt++) {
		uint32_t scratch = ipa_gsi_rd(GSI_REG_CNTXT_SCRATCH_0);
		ipa_gsi_wr(GSI_REG_CNTXT_SCRATCH_0, scratch & ~(7u << 5));
		ipa_gsi_wr(GSI_REG_GLOB_IRQ_CLR, 2u);
		ipa_gsi_wr(GSI_REG_GENERIC_CMD, (1u << 13) | (ch << 5) | 1u);
		unsigned i;
		for (i = 0; i < 1000; i++) {
			if (ipa_gsi_rd(GSI_REG_GLOB_IRQ_STTS) & 2u) break;
#ifdef KERNEL
			delay_for_interval(100, NSEC_PER_USEC);
#endif
		}
		if (i == 1000) return ETIMEDOUT;
		unsigned res = (ipa_gsi_rd(GSI_REG_CNTXT_SCRATCH_0) >> 5) & 7u;
		ipa_gsi_wr(GSI_REG_GLOB_IRQ_CLR, 2u);
		if (res == 1 || res == 2) return 0;
		if (res != 6) return EBUSY;
#ifdef KERNEL
		delay_for_interval(5, NSEC_PER_MSEC);
#endif
	}
	return EBUSY;
}

static inline uint32_t
ipa_q6_halt_all_gsi_channels(void)
{
	uint32_t failed = 0x1ffu;
	for (unsigned ch = 0; ch < 9; ch++) {
		int rc = ipa_gsi_generic_modem_cmd(ch);
		/* Untagged completion: do not reuse the mailbox after timeout. */
		if (rc == ETIMEDOUT) break;
		if (!rc) failed &= ~(1u << ch);
	}
	return failed;
}

/*
 * Full channel teardown (ipa_dp.c / gsi_reset_channel() + gsi_dealloc_channel()):
 *STARTED/STOP_IN_PROC -> STOP -> STOPPED -> RESET -> ALLOCATED -> DE_ALLOC -> NOT_ALLOCATED.
 * Returns 0 only when hardware confirms NOT_ALLOCATED so ring DMA memory is safe to release.
 */
static inline int
annibale_gsi_channel_teardown(unsigned ch)
{
	uint32_t cntxt0, st;
	int err;

	if (ch >= 36u) {
		return EINVAL;
	}
	err = annibale_gsi_channel_stop(ch);
	if (err != 0) {
		return err;
	}
	cntxt0 = GSI_REG_CH_CNTXT_0(ch);
	st = annibale_gsi_chstate(cntxt0);
	if (st == GSI_STATE_NOT_ALLOCATED) {
		return 0;
	}
	if (st != GSI_STATE_ALLOCATED) {
		ipa_gsi_wr(GSI_REG_CH_CMD, GSI_CMD(GSI_CMD_RESET, ch));
		for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
			if (annibale_gsi_chstate(cntxt0) == GSI_STATE_ALLOCATED) {
				break;
			}
			if (i + 1u == IPA_GSI_RING_ALLOC_POLLS) {
				return EBUSY;
			}
		}
	}
	ipa_gsi_wr(GSI_REG_CH_CMD, GSI_CMD(GSI_CMD_DE_ALLOC, ch));
	for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
		if (annibale_gsi_chstate(cntxt0) == GSI_STATE_NOT_ALLOCATED) {
			return 0;
		}
	}
	return EBUSY;
}

/*
 * Event-ring teardown (gsi_reset_evt_ring() + gsi_dealloc_evt_ring()): must only run after every
 * channel bound to this ring has reached NOT_ALLOCATED.
 */
static inline int
annibale_gsi_evt_ring_teardown(unsigned ring)
{
	uint32_t cntxt0, st;

	if (ring >= 31u || (ring >= IPA_GSI_MHI_EV_START && ring <= IPA_GSI_MHI_EV_END)) {
		return EINVAL;
	}
	cntxt0 = GSI_REG_EV_CNTXT_0(ring);
	st = annibale_gsi_chstate(cntxt0);
	if (st == GSI_STATE_NOT_ALLOCATED) {
		return 0;
	}
	ipa_gsi_wr(GSI_REG_EV_CH_CMD, GSI_CMD(GSI_CMD_RESET, ring));
	for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
		if (annibale_gsi_chstate(cntxt0) == GSI_STATE_ALLOCATED) {
			break;
		}
		if (i + 1u == IPA_GSI_RING_ALLOC_POLLS) {
			return EBUSY;
		}
	}
	ipa_gsi_wr(GSI_REG_EV_CH_CMD, GSI_CMD(GSI_CMD_DE_ALLOC, ring));
	for (unsigned i = 0; i < IPA_GSI_RING_ALLOC_POLLS; i++) {
		if (annibale_gsi_chstate(cntxt0) == GSI_STATE_NOT_ALLOCATED) {
			return 0;
		}
	}
	return EBUSY;
}

static inline void
annibale_gsi_dump_diag(unsigned ch, unsigned ring)
{
	if (ch >= 36u || ring >= 31u) {
		return;
	}
	uint64_t ch_rp = ipa_gsi_rd(GSI_REG_CH_CNTXT(ch, 4u)) |
	    ((uint64_t)ipa_gsi_rd(GSI_REG_CH_CNTXT(ch, 5u)) << 32);
	uint64_t ch_wp = ipa_gsi_rd(GSI_REG_CH_CNTXT(ch, 6u)) |
	    ((uint64_t)ipa_gsi_rd(GSI_REG_CH_CNTXT(ch, 7u)) << 32);
	uint64_t ev_rp = ipa_gsi_rd(GSI_REG_EV_CNTXT(ring, 4u)) |
	    ((uint64_t)ipa_gsi_rd(GSI_REG_EV_CNTXT(ring, 5u)) << 32);
	uint64_t ev_wp = ipa_gsi_rd(GSI_REG_EV_CNTXT(ring, 6u)) |
	    ((uint64_t)ipa_gsi_rd(GSI_REG_EV_CNTXT(ring, 7u)) << 32);
	printf("annibale-ipa: GSI diag ch=%u c0=%#x c1=%#x rp=%#llx wp=%#llx ev=%u e0=%#x rp=%#llx wp=%#llx err=%#x irq=%#x/%#x/%#x\n",
	    ch, ipa_gsi_rd(GSI_REG_CH_CNTXT_0(ch)), ipa_gsi_rd(GSI_REG_CH_CNTXT_1(ch)),
	    (unsigned long long)ch_rp, (unsigned long long)ch_wp,
	    ring, ipa_gsi_rd(GSI_REG_EV_CNTXT_0(ring)),
	    (unsigned long long)ev_rp, (unsigned long long)ev_wp,
	    ipa_gsi_rd(GSI_REG_ERROR_LOG), ipa_gsi_rd(GSI_REG_CNTXT_TYPE_IRQ),
	    ipa_gsi_rd(GSI_REG_SRC_GSI_CH_IRQ), ipa_gsi_rd(GSI_REG_SRC_EV_CH_IRQ));
}

#endif /* _ANNIBALE_IPA_GSI_INC_ */
