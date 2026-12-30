// SPDX-License-Identifier: GPL-2.0
/*
 * Intel / MaxLinear Wave600 (WAV654) Data Path: DMA Descriptor Rings & NAPI
 *
 * Implements the vendor software data path (hw_mmb.c):
 *  - TX/RX/management HOST_DSC rings allocated in host DDR (coherent,
 *    uncached on non-coherent MIPS), ring counter registers in SHRAM,
 *  - the SHRAM RD pool (per-buffer payload address + BD index), pre-filled
 *    with skbs before the firmware is told the ring addresses,
 *  - UM_MAN_DATA_PATH_INIT_REQ (0x040E) binding all four rings to the FW,
 *  - NAPI receive loop (RX ring in-place HD updates, in-place buffer
 *    recycle via the same HD) and TX completion processing in one NAPI poll,
 *  - ndo_start_xmit building HOST_DSC per the vendor _mtlk_hw_send_data().
 *
 * Endianness (verified live + vendor source, 2026-10-31):
 *  - HOST_DSC words in host DDR are native host words (the FW is told
 *    HOST_ENDIANESS_MODE_BE and WLAN hdOwnBitValue in DATA_PATH_INIT),
 *  - UMI payload fields and the ring counter/status registers
 *    (p_IN_cntr / p_OUT_cntr / p_OUT_status) and the RD pool entry
 *    fields are LITTLE-ENDIAN device interfaces (vendor CPU_TO_LE32 /
 *    HOST_TO_MAC32 on the raw accessors),
 *  - CHI ring counter addresses and the RD pool base are FULL
 *    BAR0-relative offsets (unlike the FIFO/MAN/DBG CHI offsets which
 *    are SHRAM-relative).
 */

#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/grx500-dcdp.h>
#include <lantiq_dmax.h>
#include <linux/skbuff.h>
#include <linux/dma-mapping.h>
#include <linux/pci.h>
#include <linux/string.h>
#include <linux/bitfield.h>
#include <net/cfg80211.h>
#include "wave600.h"
#include "wave600_regs.h"
#include "wave600_chi.h"
#include "wave600_ipc.h"
#include "wave600_umi.h"
#include "wave600_dma.h"
#include "wave600_cfg80211.h"

#define W600_OWN_POLL_ITERS	1000

/* ------------------------------------------------------------------ */
/* Ring primitives (vendor mtlk_ccr_pcieg6.c semantics)                */
/* ------------------------------------------------------------------ */

static u32 ring_hds_to_process(struct wave600_dma_ring *r)
{
	/*
	 * p_OUT_status contains the number of completed HDs. In the vendor
	 * driver (mtlk_ccr_pcieg6.c:1832 + mmb_ops.h:106),
	 * LE32_TO_CPU(mtlk_raw_readl(p_OUT_status)) expands to
	 * le32_to_cpu(cpu_to_le32(readl(p_OUT_status))) == __raw_readl().
	 */
	return __raw_readl(r->out_status);
}

static void ring_clear_interrupt(struct wave600_dma_ring *r, u32 hds)
{
	/*
	 * Ack the firmware: out_cntr is an accumulator register the FW
	 * subtracts from its own completion counter. In the vendor driver
	 * (mtlk_ccr_pcieg6.c:1845 + mmb_ops.h:100),
	 * mtlk_raw_writel(CPU_TO_LE32(hds), p_OUT_cntr) expands to
	 * writel(le32_to_cpu(cpu_to_le32(hds)), p_OUT_cntr) == __raw_writel().
	 */
	__raw_writel(hds, r->out_cntr);
}

static void ring_doorbell(struct wave600_dma_ring *r)
{
	/*
	 * One HD was posted: increment the accumulator register. In the
	 * vendor driver (mtlk_ccr_pcieg6.c:1856 + mmb_ops.h:100),
	 * mtlk_raw_writel(CPU_TO_LE32(1), p_IN_cntr) expands to
	 * writel(le32_to_cpu(cpu_to_le32(1)), p_IN_cntr) == __raw_writel(1).
	 */
	__raw_writel(1, r->in_cntr);
}

static void wave600_dma_ring_push(struct wave600_dma *dma,
				  struct wave600_dma_ring *r,
				  const struct wave600_host_dsc *d)
{
	r->descs[r->write_ptr] = *d;
	wmb();
	/*
	 * Read back from uncached DDR to flush the MIPS memory controller
	 * write buffer before issuing the PCIe BAR0 doorbell write (mirroring
	 * vendor _mtlk_mmb_put_hd_to_ring readback in hw_mmb.c:8355-8360).
	 */
	(void)READ_ONCE(r->descs[r->write_ptr].bd_index);
	r->write_ptr = (r->write_ptr + 1) % r->size;
	ring_doorbell(r);
	mmiowb();
}

static int wave600_dma_ring_alloc(struct wave600_dev *wdev,
				  struct wave600_dma_ring *r, u32 size,
				  const struct wave600_chi_ring *chi,
				  const char *name)
{
	u32 bytes = size * sizeof(struct wave600_host_dsc);

	r->size = size;
	r->read_ptr = 0;
	r->write_ptr = 0;
	r->descs = dma_alloc_coherent(wdev->dev, bytes, &r->dma, GFP_KERNEL);
	if (!r->descs)
		return -ENOMEM;
	memset(r->descs, 0, bytes);

	/*
	 * The CHI ring counter addresses are FULL BAR0-relative offsets
	 * (0x002550cc-class), unlike the FIFO/MAN/DBG offsets which are
	 * SHRAM-relative. Vendor maps them as mmb_base + value WITHOUT the
	 * SHRAM base (hw_mmb.c:4635-4637). Verified live 2026-10-31: with
	 * the extra SHRAM_BASE the doorbell never reached the firmware
	 * (real counter at BAR0+0x2550cc stayed 0).
	 */
	r->in_cntr = wdev->bar0 + chi->in_counter_addr;
	r->out_status = wdev->bar0 + chi->out_status_addr;
	r->out_cntr = wdev->bar0 + chi->out_counter_addr;

	dev_info(wdev->dev, "%s ring: %u HDs (dma %pad), CHI in=%08x in_st=%08x out=%08x out_st=%08x be_in=%08x be_out=%08x\n",
		 name, size, &r->dma, chi->in_counter_addr,
		 chi->in_status_addr, chi->out_counter_addr, chi->out_status_addr,
		 chi->in_counter_addr_be, chi->out_freed_counter_addr_be);

	/*
	 * Initialize the doorbell / completion accumulator words before the
	 * data path is started. The host manages in_counter (doorbells) and
	 * out_counter (host completion acks). Status registers (in_status and
	 * out_status) are owned by the firmware; writing zero to them would
	 * clear available firmware credits. Zero is endian-neutral.
	 */
	wave600_write32(wdev, chi->in_counter_addr, 0);
	if (chi->in_counter_addr_be)
		wave600_write32(wdev, chi->in_counter_addr_be, 0);
	wave600_write32(wdev, chi->out_counter_addr, 0);
	if (chi->out_freed_counter_addr_be)
		wave600_write32(wdev, chi->out_freed_counter_addr_be, 0);
	mmiowb();

	return 0;
}

static void wave600_dma_ring_free(struct wave600_dev *wdev,
				  struct wave600_dma_ring *r)
{
	if (r->descs)
		dma_free_coherent(wdev->dev,
				  r->size * sizeof(struct wave600_host_dsc),
				  r->descs, r->dma);
	r->descs = NULL;
}

/* ------------------------------------------------------------------ */
/* RD pool (SHRAM): initial per-buffer payload address + BD index       */
/* ------------------------------------------------------------------ */

static void rd_pool_set_entry(struct wave600_dma *dma, u32 idx,
			      dma_addr_t dma_addr, bool mgmt)
{
	struct wave600_dev *wdev = dma->wdev;
	u32 pool_off = dma->rd_pool_off;

	/* Mgmt entries follow the data entries in the same pool */
	if (mgmt)
		pool_off += dma->rd_pool_num * dma->rd_size;

	/*
	 * RD pool entry fields: in the vendor driver (hw_mmb.c:3209-3218 +
	 * mmb_ops.h:100), mtlk_raw_writel(HOST_TO_MAC32(val), addr) expands
	 * to writel(le32_to_cpu(cpu_to_le32(val)), addr) == __raw_writel(val).
	 */
	__raw_writel((u32)dma_addr,
		     wdev->bar0 + pool_off + (idx * dma->rd_size) +
		     dma->rd_payload_off);
	__raw_writel(idx,
		     wdev->bar0 + pool_off + (idx * dma->rd_size) +
		     dma->rd_idx_off);
}

/* ------------------------------------------------------------------ */
/* RX buffers                                                          */
/* ------------------------------------------------------------------ */

static int rx_bufs_alloc(struct wave600_dma *dma, struct wave600_dma_buf *bufs,
			 u32 n, u32 buf_size, bool mgmt)
{
	struct wave600_dev *wdev = dma->wdev;
	u32 i;

	for (i = 0; i < n; i++) {
		/* dev_alloc_skb (not netdev_alloc_skb): the pool is posted
		 * before the netdev exists, at the vendor pre-activation
		 * position. */
		struct sk_buff *skb = dev_alloc_skb(buf_size);

		if (!skb) {
			dev_err(wdev->dev, "RX skb alloc failed at %u/%u (%u B)\n",
				i, n, buf_size);
			return -ENOMEM;
		}
		bufs[i].skb = skb;
		bufs[i].size = buf_size;
		bufs[i].dma = dma_map_single(wdev->dev, skb->data, buf_size,
					     DMA_FROM_DEVICE);
		if (dma_mapping_error(wdev->dev, bufs[i].dma)) {
			dev_err(wdev->dev, "RX dma map failed at %u/%u\n", i, n);
			dev_kfree_skb_any(skb);
			return -ENOMEM;
		}
		rd_pool_set_entry(dma, i, bufs[i].dma, mgmt);
	}
	return 0;
}

static void rx_bufs_free(struct wave600_dma *dma, struct wave600_dma_buf *bufs,
			 u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		if (bufs[i].skb) {
			dma_unmap_single(dma->wdev->dev, bufs[i].dma,
					  bufs[i].size, DMA_FROM_DEVICE);
			dev_kfree_skb_any(bufs[i].skb);
			bufs[i].skb = NULL;
		}
	}
}

/* ------------------------------------------------------------------ */
/* NAPI poll: RX data + TX completions (vendor _mtlk_mmb_data_rx_process  */
/* and _mtlk_mmb_data_txout_process collapsed into one NAPI loop)      */
/* ------------------------------------------------------------------ */

static int wave600_dma_rx(struct wave600_dma *dma, int budget)
{
	struct wave600_dev *wdev = dma->wdev;
	struct wave600_dma_ring *r = &dma->rx;
	u32 processed = 0;
	u32 hds;

	hds = ring_hds_to_process(r);
	if (hds == 0)
		return 0;
	if (hds > (u32)budget)
		hds = budget;

	while (processed < hds) {
		struct wave600_host_dsc *hd = &r->descs[r->read_ptr];
		struct wave600_host_dsc recycle_hd;
		struct wave600_dma_buf *buf;
		struct sk_buff *skb;
		u32 info3, offset, len, total, bd;
		int iters = W600_OWN_POLL_ITERS;

		/* Wait for the FW to hand the descriptor back (HOST_DSC words
		 * are little-endian on the wire per vendor _mtlk_hw_send_data /
		 * _mtlk_mmb_put_hd_to_ring). */
		info3 = le32_to_cpu(hd->info3);
		while (FIELD_GET(W600_TX_OWN, info3) == W600_OWN_FW) {
			if (--iters == 0) {
				dev_err_ratelimited(wdev->dev,
					"RX HD own bit stuck (ptr %u, info3=0x%08x)\n",
					r->read_ptr, info3);
				r->read_ptr = (r->read_ptr + 1) % r->size;
				processed++;
				break;
			}
			info3 = le32_to_cpu(hd->info3);
		}
		if (iters == 0)
			continue;

		bd = FIELD_GET(W600_TX_BD_INDEX, le32_to_cpu(hd->bd_index));
		if (bd >= dma->rd_pool_num) {
			dev_err(wdev->dev, "RX HD bad bd index %u\n", bd);
			r->read_ptr = (r->read_ptr + 1) % r->size;
			processed++;
			continue;
		}

		buf = &dma->rx_bufs[bd];
		offset = FIELD_GET(W600_TX_OFFSET, info3);
		/* Gen6: real offset is 4 bits wide, MSB lives in payload addr bit 3 (vendor hw_mmb.c:2067) */
		offset += (0x08 & (le32_to_cpu(hd->payload_addr) ^ (u32)buf->dma));
		len = FIELD_GET(W600_TX_LENGTH, info3);
		total = offset + len;

		if (total > buf->size || len < ETH_HLEN) {
			dev_dbg(wdev->dev, "RX frame invalid (len %u, offset %u, bd %u)\n",
				len, offset, bd);
			goto recycle_reuse;
		}

		u32 info0 = le32_to_cpu(hd->info0);
		u32 info1 = le32_to_cpu(hd->info1);
		u8 ep = FIELD_GET(W600_TX_EP, info1);
		u8 vap_id = FIELD_GET(W600_TX_VAPID, info0);
		u8 radio_idx = (ep ^ 1) & 1;
		struct wave600_radio *radio = (radio_idx < 2) ? &wdev->radios[radio_idx] : NULL;
		struct wave600_vap *vap = wave600_radio_vap_by_id(radio, vap_id);
		struct net_device *ndev = (vap && vap->ndev) ? vap->ndev :
					  ((radio && radio->vaps[0] && radio->vaps[0]->ndev) ?
					   radio->vaps[0]->ndev : NULL);
		struct sk_buff *new_skb;
		dma_addr_t new_dma;
		u8 src_mac[ETH_ALEN] __aligned(2);

		if (unlikely(!ndev || !buf->skb))
			goto recycle_reuse;

		/*
		 * Zero-copy RX buffer recycling (vendor _mtlk_mmb_handle_dat_ind):
		 * allocate and DMA-map the replacement skb before unmapping and
		 * handing the received skb up to napi_gro_receive(). On OOM or
		 * mapping failure, keep the existing buffer in the ring.
		 */
		new_skb = dev_alloc_skb(buf->size);
		if (unlikely(!new_skb)) {
			ndev->stats.rx_dropped++;
			goto recycle_reuse;
		}

		new_dma = dma_map_single(wdev->dev, new_skb->data, buf->size,
					 DMA_FROM_DEVICE);
		if (unlikely(dma_mapping_error(wdev->dev, new_dma))) {
			dev_kfree_skb_any(new_skb);
			ndev->stats.rx_dropped++;
			goto recycle_reuse;
		}

		skb = buf->skb;
		dma_unmap_single(wdev->dev, buf->dma, buf->size, DMA_FROM_DEVICE);
		buf->skb = new_skb;
		buf->dma = new_dma;

		skb_put(skb, total);
		skb_pull(skb, offset);

		/*
		 * Ensure 4-byte alignment of the L3 header (after eth_type_trans()
		 * pulls ETH_HLEN = 14 bytes) on MIPS when HW offset % 4 != 0.
		 */
		{
			unsigned int align = ((unsigned long)(skb->data + ETH_HLEN)) & 3;

			if (unlikely(align)) {
				skb_push(skb, align);
				memmove(skb->data, skb->data + align, len);
				skb_trim(skb, len);
			}
		}

		ether_addr_copy(src_mac, ((const struct ethhdr *)skb->data)->h_source);

		skb->protocol = eth_type_trans(skb, ndev);
		skb->ip_summed = CHECKSUM_NONE;

		napi_gro_receive(&dma->napi, skb);
		dma->rx_packets++;
		ndev->stats.rx_packets++;
		ndev->stats.rx_bytes += len;
		if (!is_multicast_ether_addr(src_mac) && vap) {
			struct wave600_station *sta = wave600_find_sta(vap, src_mac);

			if (sta) {
				sta->rx_packets++;
				sta->rx_bytes += len;
				sta->last_rx = jiffies;
			}
		}

recycle_reuse:
		recycle_hd = *hd;
		recycle_hd.payload_addr = cpu_to_le32((u32)buf->dma);
		recycle_hd.info3 = cpu_to_le32((le32_to_cpu(recycle_hd.info3) & ~W600_TX_OWN) |
					       W600_OWN_FW);
		wave600_dma_ring_push(dma, r, &recycle_hd);
		processed++;
		r->read_ptr = (r->read_ptr + 1) % r->size;
	}
	ring_clear_interrupt(r, processed);
	return processed;
}

static int wave600_dma_tx_clean_locked(struct wave600_dma *dma, int budget)
{
	struct wave600_dev *wdev = dma->wdev;
	struct wave600_dma_ring *r = &dma->tx;
	u32 processed = 0;
	u32 hds;

	hds = ring_hds_to_process(r);
	if (hds == 0)
		return 0;
	if (hds > (u32)budget)
		hds = budget;

	while (processed < hds) {
		struct wave600_host_dsc *hd = &r->descs[r->read_ptr];
		u32 info3, bd;
		int iters = W600_OWN_POLL_ITERS;

		info3 = le32_to_cpu(hd->info3);
		while (FIELD_GET(W600_TX_OWN, info3) == W600_OWN_FW) {
			if (--iters == 0) {
				dev_err_ratelimited(wdev->dev,
					"TX HD own bit stuck (ptr %u, info3=0x%08x)\n",
					r->read_ptr, info3);
				break;
			}
			info3 = le32_to_cpu(hd->info3);
		}
		if (iters == 0)
			break;

		bd = FIELD_GET(W600_TX_BD_INDEX, le32_to_cpu(hd->bd_index));

		if (bd < WAVE600_DMA_RING_SIZE && dma->tx_skbs[bd]) {
			dma_unmap_single(wdev->dev, dma->tx_dma[bd],
					 dma->tx_len[bd], DMA_TO_DEVICE);
			dev_kfree_skb_any(dma->tx_skbs[bd]);
			dma->tx_skbs[bd] = NULL;
			if (dma->tx_free_top < WAVE600_DMA_RING_SIZE)
				dma->tx_free_bds[dma->tx_free_top++] = (u16)bd;
			dma->tx_in_use--;
		}
		dma->tx_done++;
		processed++;
		r->read_ptr = (r->read_ptr + 1) % r->size;
	}

	if (processed > 0)
		ring_clear_interrupt(r, processed);

	if (dma->tx_in_use < WAVE600_DMA_RING_SIZE - 64) {
		int i, v;

		for (i = 0; i < 2; i++) {
			for (v = 0; v < WAVE600_MAX_VAPS_PER_RADIO; v++) {
				struct wave600_vap *vap = wdev->radios[i].vaps[v];
				struct net_device *ndev = vap ? vap->ndev : NULL;

				if (ndev && netif_queue_stopped(ndev))
					netif_wake_queue(ndev);
			}
		}
	}

	return processed;
}

int wave600_dma_tx_clean(struct wave600_dma *dma, int budget)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&dma->tx_lock, flags);
	ret = wave600_dma_tx_clean_locked(dma, budget);
	spin_unlock_irqrestore(&dma->tx_lock, flags);

	return ret;
}

/*
 * Management RX ring (vendor bss_rx_process + _mtlk_mmb_handle_bss_ind +
 * _mtlk_mmb_put_hd_to_ring, hw_mmb.c:2908-2954, 8337-8366, 10749-10883):
 * With WIPHY_FLAG_HAVE_AP_SME, the ARC firmware handles 802.11 management
 * frames internally, but still delivers received management frames into the
 * Mgmt RX ring (asserting WAVE600_IRQ_BSS_IND = BIT(3)). Each completed HD
 * must have its OWN bit reset to W600_OWN_FW, be pushed back to the Mgmt RX
 * ring with a doorbell, and have its completion acknowledged via out_cntr.
 */
static int wave600_dma_mgmt_rx(struct wave600_dma *dma, int budget)
{
	struct wave600_dev *wdev = dma->wdev;
	struct wave600_dma_ring *r = &dma->mgmt_rx;
	u32 processed = 0;
	u32 hds;

	hds = ring_hds_to_process(r);
	if (hds == 0)
		return 0;
	if (hds > (u32)budget)
		hds = budget;

	while (processed < hds) {
		struct wave600_host_dsc *hd = &r->descs[r->read_ptr];
		struct wave600_host_dsc recycle_hd;
		u32 info3, offset, len;
		int iters = W600_OWN_POLL_ITERS;

		info3 = le32_to_cpu(hd->info3);
		while (FIELD_GET(W600_TX_OWN, info3) == W600_OWN_FW) {
			if (--iters == 0) {
				dev_err_ratelimited(wdev->dev,
					"Mgmt RX HD own bit stuck (ptr %u, info3=0x%08x)\n",
					r->read_ptr, info3);
				r->read_ptr = (r->read_ptr + 1) % r->size;
				processed++;
				break;
			}
			info3 = le32_to_cpu(hd->info3);
		}
		if (iters == 0)
			continue;

		offset = FIELD_GET(W600_TX_OFFSET, info3);
		len = FIELD_GET(W600_TX_LENGTH, info3);

		if (hd->payload_addr && len > 0 && offset + len <= WAVE600_DMA_MGMT_BUF_SIZE) {
			u32 payload_addr = le32_to_cpu(hd->payload_addr);
			u8 *data = (u8 *)phys_to_virt(payload_addr + offset);
			struct ethhdr *eth = (struct ethhdr *)data;
			u32 info0 = le32_to_cpu(hd->info0);
			u32 info1 = le32_to_cpu(hd->info1);
			u8 frame_type = FIELD_GET(W600_TX_FRAMETYPE, info0);
			u8 type = FIELD_GET(GENMASK(25, 24), info0);
			u8 vap_id = FIELD_GET(W600_TX_VAPID, info0);
			u8 ep = FIELD_GET(W600_TX_EP, info1);
			u8 radio_idx = (ep ^ 1) & 1;
			struct wave600_radio *radio = (radio_idx < 2) ? &wdev->radios[radio_idx] : NULL;
			struct wave600_vap *vap = wave600_radio_vap_by_id(radio, vap_id);
			struct wave600_vap *rx_vap = (vap && (vap->ap_started || wave600_vap_sta_active(vap)) && vap->wdev_net) ? vap :
						     wave600_radio_first_active_vap(radio);
			int freq = (radio && radio->scan_in_progress && radio->scan_freq) ? radio->scan_freq :
				   ((radio && radio->ap_freq) ? radio->ap_freq :
				   ((radio_idx == 1) ? 5180 : 2437));
			bool is_eapol;
			u32 rx_len = len;
			u32 sync_len = offset + len;
			u32 metrics_off = offset + len + 16 - ((offset + len) & 15);
			s8 measured_rssi = 0;

			if (metrics_off + 80 <= WAVE600_DMA_MGMT_BUF_SIZE)
				sync_len = metrics_off + 80;

			dma_sync_single_for_cpu(wdev->dev, (dma_addr_t)payload_addr,
						sync_len, DMA_FROM_DEVICE);

			if (metrics_off + 80 <= WAVE600_DMA_MGMT_BUF_SIZE) {
				u32 *status0 = (u32 *)phys_to_virt(payload_addr + metrics_off + 48);
				u32 word0 = le32_to_cpu(*status0);

				if ((word0 >> 1) & 1) { /* G6_COMMON_POST_PPDU_PHY_STAT0_0_PRE_METRICS_VALID */
					s8 *fdrssi = (s8 *)phys_to_virt(payload_addr + metrics_off + 72);
					s8 r0 = fdrssi[0];
					s8 r1 = fdrssi[1];
					s8 mr = max(r0, r1);

					if (mr >= -100 && mr <= -10)
						measured_rssi = mr;
				}
			}

			if (rx_vap && measured_rssi != 0)
				rx_vap->sta_signal = measured_rssi;
			if (radio && measured_rssi != 0)
				radio->sta_signal = measured_rssi;

			is_eapol = (frame_type == W600_FRAME_TYPE_EAPOL && type == 2) ||
				   (len >= ETH_HLEN && eth->h_proto == htons(ETH_P_PAE));

			if (is_eapol && rx_vap && rx_vap->ndev) {
				struct sk_buff *rskb = napi_alloc_skb(&dma->napi, len);

				dev_dbg(wdev->dev,
					"Radio %u VAP %u RX EAPOL frame len=%u src=%pM dst=%pM proto=0x%04x\n",
					radio->radio_idx, rx_vap->vap_id, len, eth->h_source, eth->h_dest,
					ntohs(eth->h_proto));
				if (rskb) {
					skb_put_data(rskb, data, len);
					rskb->protocol = eth_type_trans(rskb, rx_vap->ndev);
					rskb->ip_summed = CHECKSUM_NONE;
					napi_gro_receive(&dma->napi, rskb);
					rx_vap->ndev->stats.rx_packets++;
					rx_vap->ndev->stats.rx_bytes += len;
					if (!is_multicast_ether_addr(eth->h_source)) {
						struct wave600_station *sta = wave600_find_sta(rx_vap, eth->h_source);
						if (sta) {
							sta->rx_packets++;
							sta->rx_bytes += len;
							sta->last_rx = jiffies;
							if (measured_rssi != 0) {
								sta->signal = measured_rssi;
								if (sta->signal_avg == 0 || sta->signal_avg <= -99)
									sta->signal_avg = measured_rssi;
								else
									sta->signal_avg = (s8)(((int)sta->signal_avg * 7 + measured_rssi) / 8);
							}
						}
					}
				}
			} else if (radio && (radio->scan_in_progress ||
				   (rx_vap && (rx_vap->ap_started || wave600_vap_sta_active(rx_vap)) && rx_vap->wdev_net))) {
				int sig = (measured_rssi != 0) ? measured_rssi :
					  (rx_vap && rx_vap->sta_signal ? rx_vap->sta_signal :
					   (radio->sta_signal ? radio->sta_signal : 0));

				/*
				 * Vendor shared/frame.c:622-636: WAV654 hardware decrypts
				 * PMF-protected unicast management frames in place but leaves
				 * the 8-byte CCMP header between the 24-byte 802.11 header and
				 * the frame body. Strip it before handing the frame to cfg80211.
				 */
				if (rx_len >= sizeof(struct ieee80211_hdr_3addr) + IEEE80211_CCMP_HDR_LEN) {
					__le16 pfc = ((struct ieee80211_hdr *)data)->frame_control;

					if (ieee80211_has_protected(pfc) &&
					    !ieee80211_is_auth(pfc) &&
					    (!wave600_vap_is_sta(rx_vap) || !is_multicast_ether_addr(data + 4))) {
						rx_len -= IEEE80211_CCMP_HDR_LEN;
						memmove(data + sizeof(struct ieee80211_hdr_3addr),
							data + sizeof(struct ieee80211_hdr_3addr) + IEEE80211_CCMP_HDR_LEN,
							rx_len - sizeof(struct ieee80211_hdr_3addr));
					}
				}

				if (rx_len >= sizeof(struct ieee80211_hdr_3addr) && radio->wiphy) {
					__le16 fc = ((struct ieee80211_hdr *)data)->frame_control;

					if (ieee80211_is_beacon(fc) || ieee80211_is_probe_resp(fc)) {
						struct ieee80211_channel *chan = ieee80211_get_channel(radio->wiphy, freq);

						if (chan) {
							s32 sig_mbm = (measured_rssi != 0) ? ((s32)measured_rssi * 100) : -7500;
							struct cfg80211_bss *bss;

							bss = cfg80211_inform_bss_frame(radio->wiphy, chan,
											(struct ieee80211_mgmt *)data,
											rx_len, sig_mbm, GFP_ATOMIC);
							if (bss)
								cfg80211_put_bss(radio->wiphy, bss);
						}
					}
				}

				if (rx_vap && (rx_vap->ap_started || wave600_vap_sta_active(rx_vap)) && rx_vap->wdev_net) {
					struct wave600_vap *sta_target = NULL;
					int v;

					if (rx_len >= sizeof(struct ieee80211_hdr_3addr)) {
						for (v = 0; v < WAVE600_MAX_VAPS_PER_RADIO; v++) {
							struct wave600_vap *tvap = radio->vaps[v];

							if (wave600_vap_sta_active(tvap) && tvap->ndev &&
							    ether_addr_equal(data + 4, tvap->ndev->dev_addr)) {
								sta_target = tvap;
								break;
							}
						}
					}
					if (sta_target)
						rx_vap = sta_target;

					if (rx_len >= 24 && !is_multicast_ether_addr(data + 10)) {
						struct wave600_station *sta = wave600_find_sta(rx_vap, data + 10);
						if (sta) {
							if (measured_rssi != 0) {
								sta->signal = measured_rssi;
								if (sta->signal_avg == 0 || sta->signal_avg <= -99)
									sta->signal_avg = measured_rssi;
								else
									sta->signal_avg = (s8)(((int)sta->signal_avg * 7 + measured_rssi) / 8);
							}
							if (metrics_off + 80 <= WAVE600_DMA_MGMT_BUF_SIZE) {
								u32 *s0 = (u32 *)phys_to_virt(payload_addr + metrics_off + 48);
								u32 w0 = le32_to_cpu(*s0);

								if ((w0 >> 1) & 1) {
									u32 w0_u = le32_to_cpu(*(u32 *)phys_to_virt(payload_addr + metrics_off + 64));
									u32 w1_u = le32_to_cpu(*(u32 *)phys_to_virt(payload_addr + metrics_off + 68));
									u32 hw_r = (w1_u >> 4) & 0x1FFFF;

									if (hw_r > 0 && hw_r < 0x1FFFF) {
										u32 c0 = le32_to_cpu(*(u32 *)phys_to_virt(payload_addr + metrics_off + 0));
										u8 pmode = (c0 >> 17) & 0x07;

										sta->rx_bitrate = hw_r;
										if (pmode == 4) {
											sta->rx_flags = RATE_INFO_FLAGS_HE_MCS;
											sta->rx_mcs = (w0_u >> 24) & 0x0F;
											sta->rx_nss = ((w0_u >> 28) & 0x07) + 1;
											sta->rx_dcm = (w0_u >> 31) & 0x01;
										} else if (pmode == 3) {
											sta->rx_flags = RATE_INFO_FLAGS_VHT_MCS | RATE_INFO_FLAGS_SHORT_GI;
											sta->rx_mcs = (w0_u >> 28) & 0x07;
											sta->rx_nss = ((w0_u >> 24) & 0x0F) + 1;
										} else if (pmode == 2) {
											sta->rx_flags = RATE_INFO_FLAGS_MCS | RATE_INFO_FLAGS_SHORT_GI;
											sta->rx_mcs = (w0_u >> 24) & 0x3F;
											sta->rx_nss = (sta->rx_mcs / 8) + 1;
										}
									}
								}
							}
							sta->last_rx = jiffies;
						}
					}

					cfg80211_rx_mgmt(rx_vap->wdev_net, freq, sig,
							 data, rx_len, 0);
					if (sta_target && rx_len >= sizeof(struct ieee80211_hdr_3addr)) {
						__le16 fc = ((struct ieee80211_hdr *)data)->frame_control;

						if (ieee80211_is_auth(fc) ||
						    ieee80211_is_assoc_resp(fc) ||
						    ieee80211_is_reassoc_resp(fc) ||
						    ieee80211_is_deauth(fc) ||
						    ieee80211_is_disassoc(fc))
							wave600_cfg80211_queue_mlme(sta_target, data, rx_len);
					}
				}
			}

			dma_sync_single_for_device(wdev->dev, (dma_addr_t)payload_addr,
						   sync_len, DMA_FROM_DEVICE);
		}

		recycle_hd = *hd;
		recycle_hd.info3 &= ~cpu_to_le32(W600_TX_OWN);
		r->read_ptr = (r->read_ptr + 1) % r->size;
		wave600_dma_ring_push(dma, r, &recycle_hd);
		processed++;
	}
	if (processed > 0)
		ring_clear_interrupt(r, processed);
	return processed;
}

static int wave600_dma_mgmt_tx_clean_locked(struct wave600_dma *dma, int budget)
{
	struct wave600_dma_ring *r = &dma->mgmt_tx;
	u32 processed = 0;
	u32 hds;

	hds = ring_hds_to_process(r);
	if (hds == 0)
		return 0;
	if (hds > (u32)budget)
		hds = budget;

	while (processed < hds) {
		r->read_ptr = (r->read_ptr + 1) % r->size;
		processed++;
	}

	ring_clear_interrupt(r, processed);
	return processed;
}

static int wave600_dma_mgmt_tx_clean(struct wave600_dma *dma, int budget)
{
	unsigned long flags;
	int processed;

	spin_lock_irqsave(&dma->tx_lock, flags);
	processed = wave600_dma_mgmt_tx_clean_locked(dma, budget);
	spin_unlock_irqrestore(&dma->tx_lock, flags);
	return processed;
}

int wave600_dma_mgmt_tx(struct wave600_vap *vap, const u8 *buf, size_t len)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	struct wave600_dma *dma = &wdev->dma;
	struct wave600_dma_ring *r = &dma->mgmt_tx;
	struct wave600_host_dsc hd;
	unsigned long flags;
	u32 slot_idx, info0_val;
	dma_addr_t slot_dma;
	void *slot_va;
	u16 fc;
	u8 type, subtype;
	bool mcf;

	if (!dma->data_path_ready || !dma->mgmt_tx_pool ||
	    (!vap->ap_started && !radio->scan_in_progress &&
	     !wave600_vap_sta_active(vap)))
		return -ENETDOWN;

	if (len > WAVE600_DMA_MGMT_BUF_SIZE)
		return -EMSGSIZE;

	fc = (len >= 2) ? (buf[0] | (buf[1] << 8)) : 0;
	type = (fc & 0x0c) >> 2;
	subtype = (fc & 0xf0) >> 4;
	mcf = (len >= 10) ? is_multicast_ether_addr(buf + 4) : false;

	info0_val = FIELD_PREP(GENMASK(25, 24), type) |
		    FIELD_PREP(GENMASK(29, 26), subtype) |
		    FIELD_PREP(W600_TX_VAPID, vap->vap_id);

	if (subtype == 0x0d && len > 24)
		info0_val |= FIELD_PREP(GENMASK(23, 17), buf[24]);

	if (mcf) {
		info0_val |= W600_TX_MCF;
	} else if (len >= 10) {
		int sid = wave600_vap_find_sid(vap, buf + 4);
		if (sid >= 0)
			info0_val |= FIELD_PREP(W600_TX_STAID, (u16)sid);
		else
			info0_val |= W600_TX_UNKNOWN_SID;
	} else {
		info0_val |= W600_TX_UNKNOWN_SID;
	}

	spin_lock_irqsave(&dma->tx_lock, flags);
	wave600_dma_mgmt_tx_clean_locked(dma, 32);
	slot_idx = r->write_ptr;
	if (((slot_idx + 1) % r->size) == r->read_ptr) {
		spin_unlock_irqrestore(&dma->tx_lock, flags);
		dev_warn_ratelimited(wdev->dev, "mgmt_tx ring full (w=%u r=%u)\n",
				     slot_idx, r->read_ptr);
		return -ENOSPC;
	}
	slot_va = dma->mgmt_tx_pool + (slot_idx * WAVE600_DMA_MGMT_BUF_SIZE);
	slot_dma = dma->mgmt_tx_pool_dma + (slot_idx * WAVE600_DMA_MGMT_BUF_SIZE);

	memcpy(slot_va, buf, len);

	memset(&hd, 0, sizeof(hd));
	hd.info0 = cpu_to_le32(info0_val);
	hd.info1 = cpu_to_le32(FIELD_PREP(W600_TX_CLASS, 15) |
			       FIELD_PREP(W600_TX_EP, radio->ep));
	hd.payload_addr = cpu_to_le32((u32)slot_dma);
	hd.info3 = cpu_to_le32(FIELD_PREP(W600_TX_SOP_EOP, W600_NO_FRAG) |
			       FIELD_PREP(W600_TX_OFFSET, 0) |
			       FIELD_PREP(W600_TX_LENGTH, len) |
			       W600_OWN_FW);
	hd.bd_index = cpu_to_le32(FIELD_PREP(W600_TX_BD_INDEX, slot_idx));

	wave600_dma_ring_push(dma, r, &hd);
	if (subtype == (IEEE80211_STYPE_AUTH >> 4) && wave600_vap_is_sta(vap))
		dev_dbg(wdev->dev,
			"Radio %u VAP %u STA auth TX submitted: sid=%u unknown_sid=%u len=%zu slot=%u\n",
			radio->radio_idx, vap->vap_id,
			(u32)FIELD_GET(W600_TX_STAID, info0_val),
			!!(info0_val & W600_TX_UNKNOWN_SID), len, slot_idx);
	spin_unlock_irqrestore(&dma->tx_lock, flags);
	return 0;
}

int wave600_dma_tx_null_data(struct wave600_vap *vap, const u8 *da)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	struct wave600_dma *dma = &wdev->dma;
	struct wave600_dma_ring *r = &dma->mgmt_tx;
	struct wave600_host_dsc hd;
	unsigned long flags;
	u32 slot_idx, info0_val;
	dma_addr_t slot_dma;
	int sid;

	if (!dma->data_path_ready || !dma->mgmt_tx_pool ||
	    (!vap->ap_started && !wave600_vap_sta_active(vap)))
		return -ENETDOWN;

	if (!da || is_multicast_ether_addr(da))
		return -EINVAL;

	sid = wave600_vap_find_sid(vap, da);
	if (sid < 0)
		return -ENOENT;

	/* Vendor hw_mmb.c:10962-10985 (PROCESS_NULL_DATA_PACKET): length=0, type=DATA, subtype=NULLFUNC */
	info0_val = FIELD_PREP(GENMASK(25, 24), IEEE80211_FTYPE_DATA >> 2) |
		    FIELD_PREP(GENMASK(29, 26), IEEE80211_STYPE_NULLFUNC >> 4) |
		    FIELD_PREP(W600_TX_VAPID, vap->vap_id) |
		    FIELD_PREP(W600_TX_STAID, (u16)sid);

	spin_lock_irqsave(&dma->tx_lock, flags);
	wave600_dma_mgmt_tx_clean_locked(dma, 32);
	slot_idx = r->write_ptr;
	if (((slot_idx + 1) % r->size) == r->read_ptr) {
		spin_unlock_irqrestore(&dma->tx_lock, flags);
		return -ENOSPC;
	}
	slot_dma = dma->mgmt_tx_pool_dma + (slot_idx * WAVE600_DMA_MGMT_BUF_SIZE);

	memset(&hd, 0, sizeof(hd));
	hd.info0 = cpu_to_le32(info0_val);
	hd.info1 = cpu_to_le32(FIELD_PREP(W600_TX_CLASS, 15) |
			       FIELD_PREP(W600_TX_EP, radio->ep));
	hd.payload_addr = cpu_to_le32((u32)slot_dma);
	hd.info3 = cpu_to_le32(FIELD_PREP(W600_TX_SOP_EOP, W600_NO_FRAG) |
			       FIELD_PREP(W600_TX_OFFSET, 0) |
			       FIELD_PREP(W600_TX_LENGTH, 0) |
			       W600_OWN_FW);
	hd.bd_index = cpu_to_le32(FIELD_PREP(W600_TX_BD_INDEX, slot_idx));

	wave600_dma_ring_push(dma, r, &hd);
	spin_unlock_irqrestore(&dma->tx_lock, flags);
	return 0;
}

int wave600_dma_mgmt_tx_eapol(struct wave600_vap *vap, const u8 *buf, size_t len)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	struct wave600_dma *dma = &wdev->dma;
	struct wave600_dma_ring *r = &dma->mgmt_tx;
	struct wave600_host_dsc hd;
	unsigned long flags;
	u32 slot_idx, info0_val;
	dma_addr_t slot_dma;
	void *slot_va;
	const struct ethhdr *eth = (const struct ethhdr *)buf;

	if (!dma->data_path_ready || !dma->mgmt_tx_pool ||
	    (!vap->ap_started && !radio->scan_in_progress &&
	     !wave600_vap_sta_active(vap)))
		return -ENETDOWN;

	if (len > WAVE600_DMA_MGMT_BUF_SIZE)
		return -EMSGSIZE;

	/*
	 * ARC FullMAC firmware EAPOL TX over Mgmt TX ring:
	 * vendor hw_mmb.c:11011-11046 (PROCESS_EAPOL):
	 * type = 2 (IEEE80211_FTYPE_DATA >> 2)
	 * subtype = 8 (IEEE80211_STYPE_QOS_DATA >> 4)
	 * frame_type = 3 (W600_FRAME_TYPE_EAPOL)
	 * class = 15 (GEN6 max priority)
	 * ep = radio->ep
	 */
	info0_val = FIELD_PREP(GENMASK(25, 24), 2) | /* TX_BSS_EXTRA_TYPE = DATA */
		    FIELD_PREP(GENMASK(29, 26), 8) | /* TX_BSS_EXTRA_SUBTYPE = QOS_DATA */
		    FIELD_PREP(W600_TX_FRAMETYPE, W600_FRAME_TYPE_EAPOL) |
		    FIELD_PREP(W600_TX_VAPID, vap->vap_id);

	if (len >= ETH_HLEN) {
		int sid = wave600_vap_find_tx_sid(vap, eth->h_dest);
		if (sid >= 0) {
			info0_val |= FIELD_PREP(W600_TX_STAID, (u16)sid);
		} else {
			dev_warn_ratelimited(wdev->dev, "Radio %u VAP %u EAPOL TX dropped: unknown destination %pM\n",
					     radio->radio_idx, vap->vap_id, eth->h_dest);
			return -ENOENT;
		}
	} else {
		return -EINVAL;
	}

	spin_lock_irqsave(&dma->tx_lock, flags);
	wave600_dma_mgmt_tx_clean_locked(dma, 32);
	slot_idx = r->write_ptr;
	if (((slot_idx + 1) % r->size) == r->read_ptr) {
		spin_unlock_irqrestore(&dma->tx_lock, flags);
		dev_warn_ratelimited(wdev->dev, "mgmt_tx ring full (w=%u r=%u)\n",
				     slot_idx, r->read_ptr);
		return -ENOSPC;
	}
	slot_va = dma->mgmt_tx_pool + (slot_idx * WAVE600_DMA_MGMT_BUF_SIZE);
	slot_dma = dma->mgmt_tx_pool_dma + (slot_idx * WAVE600_DMA_MGMT_BUF_SIZE);

	memcpy(slot_va, buf, len);

	memset(&hd, 0, sizeof(hd));
	hd.info0 = cpu_to_le32(info0_val);
	hd.info1 = cpu_to_le32(FIELD_PREP(W600_TX_CLASS, 7) |
			       FIELD_PREP(W600_TX_EP, radio->ep));
	hd.payload_addr = cpu_to_le32((u32)slot_dma);
	hd.info3 = cpu_to_le32(FIELD_PREP(W600_TX_SOP_EOP, W600_NO_FRAG) |
			       FIELD_PREP(W600_TX_OFFSET, 0) |
			       FIELD_PREP(W600_TX_LENGTH, len) |
			       W600_OWN_FW);
	hd.bd_index = cpu_to_le32(FIELD_PREP(W600_TX_BD_INDEX, slot_idx));

	wave600_dma_ring_push(dma, r, &hd);
	spin_unlock_irqrestore(&dma->tx_lock, flags);
	return 0;
}

static int wave600_dma_poll(struct napi_struct *napi, int budget)
{
	struct wave600_dma *dma = container_of(napi, struct wave600_dma, napi);
	struct wave600_dev *wdev = dma->wdev;
	bool dc_mode = wdev->dcdp_port && wdev->dcdp_port->active;
	int work;

	/* Drain IPC confirmations/indications while NAPI holds HOST_IRQ_MASK at 0 */
	wave600_ipc_service_control(wdev);
	if (!dc_mode)
		wave600_dma_tx_clean(dma, WAVE600_DMA_RING_SIZE);
	wave600_dma_mgmt_tx_clean(dma, WAVE600_DMA_MGMT_RING_SIZE);
	wave600_dma_mgmt_rx(dma, WAVE600_DMA_MGMT_RING_SIZE);
	/*
	 * In DC_MODE_0 (vendor dc_mode0_xrx500.c), DMA1TX ch 7 and HW UMT0
	 * MSG0 own rx_out -> rx_ring.in_cntr completely in silicon; the CPU
	 * never reads or clears rx_out descriptors during normal traffic.
	 */
	if (dc_mode)
		work = 0;
	else
		work = wave600_dma_rx(dma, budget);

	if (work < budget) {
		if (napi_complete_done(napi, work)) {
			u32 mask = WAVE600_IRQ_ALL;

			if (dc_mode) {
				u32 irq_st = wave600_read32(wdev,
						WAVE600_MAC_GEN_HOST_IRQ_STATUS);
				u32 stuck = irq_st &
					    (WAVE600_IRQ_RX | WAVE600_IRQ_TXOUT);

				if (work == 0 && stuck) {
					if (dma->dc_irq_stuck == 0) {
						u32 *descs = (u32 *)wdev->dcdp_port->rx_out.virt;
						const struct wave600_chi_ring *txc = &wdev->chi.basic.tx_ring;
						const struct wave600_chi_ring *rxc = &wdev->chi.basic.rx_ring;

						dev_info_once(wdev->dev,
							      "DC_MODE_0 stuck IRQ diag: HOST_IRQ_STATUS=0x%08x rx_st=%u tx_st=%u tx_in=%u tx_in_st=%u tx_out=%u rx_in=%u rx_out=%u dc_rx_read=%u rx_out[0]=%08x,%08x,%08x,%08x rx_out[1]=%08x,%08x,%08x,%08x\n",
							      irq_st,
							      ring_hds_to_process(&dma->rx),
							      ring_hds_to_process(&dma->tx),
							      wave600_read32(wdev, txc->in_counter_addr),
							      wave600_read32(wdev, txc->in_status_addr),
							      wave600_read32(wdev, txc->out_counter_addr),
							      wave600_read32(wdev, rxc->in_counter_addr),
							      wave600_read32(wdev, rxc->out_counter_addr),
							      dma->dc_rx_read,
							      descs[0], descs[1], descs[2], descs[3],
							      descs[4], descs[5], descs[6], descs[7]);
					}
					if (++dma->dc_irq_stuck >= 8) {
						dma->dc_irq_suppress |= stuck;
						dev_warn_once(wdev->dev,
							      "DC_MODE_0: suppressing stuck IRQ bits 0x%08x (HOST_IRQ_STATUS=0x%08x, rx_st=%u, tx_st=%u)\n",
							      dma->dc_irq_suppress,
							      irq_st,
							      ring_hds_to_process(&dma->rx),
							      ring_hds_to_process(&dma->tx));
					}
				} else {
					dma->dc_irq_stuck = 0;
				}
				mask &= ~dma->dc_irq_suppress;
			}

			/* Re-enable host interrupts (vendor mask 0x2F minus suppressed) */
			wave600_write32(wdev, WAVE600_MAC_GEN_HOST_IRQ_MASK,
					mask);
			mmiowb();
		}
	}

	return work;
}

bool wave600_dma_schedule_napi(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;

	if (dma->data_path_ready && dma->napi_added) {
		napi_schedule(&dma->napi);
		return true;
	}
	return false;
}

/* ------------------------------------------------------------------ */
/* TX path (vendor _mtlk_hw_send_data)                                 */
/* ------------------------------------------------------------------ */

netdev_tx_t wave600_dma_start_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_ndev_to_radio(ndev);
	struct wave600_dev *wdev;
	struct wave600_dma *dma;
	struct wave600_host_dsc hd;
	dma_addr_t dma_addr;
	u32 bd;
	unsigned long flags;
	u32 info0;
	bool sta_mode;

	if (!vap || !radio)
		goto drop;

	wdev = radio->wdev;
	dma = &wdev->dma;
	sta_mode = wave600_vap_is_sta(vap);

	if (!dma->data_path_ready) {
		dma->tx_dropped++;
		goto drop;
	}

	if (skb->len < ETH_HLEN)
		goto drop;

	/*
	 * EAPOL frames (Ethertype 0x888E / ETH_P_PAE):
	 * In WAV654 FullMAC firmware, when 802.1X filter is closed,
	 * EAPOL frames MUST be dispatched over the Mgmt TX ring (sMangTxRING)
	 * with FRAME_TYPE_EAPOL, rather than the data TX ring (vendor hw_mmb.c:11016).
	 */
	if (skb->protocol == htons(ETH_P_PAE) ||
	    ((struct ethhdr *)skb->data)->h_proto == htons(ETH_P_PAE)) {
		int ret;

		dev_dbg(wdev->dev, "Radio %u VAP %u TX EAPOL frame len=%u dst=%pM\n",
			radio->radio_idx, vap->vap_id, skb->len,
			((struct ethhdr *)skb->data)->h_dest);
		ret = wave600_dma_mgmt_tx_eapol(vap, skb->data, skb->len);
		if (ret == 0) {
			const struct ethhdr *eth = (const struct ethhdr *)skb->data;
			struct wave600_station *sta = wave600_find_tx_sta(vap, eth->h_dest);

			if (sta) {
				sta->tx_packets++;
				sta->tx_bytes += skb->len;
			}
			dma->tx_packets++;
			ndev->stats.tx_packets++;
			ndev->stats.tx_bytes += skb->len;
		} else {
			dma->tx_dropped++;
			ndev->stats.tx_dropped++;
		}
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	if (sta_mode || !is_multicast_ether_addr(skb->data)) {
		int sid = wave600_vap_find_tx_sid(vap, skb->data);

		if (sid < 0) {
			/*
			 * Drop unicast frames for stations not associated on
			 * this VAP (e.g. frames flooded across br-lan to all
			 * APs, or frames to recently disconnected STAs).
			 * Never push unassociated destinations to ARC firmware as
			 * firmware does not complete them, permanently exhausting
			 * the host TX ring.
			 */
			goto drop;
		}
	}

	if (radio->dcdp_port && radio->dcdp_port->active) {
		u16 subif_id = ((u16)vap->vap_id << 8) | (u16)W600_TX_MCF;
		u32 skb_len = skb->len;
		int ret;

		if (sta_mode || !is_multicast_ether_addr(skb->data)) {
			int sid = wave600_vap_find_tx_sid(vap, skb->data);
			struct wave600_station *sta = wave600_find_tx_sta(vap, skb->data);

			if (sid >= 0)
				subif_id = ((u16)vap->vap_id << 8) | ((u16)sid & 0xffu);
			if (sta) {
				sta->tx_packets++;
				sta->tx_bytes += skb_len;
			}
		}
		ret = grx500_dcdp_xmit(radio->dcdp_port, subif_id, skb);
		if (ret == 0) {
			dma->tx_packets++;
			ndev->stats.tx_packets++;
			ndev->stats.tx_bytes += skb_len;
			return NETDEV_TX_OK;
		}
		if (ret == -EBUSY)
			dev_kfree_skb_any(skb);
		dma->tx_dropped++;
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	dma_addr = dma_map_single(wdev->dev, skb->data, skb->len,
				  DMA_TO_DEVICE);
	if (dma_mapping_error(wdev->dev, dma_addr))
		goto drop;

	memset(&hd, 0, sizeof(hd));
	/*
	 * Vendor _mtlk_hw_send_data + _mtlk_mmb_put_hd_to_ring (hw_mmb.c:8346-8437):
	 *  - In DB_2x2 mode, radio_id 0 maps to ep_bit = 1, radio_id 1 maps to ep_bit = 0.
	 *  - VAPID in info0 is radio->vap_id (0 for primary AP on both radios).
	 *  - All 5 HOST_DSC words are converted with cpu_to_le32() on write.
	 */
	info0 = FIELD_PREP(W600_TX_VAPID, vap->vap_id) |
		FIELD_PREP(W600_TX_FRAMETYPE, W600_FRAME_TYPE_ETHERNET);
	if (!sta_mode && is_multicast_ether_addr(skb->data)) {
		info0 |= W600_TX_MCF;
	} else {
		int sid = wave600_vap_find_tx_sid(vap, skb->data);

		if (sid >= 0)
			info0 |= FIELD_PREP(W600_TX_STAID, (u16)sid);
		else
			info0 |= W600_TX_UNKNOWN_SID;
	}
	hd.info0 = cpu_to_le32(info0);
	hd.info1 = cpu_to_le32(FIELD_PREP(W600_TX_CLASS, skb->priority & 7) |
			       FIELD_PREP(W600_TX_EP, radio->ep));
	hd.payload_addr = cpu_to_le32((u32)(dma_addr & ~7));
	hd.info3 = cpu_to_le32(FIELD_PREP(W600_TX_SOP_EOP, W600_NO_FRAG) |
			       FIELD_PREP(W600_TX_OFFSET, dma_addr & 7) |
			       FIELD_PREP(W600_TX_LENGTH, skb->len) |
			       W600_OWN_FW);

	spin_lock_irqsave(&dma->tx_lock, flags);
	wave600_dma_tx_clean_locked(dma, 64);
	if (dma->tx_free_top == 0) {
		spin_unlock_irqrestore(&dma->tx_lock, flags);
		dma->tx_dropped++;
		goto drop_unmap;
	}
	bd = dma->tx_free_bds[--dma->tx_free_top];
	dma->tx_skbs[bd] = skb;
	dma->tx_dma[bd] = dma_addr;
	dma->tx_len[bd] = skb->len;
	dma->tx_write = (dma->tx_write + 1) % WAVE600_DMA_RING_SIZE;
	dma->tx_in_use++;

	if (dma->tx_in_use >= WAVE600_DMA_RING_SIZE - 32) {
		int i, v;

		for (i = 0; i < 2; i++) {
			for (v = 0; v < WAVE600_MAX_VAPS_PER_RADIO; v++) {
				struct wave600_vap *tvap = wdev->radios[i].vaps[v];
				struct net_device *d = tvap ? tvap->ndev : NULL;

				if (d && !netif_queue_stopped(d))
					netif_stop_queue(d);
			}
		}
	}

	hd.bd_index = cpu_to_le32(FIELD_PREP(W600_TX_BD_INDEX, bd));
	wave600_dma_ring_push(dma, &dma->tx, &hd);
	spin_unlock_irqrestore(&dma->tx_lock, flags);
	if (sta_mode || !is_multicast_ether_addr(skb->data)) {
		struct wave600_station *sta = wave600_find_tx_sta(vap, skb->data);

		if (sta) {
			sta->tx_packets++;
			sta->tx_bytes += skb->len;
		}
	}
	dma->tx_packets++;
	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;

	return NETDEV_TX_OK;

drop_unmap:
	dma_unmap_single(wdev->dev, dma_addr, skb->len, DMA_TO_DEVICE);
drop:
	dev_kfree_skb_any(skb);
	ndev->stats.tx_dropped++;
	return NETDEV_TX_OK;
}

/* ------------------------------------------------------------------ */
/* DATA_PATH_INIT (0x040E) - bind all four rings to the firmware       */
/* ------------------------------------------------------------------ */

/* Vendor DC_DP_RING_HW_MODE0 ring geometry (hw_mmb.c 7614-7616, mhi_umi.h GEN5_*_RING_SIZE=4096) */
#define WAVE600_DC_RING_SIZE		4096
#define WAVE600_DC_HD_SIZE		16	/* GRX350_HW_HD_SIZE (4*4) */
#define WAVE600_DC_HD_TXOUT_SIZE		4	/* GRX350_HW_HD_TXOUT_SIZE (4*1) */
#define WAVE600_DATA_PATH_MODE_DC_NONE		0	/* mhi_umi.h DataPathMode_e: pure SW rings */
#define WAVE600_DATA_PATH_MODE_DC_MODE_0	1	/* mhi_umi.h DataPathMode_e */

struct wave600_umi_data_path_init {
	u32 tx_in_ring_start;
	u32 tx_in_ring_size_bytes;
	u32 tx_out_ring_start;
	u32 tx_out_ring_size_bytes;
	u32 rx_in_ring_start;
	u32 rx_in_ring_size_bytes;
	u32 rx_out_ring_start;
	u32 rx_out_ring_size_bytes;
	u32 mang_tx_ring_start;
	u32 mang_tx_ring_size_bytes;
	u32 mang_rx_ring_start;
	u32 mang_rx_ring_size_bytes;
	u32 tx_out_ready_counter_addr;
	u32 rx_out_ready_counter_addr;
	u32 tx_in_freed_counter_addr;
	u32 rx_in_freed_counter_addr;
	u16 logger_rx_sid;
	u8 data_path_mode;		/* DataPathMode_e: 0=DC_NONE, 1=DC_MODE_0 */
	u8 logger_max_stream_number;
	u8 host_endianess_mode;		/* 1 = HOST_ENDIANESS_MODE_BE */
	u8 hd_own_bit_value;		/* 1 = WLAN_HOST_OWN_BIT_VALUE */
	u8 fw_interface;
	u8 cbm_fragmentation_wa_enable;
	u8 ep3_msb;
	u8 reserved[3];
} __packed;

static int wave600_dma_data_path_init(struct wave600_dma *dma)
{
	struct wave600_dev *wdev = dma->wdev;
	struct wave600_umi_data_path_init p;
	u32 hd_sz = sizeof(struct wave600_host_dsc);

	memset(&p, 0, sizeof(p));
	/*
	 * Software data path configuration (hw_mmb.c lines 7796-7808):
	 * In DATA_PATH_MODE_DC_NONE, all 4 rings (TX, RX, Mgmt TX, Mgmt RX)
	 * are standard HOST_DSC descriptor rings allocated in host memory.
	 * Both in and out ring start addresses point to the corresponding
	 * ring DMA address, and size is count * sizeof(struct wave600_host_dsc).
	 * UMI payload scalars are little-endian on the wire (vendor
	 * HOST_TO_MAC32 = cpu_to_le32, mtlkinc.h); the firmware programs
	 * its ring engines from these exact values.
	 */
	if (wdev->dcdp_port && wdev->dcdp_port->active) {
		struct grx500_dcdp_port *port = wdev->dcdp_port;

		p.tx_in_ring_start = cpu_to_le32((u32)port->tx_in.phys);
		p.tx_in_ring_size_bytes = cpu_to_le32(port->tx_in.entries * WAVE600_DC_HD_SIZE);
		p.tx_out_ring_start = cpu_to_le32((u32)port->tx_out.phys);
		p.tx_out_ring_size_bytes = cpu_to_le32(port->tx_out.entries * WAVE600_DC_HD_TXOUT_SIZE);
		p.rx_in_ring_start = 0;
		p.rx_in_ring_size_bytes = 0;
		p.rx_out_ring_start = cpu_to_le32((u32)port->rx_out.phys);
		p.rx_out_ring_size_bytes = cpu_to_le32(port->rx_out.entries * WAVE600_DC_HD_SIZE);
		p.data_path_mode = WAVE600_DATA_PATH_MODE_DC_MODE_0;
		p.ep3_msb = (0x0f & port->ep_id) >> 1;
	} else {
		p.tx_in_ring_start = cpu_to_le32((u32)dma->tx.dma);
		p.tx_in_ring_size_bytes = cpu_to_le32(dma->tx.size * hd_sz);
		p.tx_out_ring_start = cpu_to_le32((u32)dma->tx.dma);
		p.tx_out_ring_size_bytes = cpu_to_le32(dma->tx.size * hd_sz);
		p.rx_in_ring_start = cpu_to_le32((u32)dma->rx.dma);
		p.rx_in_ring_size_bytes = cpu_to_le32(dma->rx.size * hd_sz);
		p.rx_out_ring_start = cpu_to_le32((u32)dma->rx.dma);
		p.rx_out_ring_size_bytes = cpu_to_le32(dma->rx.size * hd_sz);
		p.data_path_mode = WAVE600_DATA_PATH_MODE_DC_NONE;
		p.ep3_msb = 7;			/* vendor ep3Msb = 7 (hybrid log line 77) */
	}
	p.mang_tx_ring_start = cpu_to_le32((u32)dma->mgmt_tx.dma);
	p.mang_tx_ring_size_bytes = cpu_to_le32(dma->mgmt_tx.size * hd_sz);
	p.mang_rx_ring_start = cpu_to_le32((u32)dma->mgmt_rx.dma);
	p.mang_rx_ring_size_bytes = cpu_to_le32(dma->mgmt_rx.size * hd_sz);
	p.host_endianess_mode = 1;	/* HOST_ENDIANESS_MODE_BE (rule 22) */
	p.hd_own_bit_value = 1;		/* WLAN_HOST_OWN_BIT_VALUE */
	p.cbm_fragmentation_wa_enable = 0;
	p.fw_interface = wdev->radio_idx;
	p.logger_max_stream_number = 1;	/* vendor rtlog default (old fixed 1) */
	p.logger_rx_sid = cpu_to_le16(127); /* vendor HOST_TO_MAC16(127) */

	return wave600_ipc_cmd(wdev, WAVE600_UM_MAN_DATA_PATH_INIT_REQ,
			       WAVE600_MC_MAN_DATA_PATH_INIT_CFM,
			       &p, sizeof(p), NULL, 0, 5000);
}

/* ------------------------------------------------------------------ */
/* Init / cleanup                                                       */
/* ------------------------------------------------------------------ */

extern const struct net_device_ops wave600_netdev_ops;

static int wave600_netdev_open(struct net_device *ndev)
{
	netif_start_queue(ndev);
	return 0;
}

static int wave600_netdev_stop(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	wave600_cfg80211_stop_sta(wave600_ndev_to_vap(ndev));
	return 0;
}

static int wave600_ndo_setup_tc(struct net_device *ndev, enum tc_setup_type type,
				void *type_data)
{
	return grx500_dcdp_setup_tc(type, type_data);
}

static int wave600_ndo_set_mac_address(struct net_device *ndev, void *addr)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	int ret;

	ret = eth_mac_addr(ndev, addr);
	if (ret)
		return ret;

	/* Sync MIB_IEEE_ADDRESS immediately for master VAP and active VSTA VAPs. */
	if (vap && (vap->vap_id == 0 || (wave600_vap_is_sta(vap) && vap->vap_added)) &&
	    vap->radio && vap->radio->wdev &&
	    vap->radio->wdev->state == W600_STATE_RUNNING &&
	    !atomic_read(&vap->radio->wdev->in_recovery))
		wave600_send_mib_ieee_addr(vap);

	return 0;
}

const struct net_device_ops wave600_netdev_ops = {
	.ndo_open = wave600_netdev_open,
	.ndo_stop = wave600_netdev_stop,
	.ndo_start_xmit = wave600_dma_start_xmit,
	.ndo_setup_tc = wave600_ndo_setup_tc,
	.ndo_set_mac_address = wave600_ndo_set_mac_address,
	.ndo_validate_addr = eth_validate_addr,
};

/*
 * Post the RX buffers into the SHRAM RD pool at the vendor pre-activation
 * position (hw_mmb_card steps HW_RX_DATA_BUFFERS / HW_RX_MGMT_BUFFERS run
 * right after the CHI magic wait, BEFORE the SW_RESET and the whole
 * calibration sequence). Vendor SW-mode _mtlk_mmb_prealloc_rx_data_buffers
 * allocates every pool buffer and writes its payload address + pool index
 * into the SHRAM RD pool entry - the same entries this driver fills.
 * The FW application initializes against a filled pool; the previous late
 * position (after HDK/ProgModel/RF cal) left the pool empty during the
 * entire calibration sequence.
 */
int wave600_dma_post_rx_pool(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	const struct wave600_chi_area *chi = &wdev->chi;
	int ret;

	if (dma->pool_posted)
		return 0;

	dma->wdev = wdev;
	dma->rd_pool_num = chi->basic.rd_pool.num_rds;
	dma->rd_size = chi->basic.rd_pool.rd_size;
	dma->rd_payload_off = chi->basic.rd_pool.payload_offset;
	dma->rd_idx_off = chi->basic.rd_pool.bd_index_offset;
	/* Full BAR0-relative offset, like the ring counters: the vendor
	 * maps the pool as mmb_base + u32RdPoolBaseAddress (hw_mmb.c:3204).
	 */
	dma->rd_pool_off = chi->basic.rd_pool.pool_base_addr;
	dma->rd_mgmt_num = chi->basic.rd_pool.num_mgt_rds;
	if (!dma->rd_pool_num || !dma->rd_size) {
		dev_err(wdev->dev, "invalid RD pool geometry (%u x %u)\n",
			dma->rd_pool_num, dma->rd_size);
		return -EINVAL;
	}

	dma->rx_bufs = kcalloc(dma->rd_pool_num, sizeof(*dma->rx_bufs), GFP_KERNEL);
	dma->mgmt_bufs = kcalloc(dma->rd_mgmt_num, sizeof(*dma->mgmt_bufs), GFP_KERNEL);
	if (!dma->rx_bufs || !dma->mgmt_bufs) {
		dev_err(wdev->dev,
			"buf array kcalloc failed: data %u x %zu, mgmt %u x %zu\n",
			dma->rd_pool_num, sizeof(*dma->rx_bufs),
			dma->rd_mgmt_num, sizeof(*dma->mgmt_bufs));
		ret = -ENOMEM;
		goto err_arrays;
	}

	ret = rx_bufs_alloc(dma, dma->rx_bufs, dma->rd_pool_num,
			   WAVE600_DMA_RX_BUF_SIZE, false);
	if (ret)
		goto err_bufs;
	ret = rx_bufs_alloc(dma, dma->mgmt_bufs, dma->rd_mgmt_num,
			   WAVE600_DMA_MGMT_BUF_SIZE, true);
	if (ret)
		goto err_bufs;

	dma->pool_posted = true;
	dev_info(wdev->dev,
		 "RD pool posted (pre-activation): %u data (%u B) + %u mgmt (%u B) buffers, entry %u B (payload +%u, idx +%u)\n",
		 dma->rd_pool_num, WAVE600_DMA_RX_BUF_SIZE, dma->rd_mgmt_num,
		 WAVE600_DMA_MGMT_BUF_SIZE, dma->rd_size,
		 dma->rd_payload_off, dma->rd_idx_off);
	return 0;

err_bufs:
	rx_bufs_free(dma, dma->rx_bufs, dma->rd_pool_num);
	rx_bufs_free(dma, dma->mgmt_bufs, dma->rd_mgmt_num);
err_arrays:
	kfree(dma->rx_bufs);
	kfree(dma->mgmt_bufs);
	dma->rx_bufs = NULL;
	dma->mgmt_bufs = NULL;
	return ret;
}

void wave600_dma_repost_rx_pool(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	u32 i;

	if (!dma->pool_posted || !dma->rx_bufs || !dma->mgmt_bufs)
		return;

	for (i = 0; i < dma->rd_pool_num; i++) {
		if (dma->rx_bufs[i].skb)
			rd_pool_set_entry(dma, i, dma->rx_bufs[i].dma, false);
	}

	for (i = 0; i < dma->rd_mgmt_num; i++) {
		if (dma->mgmt_bufs[i].skb)
			rd_pool_set_entry(dma, i, dma->mgmt_bufs[i].dma, true);
	}

	dev_info(wdev->dev, "RD pool descriptors re-posted to SHRAM after recovery\n");
}

static void wave600_dma_ring_reset(struct wave600_dev *wdev, struct wave600_dma_ring *r)
{
	if (!r || !r->descs)
		return;
	memset(r->descs, 0, r->size * sizeof(struct wave600_host_dsc));
	r->read_ptr = 0;
	r->write_ptr = 0;
	if (r->in_cntr)
		__raw_writel(0, r->in_cntr);
	if (r->out_cntr)
		__raw_writel(0, r->out_cntr);
}

void wave600_dma_reset_rings(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	u32 i;

	wave600_dma_ring_reset(wdev, &dma->tx);
	wave600_dma_ring_reset(wdev, &dma->rx);
	wave600_dma_ring_reset(wdev, &dma->mgmt_tx);
	wave600_dma_ring_reset(wdev, &dma->mgmt_rx);
	for (i = 0; i < WAVE600_DMA_RING_SIZE; i++)
		dma->tx_free_bds[i] = WAVE600_DMA_RING_SIZE - 1 - i;
	dma->tx_free_top = WAVE600_DMA_RING_SIZE;
	dma->dc_rx_read = 0;
	if (wdev->dcdp_port && wdev->dcdp_port->active) {
		int dc_ret = grx500_dcdp_reset_port(wdev->dcdp_port);

		if (dc_ret)
			dev_warn(wdev->dev, "DCDP port reset during recovery failed: %d\n",
				 dc_ret);
	}
	dev_info(wdev->dev, "DMA host descriptor rings reset for recovery\n");
}

static void dc_rings_free(struct wave600_dev *wdev, struct wave600_dma *dma)
{
	if (dma->dc_tx_in)
		dma_free_coherent(wdev->dev,
				  dma->dc_ring_size * WAVE600_DC_HD_SIZE,
				  dma->dc_tx_in, dma->dc_tx_in_dma);
	if (dma->dc_rx_out)
		dma_free_coherent(wdev->dev,
				  dma->dc_ring_size * WAVE600_DC_HD_SIZE,
				  dma->dc_rx_out, dma->dc_rx_out_dma);
	if (dma->dc_tx_out)
		dma_free_coherent(wdev->dev,
				  dma->dc_ring_size * WAVE600_DC_HD_TXOUT_SIZE,
				  dma->dc_tx_out, dma->dc_tx_out_dma);
	dma->dc_tx_in = NULL;
	dma->dc_rx_out = NULL;
	dma->dc_tx_out = NULL;
}

__maybe_unused static int dc_rings_alloc(struct wave600_dev *wdev, struct wave600_dma *dma)
{
	dma->dc_ring_size = WAVE600_DC_RING_SIZE;

	dma->dc_tx_in = dma_alloc_coherent(wdev->dev,
					   dma->dc_ring_size * WAVE600_DC_HD_SIZE,
					   &dma->dc_tx_in_dma, GFP_KERNEL);
	dma->dc_rx_out = dma_alloc_coherent(wdev->dev,
					    dma->dc_ring_size * WAVE600_DC_HD_SIZE,
					    &dma->dc_rx_out_dma, GFP_KERNEL);
	dma->dc_tx_out = dma_alloc_coherent(wdev->dev,
					    dma->dc_ring_size * WAVE600_DC_HD_TXOUT_SIZE,
					    &dma->dc_tx_out_dma, GFP_KERNEL);

	if (!dma->dc_tx_in || !dma->dc_rx_out || !dma->dc_tx_out) {
		dc_rings_free(wdev, dma);
		return -ENOMEM;
	}

	memset(dma->dc_tx_in, 0, dma->dc_ring_size * WAVE600_DC_HD_SIZE);
	memset(dma->dc_rx_out, 0, dma->dc_ring_size * WAVE600_DC_HD_SIZE);
	memset(dma->dc_tx_out, 0, dma->dc_ring_size * WAVE600_DC_HD_TXOUT_SIZE);

	dev_info(wdev->dev,
		 "DC mode 0 rings: tx_in %u x %u B (dma %pad), rx_out %u x %u B (dma %pad), tx_out %u x %u B (dma %pad)\n",
		 dma->dc_ring_size, WAVE600_DC_HD_SIZE, &dma->dc_tx_in_dma,
		 dma->dc_ring_size, WAVE600_DC_HD_SIZE, &dma->dc_rx_out_dma,
		 dma->dc_ring_size, WAVE600_DC_HD_TXOUT_SIZE, &dma->dc_tx_out_dma);
	return 0;
}

/*
 * Vendor pre-activation steps HW_DAT_REQ_BDR / HW_DAT_IND_BDR: allocate
 * the host mirror rings and bind their SHRAM counter registers. No
 * firmware message is sent here; the rings are bound to the firmware
 * later in card finalize (wave600_dma_data_path_start, vendor step
 * HW_DATA_PATH).
 */
static ssize_t dc_diag_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct wave600_dev *wdev = pci_get_drvdata(pdev);
	struct wave600_dma *dma;
	const struct wave600_chi_basic *b;
	int len = 0, i;

	if (!wdev)
		return -ENODEV;
	dma = &wdev->dma;
	b = &wdev->chi.basic;

	len += sysfs_emit_at(buf, len,
		"irq status=%08x mask=%08x phi=%08x vec=%08x suppress=%08x stuck=%u\n"
		"bar0=%pa dp_ready=%u stats rx=%u tx=%u tx_done=%u tx_drop=%u dc_rx_read=%u\n"
		"chi_tx in=%06x in_st=%06x out=%06x out_st=%06x be_in=%06x be_out=%06x\n"
		"chi_rx in=%06x in_st=%06x out=%06x out_st=%06x be_in=%06x be_out=%06x\n",
		wave600_read32(wdev, WAVE600_MAC_GEN_HOST_IRQ_STATUS),
		wave600_read32(wdev, WAVE600_MAC_GEN_HOST_IRQ_MASK),
		wave600_read32(wdev, WAVE600_MAC_GEN_PHI_IRQ),
		wave600_read32(wdev, WAVE600_SOC_PCIE_INTR_VEC),
		dma->dc_irq_suppress, dma->dc_irq_stuck,
		&wdev->bar0_phys, dma->data_path_ready,
		dma->rx_packets, dma->tx_packets, dma->tx_done,
		dma->tx_dropped, dma->dc_rx_read,
		b->tx_ring.in_counter_addr, b->tx_ring.in_status_addr,
		b->tx_ring.out_counter_addr, b->tx_ring.out_status_addr,
		b->tx_ring.in_counter_addr_be, b->tx_ring.out_freed_counter_addr_be,
		b->rx_ring.in_counter_addr, b->rx_ring.in_status_addr,
		b->rx_ring.out_counter_addr, b->rx_ring.out_status_addr,
		b->rx_ring.in_counter_addr_be, b->rx_ring.out_freed_counter_addr_be);

	for (i = 0; i < 2; i++) {
		struct wave600_radio *r = &wdev->radios[i];
		int v;

		for (v = 0; v < WAVE600_MAX_VAPS_PER_RADIO; v++) {
			struct wave600_vap *vap = r->vaps[v];
			struct net_device *nd = vap ? vap->ndev : NULL;

			if (nd)
				len += sysfs_emit_at(buf, len,
					"radio%d=%s vap=%u up=%u carrier=%u qstop=%u rx=%lu tx=%lu drop=%lu\n",
					i, nd->name, vap->vap_id, !!netif_running(nd),
					!!netif_carrier_ok(nd), !!netif_queue_stopped(nd),
					nd->stats.rx_packets, nd->stats.tx_packets,
					nd->stats.tx_dropped);
		}
	}

	if (dma->rd_pool_off && dma->rd_size) {
		for (i = 0; i < 2; i++)
			len += sysfs_emit_at(buf, len,
				"rd_pool[%d] addr=%08x idx=%u\n", i,
				__raw_readl(wdev->bar0 + dma->rd_pool_off + i * dma->rd_size + dma->rd_payload_off),
				__raw_readl(wdev->bar0 + dma->rd_pool_off + i * dma->rd_size + dma->rd_idx_off));
	}

	len += sysfs_emit_at(buf, len,
		"tx  in=%08x in_st=%08x out=%08x out_st=%08x be_in=%08x be_out=%08x\n"
		"rx  in=%08x in_st=%08x out=%08x out_st=%08x be_in=%08x be_out=%08x\n"
		"mtx in=%08x in_st=%08x out=%08x out_st=%08x\n"
		"mrx in=%08x in_st=%08x out=%08x out_st=%08x\n",
		wave600_read32(wdev, b->tx_ring.in_counter_addr),
		wave600_read32(wdev, b->tx_ring.in_status_addr),
		wave600_read32(wdev, b->tx_ring.out_counter_addr),
		wave600_read32(wdev, b->tx_ring.out_status_addr),
		b->tx_ring.in_counter_addr_be ? wave600_read32(wdev, b->tx_ring.in_counter_addr_be) : 0,
		b->tx_ring.out_freed_counter_addr_be ? wave600_read32(wdev, b->tx_ring.out_freed_counter_addr_be) : 0,
		wave600_read32(wdev, b->rx_ring.in_counter_addr),
		wave600_read32(wdev, b->rx_ring.in_status_addr),
		wave600_read32(wdev, b->rx_ring.out_counter_addr),
		wave600_read32(wdev, b->rx_ring.out_status_addr),
		b->rx_ring.in_counter_addr_be ? wave600_read32(wdev, b->rx_ring.in_counter_addr_be) : 0,
		b->rx_ring.out_freed_counter_addr_be ? wave600_read32(wdev, b->rx_ring.out_freed_counter_addr_be) : 0,
		wave600_read32(wdev, b->mang_tx_ring.in_counter_addr),
		wave600_read32(wdev, b->mang_tx_ring.in_status_addr),
		wave600_read32(wdev, b->mang_tx_ring.out_counter_addr),
		wave600_read32(wdev, b->mang_tx_ring.out_status_addr),
		wave600_read32(wdev, b->mang_rx_ring.in_counter_addr),
		wave600_read32(wdev, b->mang_rx_ring.in_status_addr),
		wave600_read32(wdev, b->mang_rx_ring.out_counter_addr),
		wave600_read32(wdev, b->mang_rx_ring.out_status_addr));

	if (wdev->dcdp_port) {
		struct grx500_dcdp_port *p = wdev->dcdp_port;

		len += sysfs_emit_at(buf, len,
			"dcdp active=%u ep=%u pid=%u tmu_port=%u q=%u umt=%u dma_cid=%u tx_in=%pa tx_out=%pa rx_out=%pa\n",
			p->active, p->ep_id, p->cbm_pid, p->tmu_port,
			p->tmu_queue, p->umt_id, p->dma_cid,
			&p->tx_in.phys, &p->tx_out.phys, &p->rx_out.phys);

		if (p->tx_in.virt) {
			void __iomem *ti = p->tx_in.virt;

			for (i = 0; i < 32; i++)
				len += sysfs_emit_at(buf, len,
					"tx_in[%02d]=%08x %08x %08x %08x\n",
					i,
					__raw_readl(ti + i * 16),
					__raw_readl(ti + i * 16 + 4),
					__raw_readl(ti + i * 16 + 8),
					__raw_readl(ti + i * 16 + 12));
		}
		if (p->rx_out.virt) {
			void __iomem *ro = (void __iomem *)p->rx_out.virt;
			u32 n = p->rx_out.entries ? p->rx_out.entries : 1;
			int off;

			len += sysfs_emit_at(buf, len,
				"arc_mips_ctl lm0=%08x lm1=%08x um=%08x\n",
				wave600_read32(wdev, WAVE600_SYS_IF_LM0_MIPS_CTL),
				wave600_read32(wdev, WAVE600_SYS_IF_LM1_MIPS_CTL),
				wave600_read32(wdev, WAVE600_SYS_IF_UM_MIPS_CTL));
			for (off = -2; off <= 2; off++) {
				u32 idx = (dma->dc_rx_read + n + off) % n;
				void __iomem *d = ro + idx * 16;

				len += sysfs_emit_at(buf, len,
					"rx_out[%u]=%08x %08x %08x %08x\n",
					idx,
					__raw_readl(d), __raw_readl(d + 4),
					__raw_readl(d + 8), __raw_readl(d + 12));
			}
		}
	}

	return len;
}
static DEVICE_ATTR_RO(dc_diag);

int wave600_dma_init(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	u32 rx_ring_size, i;
	int ret;

	spin_lock_init(&dma->tx_lock);
	for (i = 0; i < WAVE600_DMA_RING_SIZE; i++)
		dma->tx_free_bds[i] = WAVE600_DMA_RING_SIZE - 1 - i;
	dma->tx_free_top = WAVE600_DMA_RING_SIZE;

	dev_info(wdev->dev,
		 "CHI RD pool raw: base=0x%08x rd_size=%u payload_off=%u idx_off=%u num_rds=%u num_mgt=%u\n",
		 wdev->chi.basic.rd_pool.pool_base_addr, wdev->chi.basic.rd_pool.rd_size,
		 wdev->chi.basic.rd_pool.payload_offset,
		 wdev->chi.basic.rd_pool.bd_index_offset,
		 wdev->chi.basic.rd_pool.num_rds, wdev->chi.basic.rd_pool.num_mgt_rds);

	/*
	 * The RX ring is clamped to the RD pool size from the CHI snapshot
	 * (sRdPOOL), independent of the pool buffer posting step.
	 */
	rx_ring_size = min_t(u32, WAVE600_DMA_RING_SIZE,
			     wdev->chi.basic.rd_pool.num_rds);

	ret = wave600_dma_ring_alloc(wdev, &dma->tx, WAVE600_DMA_RING_SIZE,
				     &wdev->chi.basic.tx_ring, "TX");
	if (ret)
		return ret;
	ret = wave600_dma_ring_alloc(wdev, &dma->rx, rx_ring_size,
				     &wdev->chi.basic.rx_ring, "RX");
	if (ret)
		goto err_rx;
	ret = wave600_dma_ring_alloc(wdev, &dma->mgmt_tx, WAVE600_DMA_MGMT_RING_SIZE,
				     &wdev->chi.basic.mang_tx_ring, "Mgmt TX");
	if (ret)
		goto err_rx;
	ret = wave600_dma_ring_alloc(wdev, &dma->mgmt_rx, WAVE600_DMA_MGMT_RING_SIZE,
				     &wdev->chi.basic.mang_rx_ring, "Mgmt RX");
	if (ret)
		goto err_mtx;

	dma->mgmt_tx_pool = dma_alloc_coherent(wdev->dev,
					       WAVE600_DMA_MGMT_RING_SIZE * WAVE600_DMA_MGMT_BUF_SIZE,
					       &dma->mgmt_tx_pool_dma, GFP_KERNEL);
	if (!dma->mgmt_tx_pool) {
		ret = -ENOMEM;
		goto err_pool;
	}

	/*
	 * Vendor hw_mmb.c:7586 + dc_mode0_xrx500.c:997: UMT destination base is
	 * rx_ring.in_counter_addr (MSG0, DMA1TX ch 7 HW completions); tx_ring's
	 * in_counter_addr sits immediately at +4 (MSG1, SW UMT DQM4 DQPC).
	 */
	if (!wdev->aux && wdev->bar0_phys && wdev->chi.basic.rx_ring.in_counter_addr) {
		u32 umt_dst = (u32)(wdev->bar0_phys +
				    wdev->chi.basic.rx_ring.in_counter_addr);
		int i;

		for (i = 0; i < 2; i++) {
			u32 ep = (i == 0) ? GRX500_DCDP_EP_WLAN0 : GRX500_DCDP_EP_WLAN1;
			int dc_ret = grx500_dcdp_register_radio(ep, NULL, umt_dst,
								  WAVE600_DC_RING_SIZE,
								  &wdev->radios[i].dcdp_port);
			if (dc_ret) {
				dev_warn(wdev->dev,
					 "DirectConnect DC_MODE_0 radio%d unavailable (%d), using DC_NONE\n",
					 i, dc_ret);
				wdev->radios[i].dcdp_port = NULL;
			}
		}
		/* Primary port for shared rx_out ring and UMI config */
		wdev->dcdp_port = wdev->radios[0].dcdp_port;
	}

	if (!wdev->aux)
		device_create_file(wdev->dev, &dev_attr_dc_diag);

	return 0;

err_pool:
	wave600_dma_ring_free(wdev, &dma->mgmt_rx);
err_mtx:
	wave600_dma_ring_free(wdev, &dma->mgmt_rx);
err_rx:
	wave600_dma_ring_free(wdev, &dma->mgmt_tx);
	wave600_dma_ring_free(wdev, &dma->rx);
	wave600_dma_ring_free(wdev, &dma->tx);
	return ret;
}

/*
 * Vendor card finalize step HW_DATA_PATH (_mtlk_mmb_data_path_init):
 * UM_MAN_DATA_PATH_INIT_REQ binds the prepared rings to the firmware.
 * Vendor finalize order: SW_RESET -> DATA_PATH -> HW_DEP_CFG.
 */
int wave600_dma_data_path_start(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	int ret;

	ret = wave600_dma_data_path_init(dma);
	if (ret) {
		dev_err(wdev->dev, "DATA_PATH_INIT failed: %d\n", ret);
		return ret;
	}

	dma->data_path_ready = true;
	dev_info(wdev->dev, "data path initialized (DATA_PATH_INIT confirmed)\n");
	return 0;
}

/*
 * Bind the AP netdevs (created by the cfg80211 layer, which owns their
 * lifecycle) to the DMA layer: NAPI, carrier state and TX queues.
 */
static int wave600_dcdp_get_subif(struct net_device *ndev, const u8 *mac,
				  u16 *subif_id)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	int sid;

	if (!vap || !mac || !subif_id)
		return -EINVAL;

	/* Routed STA traffic may target a gateway/host behind the associated AP. */
	sid = wave600_vap_find_tx_sid(vap, mac);
	if (sid < 0)
		return -ENOENT;

	*subif_id = ((u16)vap->vap_id << 8) | ((u16)sid & 0xffu);
	return 0;
}

void wave600_dma_bind_vap(struct wave600_vap *vap)
{
	struct wave600_radio *radio;

	if (!vap || !vap->ndev)
		return;
	radio = vap->radio;
	if (radio->dcdp_port && radio->dcdp_port->active)
		grx500_dcdp_bind_netdev(radio->dcdp_port, vap->ndev,
					wave600_dcdp_get_subif);
}

void wave600_dma_unbind_vap(struct wave600_vap *vap)
{
	if (!vap || !vap->ndev)
		return;
	grx500_dcdp_unbind_netdev(vap->ndev);
}

void wave600_dma_attach(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	int i, v;

	dma->ndev = wdev->radios[0].vaps[0] ? wdev->radios[0].vaps[0]->ndev : NULL;
	wave600_dma_enable_napi(wdev);

	for (i = 0; i < 2; i++) {
		for (v = 0; v < WAVE600_MAX_VAPS_PER_RADIO; v++) {
			struct wave600_vap *vap = wdev->radios[i].vaps[v];
			struct net_device *ndev = vap ? vap->ndev : NULL;

			if (ndev) {
				wave600_dma_bind_vap(vap);
				netif_carrier_off(ndev);
				netif_tx_stop_all_queues(ndev);
				netif_start_queue(ndev);
			}
		}
	}
}

void wave600_dma_enable_napi(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;

	dma->dc_rx_read = 0;
	init_dummy_netdev(&dma->napi_dev);
	netif_napi_add(&dma->napi_dev, &dma->napi, wave600_dma_poll);
	napi_enable(&dma->napi);
	dma->napi_added = true;
}

void wave600_dma_stop_netdev(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	int i;

	if (dma->napi_added) {
		dma->napi_added = false;
		napi_disable(&dma->napi);
		netif_napi_del(&dma->napi);
	}
	for (i = 0; i < 2; i++) {
		int v;

		for (v = 0; v < WAVE600_MAX_VAPS_PER_RADIO; v++) {
			struct wave600_vap *vap = wdev->radios[i].vaps[v];
			struct net_device *ndev = vap ? vap->ndev : NULL;

			if (ndev) {
				grx500_dcdp_unbind_netdev(ndev);
				netif_tx_disable(ndev);
			}
		}
	}
}

void wave600_dma_cleanup(struct wave600_dev *wdev)
{
	struct wave600_dma *dma = &wdev->dma;
	int i;

	if (!wdev->aux)
		device_remove_file(wdev->dev, &dev_attr_dc_diag);

	if (wdev->dcdp_port || wdev->radios[1].dcdp_port) {
		for (i = 0; i < 2; i++) {
			int v;

			for (v = 0; v < WAVE600_MAX_VAPS_PER_RADIO; v++) {
				struct wave600_vap *vap = wdev->radios[i].vaps[v];

				if (vap && vap->ndev)
					grx500_dcdp_unbind_netdev(vap->ndev);
			}
			if (wdev->radios[i].dcdp_port) {
				grx500_dcdp_unregister_radio(wdev->radios[i].dcdp_port);
				wdev->radios[i].dcdp_port = NULL;
			}
		}
		wdev->dcdp_port = NULL;
	}
	dma->data_path_ready = false;
	rx_bufs_free(dma, dma->rx_bufs, dma->rd_pool_num);
	rx_bufs_free(dma, dma->mgmt_bufs, dma->rd_mgmt_num);
	kfree(dma->rx_bufs);
	kfree(dma->mgmt_bufs);
	/* Idempotent cleanup: a second call must be a no-op */
	dma->rx_bufs = NULL;
	dma->mgmt_bufs = NULL;
	dma->rd_pool_num = 0;
	dma->rd_mgmt_num = 0;
	dma->pool_posted = false;
	if (dma->mgmt_tx_pool) {
		dma_free_coherent(wdev->dev,
				  WAVE600_DMA_MGMT_RING_SIZE * WAVE600_DMA_MGMT_BUF_SIZE,
				  dma->mgmt_tx_pool, dma->mgmt_tx_pool_dma);
		dma->mgmt_tx_pool = NULL;
	}
	for (i = 0; i < WAVE600_DMA_RING_SIZE; i++) {
		if (dma->tx_skbs[i]) {
			if (dma->tx_dma[i]) {
				dma_unmap_single(wdev->dev, dma->tx_dma[i],
						 dma->tx_len[i], DMA_TO_DEVICE);
				dma->tx_dma[i] = 0;
				dma->tx_len[i] = 0;
			}
			dev_kfree_skb_any(dma->tx_skbs[i]);
			dma->tx_skbs[i] = NULL;
		}
	}
	dc_rings_free(wdev, dma);
	wave600_dma_ring_free(wdev, &dma->mgmt_rx);
	wave600_dma_ring_free(wdev, &dma->mgmt_tx);
	wave600_dma_ring_free(wdev, &dma->rx);
	wave600_dma_ring_free(wdev, &dma->tx);
}
