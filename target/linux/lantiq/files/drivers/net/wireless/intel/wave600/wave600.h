/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Intel / MaxLinear Wave600 (WAV654) Driver Core Header
 */

#ifndef __WAVE600_H__
#define __WAVE600_H__

#include <linux/device.h>
#include <linux/pci.h>
#include <linux/io.h>
#include <linux/types.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/netdevice.h>
#include <net/cfg80211.h>
#include "wave600_ipc.h"
#include "wave600_dma.h"
#include "wave600_chi.h"
#include "wave600_cal.h"

#define DRV_NAME "wave600_wifi"

enum wave600_state {
	W600_STATE_IDLE = 0,
	W600_STATE_RUNNING,
	W600_STATE_FAULT,
	W600_STATE_RECOVERY,
};

#define WAVE600_MAX_STATIONS		32
#define WAVE600_MAX_VAPS_PER_RADIO	8

/* Per-SID MHI firmware counters (vendor hw_mmb.c _hw_mhi_stats_sta_list) */
enum wave600_sta_cntr_id {
	W600_STA_CNTR_TX_PACKETS = 0,	/* BAA: MPDU_TRANSMITTED (25) */
	W600_STA_CNTR_TX_BYTES,		/* BAA: MPDU_BYTE_TRANSMITTED (26) */
	W600_STA_CNTR_RX_PACKETS,	/* RX: RD_COUNT (0) */
	W600_STA_CNTR_RX_BYTES,		/* HOSTIF: RX_OUT_STA_NUM_OF_BYTES (16) */
	W600_STA_CNTR_TX_RETRIES,	/* PCT: PCT_STATISTICS_RETRY_COUNT (0) */
	W600_STA_CNTR_TX_FAILED,	/* PCT: PCT_STATISTICS_RETRY_EXHAUSTED_COUNT (2) */
	W600_STA_CNTR_RX_DROPPED,	/* RX: RX_COUNTERS_SW_UPDATE_DROP (9) */
	W600_STA_CNTR_MAX,
};

struct wave600_sta_cntr_off {
	bool valid;
	u16 start_offset;
	u16 stride;
	u16 dim1;
};

struct wave600_station {
	u8 mac[ETH_ALEN] __aligned(2);
	u16 sid;
	bool valid;
	u32 connect_time;
	unsigned long last_rx;
	u32 last_fw_tsf;
	u32 last_fw_rx_time;
	s8 signal;
	s8 signal_avg;
	bool is_authorized;

	/* Protocol and capability flags */
	bool is_he;
	bool is_vht;
	bool is_ht;
	bool is_wme;
	bool is_mfp;
	u8 nss;
	u8 bw;

	/* Per-station counters (host path fallback) */
	u64 rx_bytes;
	u64 tx_bytes;
	u32 rx_packets;
	u32 tx_packets;
	struct rtnl_link_stats64 netdev_stats_base;

	/* Firmware MHI per-SID counters (include DC_MODE_0 offloaded traffic) */
	bool fw_cntrs_valid;
	u32 fw_prev[W600_STA_CNTR_MAX];
	u64 fw_rx_bytes;
	u64 fw_tx_bytes;
	u64 fw_rx_packets;
	u64 fw_tx_packets;
	u32 fw_tx_retries;
	u32 fw_tx_failed;
	u32 fw_rx_dropped;

	/* Dynamic rate tracking */
	u32 tx_bitrate;		/* in 100 kbps units (e.g. 12010 = 1201.0 Mbps) */
	u32 rx_bitrate;		/* in 100 kbps units */
	u8 tx_mcs;
	u8 rx_mcs;
	u8 tx_nss;
	u8 rx_nss;
	u8 tx_bw;
	u8 rx_bw;
	u8 tx_flags;
	u8 rx_flags;
	u8 tx_gi;
	u8 rx_gi;
	u8 rx_dcm;
};

/*
 * FW statistics context. The vendor fetches the counter layout descriptor
 * table exactly once during card finalize (hw_mmb.c hw_mmb_card_fin step
 * HW_MHI_STATISTIC, right after HW_DEP_CFG) and keeps a host copy; at
 * runtime only the counter database (0x0460) is re-fetched. The driver
 * mirrors that split: the table is captured once at probe, the sysfs
 * dump re-reads only the counters.
 */
struct wave600_stats {
	bool table_valid;		/* TABLE fetched during init */
	u8 *table;			/* descriptor table copy (tab_size) */
	u32 tab_size;
	u32 db_size;
	void *db;			/* coherent counter database buffer */
	dma_addr_t db_dma;
	int gen_start;
	int baa_start;
	int hostif_start;
	int la_start;			/* LINK_ADAPTATION_STATS block (TX power) */

	/* Dynamic station telemetry */
	void *phy_db;			/* coherent wholePhyRxStatusDb_t buffer */
	dma_addr_t phy_db_dma;
	u32 phy_db_size;
	int la_bw_off;
	int la_mode_off;
	int la_mcs_off;
	int la_nss_off;
	int la_scp_off;
	struct wave600_sta_cntr_off sta_cntrs[W600_STA_CNTR_MAX];
	atomic_t telemetry_busy;
	unsigned long last_telemetry_jiffies;
};

struct wave600_efuse_afe {
	u8 ibiastrim;
	u8 vreftrim;
	u8 trim_indicator;
	u8 ldo_central_pll1v8;
	u8 ldo_central_pllref;
	u8 ldo_central_pllpost;
	u8 iptattrim;
	u8 ldo_central_clkd;
	u8 ldo_central_clkin;
	u8 raw[20];
	bool valid;
};

struct wave600_vap {
	struct wave600_radio *radio;
	u8 vap_id;		/* Local VAP index on this radio (0..7) */
	bool precreated;	/* True for initial probe-created wlan0/wlan1 */

	struct net_device *ndev;
	struct wireless_dev *wdev_net;
	bool vap_added;
	bool removing;
	bool ap_started;
	bool is_secure;
	bool use_4addr;
	s8 sta_signal;
	u64 mgmt_tx_cookie;

	/* Per-VAP station tracking */
	struct wave600_station stations[WAVE600_MAX_STATIONS];
	u16 num_stations;

	/* Persistent AP beacon template buffer (DMA-mapped for ARC MAC beaconing).
	 * Double-buffered via prev_beacon_* until BEACON_TEMPLATE_WAS_SET_IND (0x333E). */
	spinlock_t beacon_lock;
	void *beacon_buf;
	dma_addr_t beacon_dma;
	size_t beacon_len;
	void *prev_beacon_buf;
	dma_addr_t prev_beacon_dma;
	size_t prev_beacon_len;

	/* AP parameters preserved across recovery */
	u16 beacon_interval;
	u16 dtim_period;
	u8 he_bss_color;
	bool has_he_bss_color;
	struct wave600_umi_beacon_set beacon_set_params;

	/* Group keys preserved across recovery (indices 0..3) */
	struct {
		bool valid;
		struct wave600_umi_set_key req;
	} group_keys[4];
	bool has_default_group_key;
	u8 default_group_key_idx;

	/* Client (STATION / VSTA) SME state */
	bool auth_sid_valid;
	u16 auth_sid;
	u8 auth_sid_bssid[ETH_ALEN];
	bool auth_pending;
	bool sta_bss_ready;
	bool sta_use_mfp;
	bool sta_ht_enabled;
	bool sta_vht_enabled;
	bool sta_he_enabled;
	struct cfg80211_bss *assoc_bss;
	struct wiphy_delayed_work auth_timeout_work;
	struct wiphy_delayed_work assoc_timeout_work;
	struct wiphy_work mlme_rx_work;
	struct sk_buff_head mlme_rx_queue;
};

struct wave600_vif_priv {
	struct wireless_dev wdev;
	struct wave600_vap *vap;
};

struct wave600_radio {
	struct wave600_dev *wdev;
	u8 radio_idx;		/* 0 = 2.4 GHz, 1 = 5 GHz */
	u8 ep;			/* 1 for Radio 0, 0 for Radio 1 */
	u8 antenna_mask;	/* 0x05 for Radio 0, 0x0A for Radio 1 */
	struct grx500_dcdp_port *dcdp_port;	/* per-radio DirectConnect port (ep 8/9) */

	struct wiphy *wiphy;
	struct mutex vap_lock;
	struct wave600_vap *vaps[WAVE600_MAX_VAPS_PER_RADIO];

	bool radio_enabled;
	bool preactivated;
	bool master_dummy_added;
	struct cfg80211_chan_def chandef;
	u16 ap_channel;
	u8 ap_width;
	u32 ap_freq;
	u8 ap_low_chan;
	u8 ap_primary_idx;
	u8 last_switch_type;
	int tx_power_dbm;
	s8 sta_signal;

	/* DFS / CAC tracking */
	bool cac_in_progress;
	struct cfg80211_chan_def cac_chandef;
	struct wave600_vap *cac_vap;
	u32 cac_time_ms;
	struct delayed_work cac_work;

	/* Active/passive scan tracking */
	struct cfg80211_scan_request *scan_req;
	struct wave600_vap *scan_vap;
	struct delayed_work scan_work;
	struct mutex scan_lock;
	u32 scan_chan_idx;
	bool scan_in_progress;
	bool scan_aborted;
	u32 scan_freq;
};

struct grx500_dcdp_port;

struct wave600_dev {
	struct pci_dev *pdev;
	struct device *dev;
	void __iomem *bar0;
	phys_addr_t bar0_phys;
	resource_size_t bar0_len;
	struct grx500_dcdp_port *dcdp_port;

	/* Device state and recovery */
	enum wave600_state state;
	struct work_struct recovery_work;
	atomic_t in_recovery;

	u32 chip_id;
	u32 chip_rev;
	u8 radio_idx;
	bool aux;			/* parked dual-PCI AUX data endpoint */
	char fw_version[128];

	/*
	 * Snapshot of the SHRAM CHI vector area, taken once right after the
	 * boot magic check (vendor hw_mmb.c keeps the same host copy). The
	 * ProgModel download staging area reuses SHRAM offset 0x14 onwards,
	 * so a later re-read of the area returns staging data, not CHI.
	 */
	struct wave600_chi_area chi;

	struct wave600_ipc ipc;
	struct wave600_dma dma;

	/* DBDC Radios: [0] = 2.4 GHz (wlan0), [1] = 5 GHz (wlan1) */
	struct wave600_radio radios[2];

	/* Calibration cache DMA memory */
	void *cal_buf;
	dma_addr_t cal_dma_addr;
	size_t cal_buf_size;

	/* Factory calibration (cal_wlan0.bin) and Platform Specific Data */
	struct wave600_cal cal;
	struct wave600_psdb psdb;
	struct wave600_efuse_afe afe;

	/* FW statistics (vendor HW_MHI_STATISTIC init step) */
	struct wave600_stats stats;

	/* Regulatory domain configured from userspace via cfg80211 */
	char country[3];
	u8 regd_code;
	u8 reg_domain_region;

	/* Delayed second FW state snapshot (diagnostic, 10 s after probe) */
	struct delayed_work diag_work;

	/* Dynamic station telemetry work (1 s period while stations connected) */
	struct delayed_work telemetry_work;
};

int wave600_set_country(struct wave600_dev *wdev, const char *alpha2);
int wave600_send_reg_domain_config(struct wave600_dev *wdev, u8 region);

static inline struct wave600_radio *wave600_wiphy_to_radio(struct wiphy *wiphy)
{
	return *(struct wave600_radio **)wiphy_priv(wiphy);
}

static inline struct wave600_vap *wave600_ndev_to_vap(struct net_device *ndev)
{
	struct wave600_vif_priv *priv;

	if (!ndev || !ndev->ieee80211_ptr)
		return NULL;
	priv = netdev_priv(ndev);
	return priv ? priv->vap : NULL;
}

static inline struct wave600_vap *wave600_wdev_to_vap(struct wireless_dev *wdev_net)
{
	if (!wdev_net || !wdev_net->netdev)
		return NULL;
	return wave600_ndev_to_vap(wdev_net->netdev);
}

static inline struct wave600_radio *wave600_ndev_to_radio(struct net_device *ndev)
{
	if (!ndev || !ndev->ieee80211_ptr || !ndev->ieee80211_ptr->wiphy)
		return NULL;
	return wave600_wiphy_to_radio(ndev->ieee80211_ptr->wiphy);
}

static inline struct wave600_vap *wave600_radio_vap_by_id(struct wave600_radio *radio,
							  u8 vap_id)
{
	if (!radio || vap_id >= WAVE600_MAX_VAPS_PER_RADIO)
		return NULL;
	return radio->vaps[vap_id];
}

static inline bool wave600_vap_is_sta(const struct wave600_vap *vap)
{
	return vap && vap->wdev_net &&
	       vap->wdev_net->iftype == NL80211_IFTYPE_STATION;
}

static inline bool wave600_vap_sta_active(const struct wave600_vap *vap)
{
	return wave600_vap_is_sta(vap) && vap->vap_added &&
	       vap->radio && vap->radio->radio_enabled;
}

static inline struct wave600_vap *wave600_radio_first_active_vap(struct wave600_radio *radio)
{
	int i;

	if (!radio)
		return NULL;
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i] &&
		    (radio->vaps[i]->ap_started || wave600_vap_sta_active(radio->vaps[i])))
			return radio->vaps[i];
	}
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i])
			return radio->vaps[i];
	}
	return NULL;
}

static inline bool wave600_radio_any_ap_started(struct wave600_radio *radio)
{
	int i;

	if (!radio)
		return false;
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i] && radio->vaps[i]->ap_started)
			return true;
	}
	return false;
}

static inline bool wave600_radio_any_sta_vap(struct wave600_radio *radio)
{
	int i;

	if (!radio)
		return false;
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i] && wave600_vap_is_sta(radio->vaps[i]))
			return true;
	}
	return false;
}

static inline bool wave600_radio_any_sta_connected(struct wave600_radio *radio)
{
	int i;

	if (!radio)
		return false;
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i] && wave600_vap_is_sta(radio->vaps[i]) &&
		    radio->vaps[i]->num_stations > 0)
			return true;
	}
	return false;
}

static inline bool wave600_radio_any_active_vap(struct wave600_radio *radio)
{
	int i;

	if (!radio)
		return false;
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i] &&
		    (radio->vaps[i]->ap_started || wave600_vap_sta_active(radio->vaps[i])))
			return true;
	}
	return false;
}

static inline bool wave600_radio_any_vap_added(struct wave600_radio *radio)
{
	int i;

	if (!radio)
		return false;
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i] && radio->vaps[i]->vap_added)
			return true;
	}
	return false;
}

static inline u32 wave600_radio_total_stations(struct wave600_radio *radio)
{
	u32 total = 0;
	int i;

	if (!radio)
		return 0;
	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		if (radio->vaps[i])
			total += radio->vaps[i]->num_stations;
	}
	return total;
}

int wave600_vap_find_sid(struct wave600_vap *vap, const u8 *mac);
int wave600_vap_find_tx_sid(struct wave600_vap *vap, const u8 *dest);
struct wave600_station *wave600_find_tx_sta(struct wave600_vap *vap, const u8 *dest);
int wave600_cal_init(struct wave600_dev *wdev);
void wave600_cal_cleanup(struct wave600_dev *wdev);
int wave600_cfg80211_init(struct wave600_dev *wdev);
void wave600_cfg80211_cleanup(struct wave600_dev *wdev);
int wave600_cfg80211_restore_radio(struct wave600_radio *radio);
bool wave600_cfg80211_abort_scan(struct wave600_radio *radio);
void wave600_vap_free_prev_beacon(struct wave600_vap *vap);
void wave600_vap_free_beacons(struct wave600_vap *vap);
void wave600_diag_handlers_probe(struct wave600_dev *wdev);
int wave600_stats_init(struct wave600_dev *wdev);
void wave600_stats_cleanup(struct wave600_dev *wdev);
void wave600_stats_update_telemetry(struct wave600_dev *wdev);
int wave600_stats_sysfs_create(struct wave600_dev *wdev);
void wave600_stats_sysfs_remove(struct wave600_dev *wdev);

/*
 * Register MMIO accessors - use raw accessors to match vendor driver
 * (mtlk_readl/mtlk_writel) on MIPS Big-Endian PCIe BAR0.
 * In the vendor driver (mmb_ops.h), mtlk_raw_writel(CPU_TO_LE32(x)) and
 * LE32_TO_CPU(mtlk_raw_readl()) also cancel out to plain 32-bit register
 * reads/writes (__raw_readl / __raw_writel).
 */
static inline u32 wave600_read32(struct wave600_dev *wdev, u32 reg)
{
	return __raw_readl(wdev->bar0 + reg);
}

static inline void wave600_write32(struct wave600_dev *wdev, u32 reg, u32 val)
{
	__raw_writel(val, wdev->bar0 + reg);
}

/*
 * PAS (BAR0 Shared RAM / IRAM) byte-stream copy helpers, matching vendor
 * _mtlk_mmb_memcpy_toio / _mtlk_mmb_memcpy_fromio (hw_mmb.c:1319-1425) and
 * mtlk_raw_writel / mtlk_raw_readl (mmb_ops.h:100-110).
 *
 * On Big-Endian MIPS with GRX500 PCIe outbound_swap=0, __raw_writel /
 * __raw_readl preserve 32-bit numeric values (bits[31:0]), which reverses
 * the byte sequence of a byte buffer every 4 bytes if copied via Linux
 * memcpy_toio / memcpy_fromio. Applying cpu_to_le32 / le32_to_cpu on each
 * 32-bit word ensures byte N in host RAM maps to byte N in ARC memory.
 */
static inline void wave600_pas_put(void __iomem *dst, const void *src, size_t count)
{
	const u8 *s = src;
	size_t aligned = count & ~3ULL;
	size_t i;

	for (i = 0; i < aligned; i += 4) {
		u32 w;

		memcpy(&w, s + i, 4);
		__raw_writel(cpu_to_le32(w), dst + i);
	}
	if (count & 3) {
		u32 trail = 0;

		memcpy(&trail, s + aligned, count & 3);
		__raw_writel(cpu_to_le32(trail), dst + aligned);
	}
}

static inline void wave600_pas_get(void *dst, const void __iomem *src, size_t count)
{
	u8 *d = dst;
	size_t aligned = count & ~3ULL;
	size_t i;

	for (i = 0; i < aligned; i += 4) {
		u32 w = le32_to_cpu(__raw_readl(src + i));

		memcpy(d + i, &w, 4);
	}
	if (count & 3) {
		u32 trail = le32_to_cpu(__raw_readl(src + aligned));

		memcpy(d + aligned, &trail, count & 3);
	}
}

/*
 * Low-level hardware control operations (wave600_hw.c)
 */
int wave600_hw_init(struct wave600_dev *wdev);
int wave600_hw_read_efuse(struct wave600_dev *wdev);
void wave600_hw_reset(struct wave600_dev *wdev);
void wave600_hw_put_cpus_to_reset(struct wave600_dev *wdev);
void wave600_hw_release_cpus(struct wave600_dev *wdev);
void wave600_hw_power_on_cpus(struct wave600_dev *wdev);
void wave600_secure_unlock_upper(struct wave600_dev *wdev);
void wave600_secure_unlock_lower(struct wave600_dev *wdev, int lm_idx);
int wave600_hw_init_pll(struct wave600_dev *wdev);
int wave600_hw_send_dep_cfg(struct wave600_dev *wdev);
int wave600_fcsi_write(struct wave600_dev *wdev, u8 addr, u16 data);
void wave600_hw_set_cpu_clock(struct wave600_dev *wdev, u32 clk_sel);
struct wave600_station *wave600_find_sta(struct wave600_vap *vap, const u8 *mac);

#endif /* __WAVE600_H__ */
