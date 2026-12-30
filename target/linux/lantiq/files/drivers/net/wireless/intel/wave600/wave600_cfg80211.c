// SPDX-License-Identifier: GPL-2.0
/*
 * Intel / MaxLinear Wave600 (WAV654) cfg80211 interface
 *
 * Dual-Band Concurrent (DBDC) AP implementation (Variant B):
 *  - Radio 0: 2.4 GHz band (b/g/n HT20), phy0, wlan0 (MAC 02:50:43:00:00:01), ep=1, vap_id=0
 *  - Radio 1: 5 GHz band (a/n/ac HT20/40/80/160), phy1, wlan1 (MAC 02:50:43:00:00:02), ep=0, vap_id=0
 *  - start_ap implementing the vendor sequence (core.c/beacon_manager.c):
 *      VAP_DB ADD (0x041E) -> MIB_IEEE_ADDRESS (0x0040) ->
 *      MIB_PRE_ACTIVATE (0x0109) -> MIB_SPECTRUM_MODE (0x1202) ->
 *      MBSS_PRE_ACTIVATE (0x0452) -> ADD_VAP (0x041F) ->
 *      ENABLE_RADIO (0x045C) -> SET_CHAN (0x0412) ->
 *      SET_TPC_ANT_PARAMS (0x044E) -> SET_TPC_CONFIG (0x044F) ->
 *      SET_ANTENNAS (0x0418) -> SET_BEACON_TEMPLATE (0x043D) ->
 *      SET_BSS (0x0421) -> SET_WMM_PARAMETERS (0x040A),
 *  - stop_ap via STOP_VAP_TRAFFIC + REMOVE_VAP.
 *  - add_station via REQUEST_SID (0x0442) + STA_ADD (0x043B).
 *  - del_station via STOP_TRAFFIC (0x0444) + STA_REMOVE (0x043C) + REMOVE_SID (0x0443).
 */

#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/pci.h>
#include <net/cfg80211.h>
#include "wave600.h"
#include "wave600_regs.h"
#include "wave600_ipc.h"
#include "wave600_dma.h"
#include "wave600_cal.h"
#include "wave600_umi.h"
#include "wave600_sta.h"
#include "wave600_cfg80211.h"

/* ------------------------------------------------------------------ */
/* cfg80211 operations                                                 */
/* ------------------------------------------------------------------ */

static void wave600_reg_notifier(struct wiphy *wiphy, struct regulatory_request *request)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	char alpha2[3];

	alpha2[0] = request->alpha2[0];
	alpha2[1] = request->alpha2[1];
	alpha2[2] = '\0';

	dev_info(wdev->dev, "Radio %u reg_notifier: userspace requested country '%s' (initiator=%d)\n",
		 radio->radio_idx, alpha2, request->initiator);

	wave600_set_country(wdev, alpha2);
}
















/* ------------------------------------------------------------------ */
/* cfg80211 operations                                                 */
/* ------------------------------------------------------------------ */



static void wave600_stop_vap_ap(struct wave600_vap *vap);
static void wave600_cfg80211_stop_sta_locked(struct wave600_vap *vap);
static void wave600_mlme_rx_work(struct wiphy *wiphy, struct wiphy_work *work);
static void wave600_auth_timeout_work(struct wiphy *wiphy, struct wiphy_work *work);
static void wave600_assoc_timeout_work(struct wiphy *wiphy, struct wiphy_work *work);

static int wave600_ensure_vap_ready_locked(struct wave600_vap *vap, bool is_5g,
					   u8 width, u8 primary_idx)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	bool is_sta = wave600_vap_is_sta(vap);
	int ret;

	if (is_sta) {
		if (!(radio->vaps[0] && radio->vaps[0]->vap_added) &&
		    !radio->master_dummy_added) {
			ret = wave600_send_add_master_dummy_vap(radio, is_5g);
			if (ret) {
				dev_err(wdev->dev, "Radio %u silent master VAP 0 add failed: %d\n",
					radio->radio_idx, ret);
				return ret;
			}
		}

		if (!vap->vap_added) {
			ret = wave600_send_vap_db_add(vap);
			if (ret)
				return ret;
			/* Program VSTA VAP MAC address in hardware RX filter before ADD_VAP. */
			ret = wave600_send_mib_ieee_addr(vap);
			if (ret)
				return ret;
			wave600_diag_mib_readback(vap, W600_MIB_IEEE_ADDRESS,
						  vap->ndev->dev_addr, ETH_ALEN,
						  "VSTA IEEE_ADDRESS after SET");
			ret = wave600_send_add_vap(vap, is_5g, W600_VAP_MODE_VSTA);
			if (ret)
				return ret;
			vap->vap_added = true;
		}
	} else {
		if (vap->vap_id == 0 && radio->master_dummy_added) {
			ret = wave600_send_remove_master_dummy_vap(radio);
			if (ret)
				return ret;
		}

		if (!vap->vap_added) {
			ret = wave600_send_vap_db_add(vap);
			if (ret)
				return ret;

			if (vap->vap_id == 0) {
				ret = wave600_send_mib_ieee_addr(vap);
				if (ret)
					return ret;

				wave600_diag_mib_readback(vap, W600_MIB_IEEE_ADDRESS,
							  vap->ndev->dev_addr, ETH_ALEN,
							  "IEEE_ADDRESS after SET");
			}

			if (!radio->preactivated) {
				ret = wave600_send_mib_pre_activate(radio, is_5g,
								    width, primary_idx);
				if (ret)
					return ret;
				ret = wave600_send_mib_spectrum_mode(radio, width);
				if (ret)
					return ret;
				ret = wave600_send_pre_activate(radio);
				if (ret)
					return ret;
				radio->preactivated = true;
			}

			ret = wave600_send_add_vap(vap, is_5g, W600_VAP_MODE_AP);
			if (ret)
				return ret;
			vap->vap_added = true;
		}
	}

	if (!radio->radio_enabled) {
		ret = wave600_send_enable_radio(radio, 1);
		if (ret)
			return ret;
		radio->radio_enabled = true;

		wave600_send_he_mu_operation(radio, 1);
		wave600_send_bf_mode(radio, WAVE600_BF_MODE_NON_BF);
		wave600_send_txop_mode(radio, WAVE600_GEN6_ALL_STA_SID,
				       WAVE600_TXOP_MODE_INVALID);
	}

	return 0;
}

static int wave600_cfg80211_start_ap(struct wiphy *wiphy, struct net_device *ndev,
				     struct cfg80211_ap_settings *settings)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	bool is_5g;
	bool any_ap_started;
	bool need_chan_setup;
	u8 chan, width, low_chan, primary_idx = 0;
	int ret;

	if (!vap)
		return -ENODEV;

	if (wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery))
		return -EBUSY;

	if (settings->ssid_len == 0 || settings->ssid_len > W600_SSID_MAX_LEN)
		return -EINVAL;

	ret = wave600_chandef_to_params(radio, &settings->chandef,
					&chan, &width, &low_chan, &primary_idx);
	if (ret)
		return ret;

	mutex_lock(&radio->vap_lock);

	is_5g = (radio->radio_idx == 1);
	any_ap_started = wave600_radio_any_ap_started(radio) ||
			 wave600_radio_any_sta_connected(radio);
	if (any_ap_started && radio->ap_channel &&
	    (radio->ap_channel != chan || radio->ap_width != width ||
	     radio->ap_primary_idx != primary_idx)) {
		dev_warn(wdev->dev,
			 "Radio %u VAP %u start_ap: channel mismatch (req ch %u width %u != active ch %u width %u)\n",
			 radio->radio_idx, vap->vap_id, chan, width,
			 radio->ap_channel, radio->ap_width);
		ret = -EBUSY;
		goto out_unlock;
	}

	need_chan_setup = (!any_ap_started ||
			   radio->last_switch_type != W600_SWITCH_TYPE_NORMAL ||
			   radio->ap_channel != chan ||
			   radio->ap_width != width ||
			   radio->ap_primary_idx != primary_idx);

	if (need_chan_setup) {
		radio->ap_channel = chan;
		radio->ap_width = width;
		radio->ap_freq = settings->chandef.chan->center_freq;
		radio->ap_low_chan = low_chan;
		radio->ap_primary_idx = primary_idx;
		radio->chandef = settings->chandef;
	}
	vap->beacon_interval = (settings && settings->beacon_interval) ? settings->beacon_interval : 100;
	vap->dtim_period = (settings && settings->dtim_period) ? settings->dtim_period : 2;
	if (settings && settings->he_oper) {
		u32 oper_params = le32_to_cpu(settings->he_oper->he_oper_params);

		vap->he_bss_color = (u8)((oper_params & IEEE80211_HE_OPERATION_BSS_COLOR_MASK) >>
					 IEEE80211_HE_OPERATION_BSS_COLOR_OFFSET);
		vap->has_he_bss_color = true;
	} else {
		vap->has_he_bss_color = false;
	}

	dev_info(wdev->dev, "Radio %u VAP %u (%s) start_ap: SSID '%.*s' band %s channel %d (low %u, idx %u) width %d\n",
		 radio->radio_idx, vap->vap_id, ndev->name,
		 (int)settings->ssid_len, settings->ssid,
		 is_5g ? "5GHz" : "2.4GHz", chan, low_chan, primary_idx, width);

	/*
	 * Vendor AP bring-up sequence:
	 *  1. VAP_DB_ADD(vap) -> MIB_IEEE_ADDRESS(vap)
	 *  2. Radio-level pre-activation (once per radio):
	 *     MIB_PRE_ACTIVATE -> MIB_SPECTRUM_MODE -> MBSS_PRE_ACTIVATE
	 *  3. ADD_VAP(vap)
	 *  4. Radio-level ENABLE_RADIO(1) -> HE_MU/BF/TXOP -> TPC -> SET_CHAN
	 *  5. Per-VAP SET_BEACON_TEMPLATE -> SET_BSS -> SET_WMM_PARAMETERS -> TS_VAP_CONFIGURE
	 */
	ret = wave600_ensure_vap_ready_locked(vap, is_5g, width, primary_idx);
	if (ret) {
		dev_err(wdev->dev, "Radio %u VAP %u start_ap: VAP/radio init failed: %d\n",
			radio->radio_idx, vap->vap_id, ret);
		goto out_unlock;
	}

	if (need_chan_setup) {
		wave600_send_tpc_config(radio, chan, is_5g);
		wave600_send_tpc_ant_params(radio, chan, is_5g);

		ret = wave600_send_set_chan(radio, low_chan, width, primary_idx,
					    W600_SWITCH_TYPE_NORMAL, 0);
		if (ret) {
			dev_err(wdev->dev, "Radio %u start_ap: SET_CHAN failed: %d\n",
				radio->radio_idx, ret);
			goto out_unlock;
		}
		radio->last_switch_type = W600_SWITCH_TYPE_NORMAL;
	}

	ret = wave600_send_beacon(vap, &settings->beacon);
	if (ret) {
		dev_err(wdev->dev, "Radio %u VAP %u start_ap: SET_BEACON_TEMPLATE failed: %d\n",
			radio->radio_idx, vap->vap_id, ret);
		goto out_unlock;
	}

	ret = wave600_send_set_bss(vap, settings, is_5g);
	if (ret) {
		dev_err(wdev->dev, "Radio %u VAP %u start_ap: SET_BSS failed: %d\n",
			radio->radio_idx, vap->vap_id, ret);
		goto out_unlock;
	}

	ret = wave600_send_set_wmm_params(vap);
	if (ret) {
		dev_err(wdev->dev, "Radio %u VAP %u start_ap: SET_WMM_PARAMS failed: %d\n",
			radio->radio_idx, vap->vap_id, ret);
		goto out_unlock;
	}

	ret = wave600_send_ts_vap_configure(vap, 1, 1, 64);
	if (ret)
		dev_warn(wdev->dev, "Radio %u VAP %u start_ap: TS_VAP_CONFIGURE failed: %d\n",
			 radio->radio_idx, vap->vap_id, ret);

	vap->ap_started = true;
	netif_carrier_on(ndev);
	netif_tx_wake_all_queues(ndev);
	dev_info(wdev->dev, "Radio %u VAP %u AP started on %s (%s, channel %u)\n",
		 radio->radio_idx, vap->vap_id, ndev->name,
		 is_5g ? "5GHz" : "2.4GHz", chan);
	ret = 0;

out_unlock:
	mutex_unlock(&radio->vap_lock);
	return ret;
}

static int wave600_set_default_key_idx(struct wave600_vap *vap,
				       u16 key_type, u8 key_index);

static int wave600_cfg80211_restore_vap(struct wave600_vap *vap)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	struct cfg80211_ap_settings settings;
	struct wave600_umi_beacon_set cfm;
	bool is_5g = (radio->radio_idx == 1);
	int ret;

	dev_info(wdev->dev, "Radio %u VAP %u restoring AP on %s (ch %u, width %u, low %u, idx %u)...\n",
		 radio->radio_idx, vap->vap_id,
		 vap->ndev ? vap->ndev->name : "wlan",
		 radio->ap_channel, radio->ap_width,
		 radio->ap_low_chan, radio->ap_primary_idx);

	ret = wave600_send_vap_db_add(vap);
	if (ret)
		return ret;

	if (vap->vap_id == 0) {
		ret = wave600_send_mib_ieee_addr(vap);
		if (ret)
			return ret;
	}

	if (!radio->preactivated) {
		ret = wave600_send_mib_pre_activate(radio, is_5g, radio->ap_width,
						    radio->ap_primary_idx);
		if (ret)
			return ret;

		ret = wave600_send_mib_spectrum_mode(radio, radio->ap_width);
		if (ret)
			return ret;

		ret = wave600_send_pre_activate(radio);
		if (ret)
			return ret;
		radio->preactivated = true;
	}

	ret = wave600_send_add_vap(vap, is_5g, W600_VAP_MODE_AP);
	if (ret)
		return ret;
	vap->vap_added = true;

	if (!radio->radio_enabled) {
		ret = wave600_send_enable_radio(radio, 1);
		if (ret)
			return ret;
		radio->radio_enabled = true;

		wave600_send_he_mu_operation(radio, 1);
		wave600_send_bf_mode(radio, WAVE600_BF_MODE_NON_BF);
		wave600_send_txop_mode(radio, WAVE600_GEN6_ALL_STA_SID,
				       WAVE600_TXOP_MODE_INVALID);

		wave600_send_tpc_config(radio, (u8)radio->ap_channel, is_5g);
		wave600_send_tpc_ant_params(radio, (u8)radio->ap_channel, is_5g);

		ret = wave600_send_set_chan(radio, radio->ap_low_chan, radio->ap_width,
					    radio->ap_primary_idx, W600_SWITCH_TYPE_NORMAL, 0);
		if (ret)
			return ret;
		radio->last_switch_type = W600_SWITCH_TYPE_NORMAL;
	}

	if (vap->beacon_dma && vap->beacon_set_params.part1_len) {
		if (vap->beacon_buf && vap->beacon_len)
			dma_sync_single_for_device(wdev->dev, vap->beacon_dma,
						   vap->beacon_len, DMA_TO_DEVICE);
		ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
					    WAVE600_UM_MAN_SET_BEACON_TEMPLATE_REQ,
					    WAVE600_MC_MAN_SET_BEACON_TEMPLATE_CFM,
					    &vap->beacon_set_params, sizeof(vap->beacon_set_params),
					    &cfm, sizeof(cfm), 5000,
					    vap->vap_id);
		if (ret)
			dev_warn(wdev->dev, "Radio %u VAP %u restore SET_BEACON_TEMPLATE failed: %d\n",
				 radio->radio_idx, vap->vap_id, ret);
	}

	memset(&settings, 0, sizeof(settings));
	settings.beacon_interval = vap->beacon_interval;
	settings.dtim_period = vap->dtim_period;
	ret = wave600_send_set_bss(vap, &settings, is_5g);
	if (ret)
		return ret;

	ret = wave600_send_set_wmm_params(vap);
	if (ret)
		return ret;

	wave600_send_ts_vap_configure(vap, 1, 1, 64);

	/* Restore AP group keys (GTK) and default key index after AP setup */
	{
		int k;

		for (k = 0; k < WAVE600_MAX_HW_KEY_INDEX; k++) {
			struct wave600_umi_set_key kcfm;

			if (!vap->group_keys[k].valid)
				continue;

			memset(&kcfm, 0, sizeof(kcfm));
			ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
						    WAVE600_UM_MAN_SET_KEY_REQ,
						    WAVE600_MC_MAN_SET_KEY_CFM,
						    &vap->group_keys[k].req,
						    sizeof(vap->group_keys[k].req),
						    &kcfm, sizeof(kcfm), 2000,
						    vap->vap_id);
			if (ret || kcfm.status)
				dev_warn(wdev->dev,
					 "Radio %u VAP %u restore SET_KEY idx=%d failed: ret=%d status=%u\n",
					 radio->radio_idx, vap->vap_id, k, ret,
					 le16_to_cpu(kcfm.status));
		}

		if (vap->has_default_group_key)
			wave600_set_default_key_idx(vap, WAVE600_UMI_RSN_GROUP_KEY,
						    vap->default_group_key_idx);
	}

	return 0;
}

int wave600_cfg80211_restore_radio(struct wave600_radio *radio)
{
	int i, ret = 0;

	if (!radio)
		return 0;

	mutex_lock(&radio->vap_lock);
	radio->preactivated = false;
	radio->radio_enabled = false;
	radio->master_dummy_added = false;
	radio->last_switch_type = 0;

	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		struct wave600_vap *vap = radio->vaps[i];

		if (!vap)
			continue;

		if (wave600_vap_is_sta(vap)) {
			u8 bssid[ETH_ALEN] = {};
			bool had_peer = false;
			int s;

			for (s = 0; s < WAVE600_MAX_STATIONS; s++) {
				if (vap->stations[s].valid) {
					ether_addr_copy(bssid, vap->stations[s].mac);
					had_peer = true;
					break;
				}
			}
			vap->vap_added = false;
			vap->sta_bss_ready = false;
			vap->auth_sid_valid = false;
			vap->auth_pending = false;
			vap->is_secure = false;
			memset(vap->stations, 0, sizeof(vap->stations));
			vap->num_stations = 0;
			if (vap->ndev)
				netif_carrier_off(vap->ndev);
			if (had_peer && vap->ndev) {
				struct ieee80211_mgmt deauth;

				memset(&deauth, 0, sizeof(deauth));
				deauth.frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT |
								   IEEE80211_STYPE_DEAUTH);
				ether_addr_copy(deauth.da, vap->ndev->dev_addr);
				ether_addr_copy(deauth.sa, bssid);
				ether_addr_copy(deauth.bssid, bssid);
				deauth.u.deauth.reason_code = cpu_to_le16(WLAN_REASON_UNSPECIFIED);
				wave600_cfg80211_queue_mlme(vap, (const u8 *)&deauth,
							    offsetof(struct ieee80211_mgmt, u.deauth) +
							    sizeof(deauth.u.deauth));
			}
			continue;
		}

		if (!vap->ap_started)
			continue;

		ret = wave600_cfg80211_restore_vap(vap);
		if (ret) {
			dev_err(radio->wdev->dev,
				"Radio %u VAP %u restore failed: %d\n",
				radio->radio_idx, vap->vap_id, ret);
			break;
		}
	}

	mutex_unlock(&radio->vap_lock);
	return ret;
}

static void wave600_stop_vap_ap(struct wave600_vap *vap)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	struct net_device *ndev = vap->ndev;
	struct {
		u16 status;
		u8 vap_id;
		u8 reserved;
	} __packed p;
	int ret;

	if (radio->scan_vap == vap)
		wave600_cfg80211_abort_scan(radio);

	if (radio->cac_in_progress && radio->cac_vap == vap) {
		cancel_delayed_work_sync(&radio->cac_work);
		radio->cac_in_progress = false;
		radio->cac_vap = NULL;
		if (ndev)
			cfg80211_cac_event(ndev, &radio->cac_chandef,
					   NL80211_RADAR_CAC_ABORTED, GFP_KERNEL, 0);
	}

	if (!vap->ap_started && !vap->vap_added)
		return;

	if (ndev) {
		netif_tx_stop_all_queues(ndev);
		netif_carrier_off(ndev);
	}

	if (wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery)) {
		vap->vap_added = false;
		vap->ap_started = false;
		vap->is_secure = false;
		memset(vap->stations, 0, sizeof(vap->stations));
		vap->num_stations = 0;
		if (!wave600_radio_any_ap_started(radio) && !wave600_radio_any_vap_added(radio)) {
			radio->radio_enabled = false;
			radio->preactivated = false;
		}
		return;
	}

	/* Ensure all stations are removed from FW before stopping/removing the VAP */
	wave600_vap_flush_stations(vap);

	memset(&p, 0, sizeof(p));
	p.vap_id = vap->vap_id;

	if (vap->ap_started) {
		ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
					    WAVE600_UM_MAN_STOP_VAP_TRAFFIC_REQ,
					    WAVE600_MC_MAN_STOP_VAP_TRAFFIC_CFM,
					    &p, sizeof(p), NULL, 0, 5000,
					    vap->vap_id);
		if (ret)
			dev_err(wdev->dev, "Radio %u VAP %u stop_ap: STOP_VAP_TRAFFIC failed: %d\n",
				radio->radio_idx, vap->vap_id, ret);
	}

	ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
				    WAVE600_UM_MAN_REMOVE_VAP_REQ,
				    WAVE600_MC_MAN_REMOVE_VAP_CFM,
				    &p, sizeof(p), NULL, 0, 5000,
				    vap->vap_id);
	if (ret)
		dev_err(wdev->dev, "Radio %u VAP %u stop_ap: REMOVE_VAP failed: %d\n",
			radio->radio_idx, vap->vap_id, ret);

	ret = wave600_send_vap_db_del(vap);
	if (ret)
		dev_warn(wdev->dev, "Radio %u VAP %u stop_ap: VAP_DB DEL failed: %d\n",
			 radio->radio_idx, vap->vap_id, ret);
	vap->vap_added = false;

	wave600_vap_free_beacons(vap);

	vap->ap_started = false;
	vap->is_secure = false;
	memset(vap->group_keys, 0, sizeof(vap->group_keys));
	vap->has_default_group_key = false;
	vap->default_group_key_idx = 0;
	memset(vap->stations, 0, sizeof(vap->stations));
	vap->num_stations = 0;

	if (!wave600_radio_any_active_vap(radio) &&
	    !wave600_radio_any_vap_added(radio) &&
	    !radio->cac_in_progress) {
		if (radio->radio_enabled && !radio->master_dummy_added) {
			ret = wave600_send_enable_radio(radio, 0);
			if (ret)
				dev_warn(wdev->dev, "Radio %u stop_ap: DISABLE_RADIO failed: %d\n",
					 radio->radio_idx, ret);
			radio->radio_enabled = false;
		}
		radio->last_switch_type = 0;
		memset(&radio->chandef, 0, sizeof(radio->chandef));
		radio->ap_channel = 0;
		radio->ap_width = 0;
		radio->ap_freq = 0;
	} else if (vap->vap_id == 0 && wave600_radio_any_vap_added(radio) &&
		   !radio->master_dummy_added) {
		wave600_send_add_master_dummy_vap(radio, radio->radio_idx == 1);
	}
}

static int wave600_cfg80211_stop_ap(struct wiphy *wiphy, struct net_device *ndev,
				    unsigned int link_id)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio;

	if (!vap)
		return -ENODEV;

	radio = vap->radio;
	mutex_lock(&radio->vap_lock);
	wave600_stop_vap_ap(vap);
	mutex_unlock(&radio->vap_lock);
	return 0;
}

static int wave600_cfg80211_change_beacon(struct wiphy *wiphy, struct net_device *ndev,
					  struct cfg80211_ap_update *params)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);

	if (!vap)
		return -ENODEV;

	if (vap->radio->wdev->state != W600_STATE_RUNNING ||
	    atomic_read(&vap->radio->wdev->in_recovery))
		return -EBUSY;

	return wave600_send_beacon(vap, &params->beacon);
}

static int wave600_cfg80211_set_channel(struct wiphy *wiphy,
					struct net_device *dev,
					struct cfg80211_chan_def *chandef)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	u8 chan, width, low_chan, primary_idx = 0;
	int ret;

	ret = wave600_chandef_to_params(radio, chandef, &chan, &width, &low_chan, &primary_idx);
	if (ret)
		return ret;

	mutex_lock(&radio->vap_lock);
	radio->ap_channel = chan;
	radio->ap_width = width;
	radio->ap_freq = chandef->chan->center_freq;
	radio->ap_low_chan = low_chan;
	radio->ap_primary_idx = primary_idx;
	radio->chandef = *chandef;

	if (!wave600_radio_any_ap_started(radio)) {
		mutex_unlock(&radio->vap_lock);
		return 0;
	}

	if (wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery)) {
		mutex_unlock(&radio->vap_lock);
		return -EBUSY;
	}

	dev_info(wdev->dev, "Radio %u set_channel: band %s channel %u (low %u, idx %u, width %u)\n",
		 radio->radio_idx, (radio->radio_idx == 1) ? "5GHz" : "2.4GHz",
		 chan, low_chan, primary_idx, width);

	/* Hot channel change: vendor sends SET_CHAN with switch_type=ST_NORMAL.
	 * Do NOT send TPC commands here — vendor only reloads TPC during
	 * start_ap; sending SET_TPC on hot channel change can crash the LM0
	 * core in PowerAdaptation.c:1717. */
	ret = wave600_send_set_chan(radio, low_chan, width, primary_idx,
				    W600_SWITCH_TYPE_NORMAL, 0);
	if (ret) {
		dev_err(wdev->dev, "Radio %u set_channel: SET_CHAN failed: %d\n",
			radio->radio_idx, ret);
		mutex_unlock(&radio->vap_lock);
		return ret;
	}

	radio->last_switch_type = W600_SWITCH_TYPE_NORMAL;
	mutex_unlock(&radio->vap_lock);
	return 0;
}

static int wave600_cfg80211_channel_switch(struct wiphy *wiphy,
					   struct net_device *ndev,
					   struct cfg80211_csa_settings *params)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	u8 chan, width, low_chan, primary_idx = 0;
	u16 bi, chan_switch_time;
	int ret;

	ret = wave600_chandef_to_params(radio, &params->chandef, &chan, &width, &low_chan, &primary_idx);
	if (ret)
		return ret;

	mutex_lock(&radio->vap_lock);
	if (wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery)) {
		mutex_unlock(&radio->vap_lock);
		return -EBUSY;
	}

	dev_info(wdev->dev, "Radio %u channel_switch: band %s channel %d -> %d (low %u, idx %u, width %d)\n",
		 radio->radio_idx, (radio->radio_idx == 1) ? "5GHz" : "2.4GHz",
		 radio->ap_channel, chan, low_chan, primary_idx, width);

	/* CSA: vendor core_cfg_set_chan sets switch_type=ST_CSA and
	 * chan_switch_time = nb_beacons * beacon_interval_ms. */
	bi = (vap && vap->beacon_interval) ? vap->beacon_interval : W600_BEACON_INT;
	chan_switch_time = params->count * bi;
	ret = wave600_send_set_chan(radio, low_chan, width, primary_idx,
				    W600_SWITCH_TYPE_CSA, chan_switch_time);
	if (ret) {
		dev_err(wdev->dev, "Radio %u channel_switch: SET_CHAN failed: %d\n", radio->radio_idx, ret);
		mutex_unlock(&radio->vap_lock);
		return ret;
	}

	radio->ap_channel = chan;
	radio->ap_width = width;
	radio->ap_freq = params->chandef.chan->center_freq;
	radio->ap_low_chan = low_chan;
	radio->ap_primary_idx = primary_idx;
	radio->last_switch_type = W600_SWITCH_TYPE_CSA;
	radio->chandef = params->chandef;
	mutex_unlock(&radio->vap_lock);

	cfg80211_ch_switch_notify(ndev, &params->chandef, 0);
	return 0;
}

static void wave600_cac_work(struct work_struct *work)
{
	struct wave600_radio *radio = container_of(to_delayed_work(work),
						   struct wave600_radio,
						   cac_work);
	struct wave600_vap *vap = radio->cac_vap;

	if (!radio->cac_in_progress)
		return;

	radio->cac_in_progress = false;
	radio->cac_vap = NULL;
	dev_info(radio->wdev->dev, "Radio %u CAC finished successfully on ch %u (width %u). Notifying hostapd...\n",
		 radio->radio_idx, radio->cac_chandef.chan->hw_value,
		 radio->cac_chandef.width);

	if (vap && vap->ndev)
		cfg80211_cac_event(vap->ndev, &radio->cac_chandef,
				   NL80211_RADAR_CAC_FINISHED, GFP_KERNEL, 0);
}

static int wave600_cfg80211_start_radar_detection(struct wiphy *wiphy,
						  struct net_device *dev,
						  struct cfg80211_chan_def *chandef,
						  u32 cac_time_ms, int link_id)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(dev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	u8 chan, width, low_chan, primary_idx = 0;
	int ret;

	if (!vap)
		return -ENODEV;

	if (radio->radio_idx == 0)
		return -EOPNOTSUPP;

	if (wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery))
		return -EBUSY;

	ret = wave600_chandef_to_params(radio, chandef, &chan, &width, &low_chan, &primary_idx);
	if (ret)
		return ret;

	cancel_delayed_work_sync(&radio->cac_work);

	dev_info(wdev->dev, "Radio %u VAP %u start_radar_detection: ch %u (low %u, idx %u, width %u, cac %u ms)\n",
		 radio->radio_idx, vap->vap_id, chan, low_chan, primary_idx, width, cac_time_ms);

	mutex_lock(&radio->vap_lock);
	ret = wave600_ensure_vap_ready_locked(vap, true, width, primary_idx);
	if (ret)
		goto err_unlock;

	/* Vendor core_config.c:707-734: avoid resending duplicate SET_CHAN(ST_SCAN)
	 * for the exact same channel/width (e.g. after CAC abort during boot reload). */
	if (!(radio->last_switch_type == W600_SWITCH_TYPE_SCAN &&
	      radio->ap_low_chan == low_chan &&
	      radio->ap_width == width &&
	      radio->ap_primary_idx == primary_idx)) {
		/* Vendor core_config.c:867: Always configure TPC limits before SET_CHAN */
		wave600_send_tpc_config(radio, chan, true);
		wave600_send_tpc_ant_params(radio, chan, true);

		ret = wave600_send_set_chan(radio, low_chan, width, primary_idx,
					    W600_SWITCH_TYPE_SCAN, 0);
		if (ret) {
			dev_err(wdev->dev, "Radio %u start_radar_detection: SET_CHAN failed: %d\n",
				radio->radio_idx, ret);
			goto err_unlock;
		}
	} else {
		dev_info(wdev->dev, "Radio %u start_radar_detection: already in SCAN on ch %u (width %u), skipping duplicate SET_CHAN\n",
			 radio->radio_idx, chan, width);
	}

	radio->ap_channel = chan;
	radio->ap_width = width;
	radio->ap_freq = chandef->chan->center_freq;
	radio->ap_low_chan = low_chan;
	radio->ap_primary_idx = primary_idx;
	radio->last_switch_type = W600_SWITCH_TYPE_SCAN;
	radio->cac_chandef = *chandef;
	radio->cac_vap = vap;
	radio->cac_time_ms = cac_time_ms;
	radio->cac_in_progress = true;

	schedule_delayed_work(&radio->cac_work, msecs_to_jiffies(cac_time_ms));
	mutex_unlock(&radio->vap_lock);

	return 0;

err_unlock:
	mutex_unlock(&radio->vap_lock);
	return ret;
}

static void wave600_cfg80211_end_cac(struct wiphy *wiphy,
				     struct net_device *dev,
				     unsigned int link_id)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);
	struct wave600_vap *vap;

	if (!radio || !radio->cac_in_progress)
		return;

	dev_info(radio->wdev->dev, "Radio %u end_cac (aborted)\n", radio->radio_idx);
	wave600_cfg80211_abort_scan(radio);
	cancel_delayed_work_sync(&radio->cac_work);
	vap = radio->cac_vap;
	radio->cac_in_progress = false;
	radio->cac_vap = NULL;

	if (vap && vap->ndev)
		cfg80211_cac_event(vap->ndev, &radio->cac_chandef,
				   NL80211_RADAR_CAC_ABORTED, GFP_KERNEL, 0);
	else if (dev)
		cfg80211_cac_event(dev, &radio->cac_chandef,
				   NL80211_RADAR_CAC_ABORTED, GFP_KERNEL, 0);
}

static int wave600_send_probe_req(struct wave600_vap *vap,
				  struct cfg80211_scan_request *req,
				  bool is_5g)
{
	static const u8 rates_2g[8] = { 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24 };
	static const u8 ext_rates_2g[4] = { 0x30, 0x48, 0x60, 0x6c };
	static const u8 rates_5g[8] = { 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };
	int n_ssids = req->n_ssids > 0 ? req->n_ssids : 1;
	u8 *buf;
	int i, ret = 0;

	buf = kmalloc(WAVE600_DMA_MGMT_BUF_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	for (i = 0; i < n_ssids; i++) {
		struct ieee80211_hdr_3addr *hdr = (struct ieee80211_hdr_3addr *)buf;
		u8 *pos = buf + sizeof(*hdr);
		const u8 *ssid = (req->n_ssids > 0) ? req->ssids[i].ssid : NULL;
		u8 ssid_len = (req->n_ssids > 0) ? req->ssids[i].ssid_len : 0;
		size_t needed = sizeof(*hdr) + 2 + ssid_len + 2 + 8 + (is_5g ? 0 : 6) + req->ie_len;

		if (needed > WAVE600_DMA_MGMT_BUF_SIZE)
			continue;

		memset(hdr, 0, sizeof(*hdr));
		hdr->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_PROBE_REQ);
		eth_broadcast_addr(hdr->addr1);
		ether_addr_copy(hdr->addr2, vap->ndev->dev_addr);
		eth_broadcast_addr(hdr->addr3);

		*pos++ = WLAN_EID_SSID;
		*pos++ = ssid_len;
		if (ssid_len && ssid) {
			memcpy(pos, ssid, ssid_len);
			pos += ssid_len;
		}

		*pos++ = WLAN_EID_SUPP_RATES;
		*pos++ = 8;
		memcpy(pos, is_5g ? rates_5g : rates_2g, 8);
		pos += 8;

		if (!is_5g) {
			*pos++ = WLAN_EID_EXT_SUPP_RATES;
			*pos++ = 4;
			memcpy(pos, ext_rates_2g, 4);
			pos += 4;
		}

		if (req->ie && req->ie_len > 0) {
			memcpy(pos, req->ie, req->ie_len);
			pos += req->ie_len;
		}

		ret = wave600_dma_mgmt_tx(vap, buf, pos - buf);
		if (ret)
			break;
	}

	kfree(buf);
	return ret;
}

static void wave600_scan_work(struct work_struct *work)
{
	struct wave600_radio *radio = container_of(work, struct wave600_radio, scan_work.work);
	struct wave600_dev *wdev = radio->wdev;
	struct cfg80211_scan_request *req;
	struct cfg80211_scan_info info = {};
	struct ieee80211_channel *chan;
	bool aborted = false;
	bool is_5g;
	unsigned long dwell_ms;
	int ret;

	mutex_lock(&radio->scan_lock);
	req = radio->scan_req;
	if (!radio->scan_in_progress || !req) {
		mutex_unlock(&radio->scan_lock);
		return;
	}

	if (radio->scan_aborted || wdev->state != W600_STATE_RUNNING ||
	    atomic_read(&wdev->in_recovery)) {
		aborted = true;
		goto finish_scan;
	}

	if (radio->scan_chan_idx >= req->n_channels) {
		if ((wave600_radio_any_ap_started(radio) ||
		     wave600_radio_any_sta_connected(radio)) && radio->ap_channel) {
			bool ap_5g = (radio->ap_freq >= 5000);

			wave600_send_tpc_config(radio, radio->ap_channel, ap_5g);
			wave600_send_tpc_ant_params(radio, radio->ap_channel, ap_5g);
			wave600_send_set_chan(radio, radio->ap_low_chan, radio->ap_width,
					      radio->ap_primary_idx, W600_SWITCH_TYPE_NORMAL, 0);
			radio->last_switch_type = W600_SWITCH_TYPE_NORMAL;
		}
		goto finish_scan;
	}

	chan = req->channels[radio->scan_chan_idx];
	is_5g = (chan->band == NL80211_BAND_5GHZ);
	radio->scan_freq = chan->center_freq;

	wave600_send_tpc_config(radio, chan->hw_value, is_5g);
	wave600_send_tpc_ant_params(radio, chan->hw_value, is_5g);
	ret = wave600_send_set_chan(radio, chan->hw_value, 0, 0,
				    W600_SWITCH_TYPE_SCAN, 0);
	radio->last_switch_type = W600_SWITCH_TYPE_SCAN;
	if (ret)
		dev_warn(wdev->dev, "Radio %u scan: SET_CHAN %u MHz failed: %d\n",
			 radio->radio_idx, chan->center_freq, ret);
	else if (!(chan->flags & (IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR))) {
		struct wave600_vap *svap = radio->scan_vap ? radio->scan_vap :
					   wave600_radio_first_active_vap(radio);
		if (svap && svap->ndev)
			wave600_send_probe_req(svap, req, is_5g);
	}

	radio->scan_chan_idx++;
	if (req->duration)
		dwell_ms = max_t(unsigned long, ieee80211_tu_to_usec(req->duration) / 1000, 20);
	else
		dwell_ms = (chan->flags & (IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR)) ? 200 : 100;

	schedule_delayed_work(&radio->scan_work, msecs_to_jiffies(dwell_ms));
	mutex_unlock(&radio->scan_lock);
	return;

finish_scan:
	radio->scan_req = NULL;
	radio->scan_vap = NULL;
	radio->scan_in_progress = false;
	radio->scan_aborted = false;
	radio->scan_freq = 0;
	mutex_unlock(&radio->scan_lock);

	info.aborted = aborted;
	cfg80211_scan_done(req, &info);
}

bool wave600_cfg80211_abort_scan(struct wave600_radio *radio)
{
	struct cfg80211_scan_request *req = NULL;
	struct cfg80211_scan_info info = { .aborted = true };

	if (!radio)
		return false;

	mutex_lock(&radio->scan_lock);
	if (!radio->scan_in_progress) {
		mutex_unlock(&radio->scan_lock);
		return false;
	}
	radio->scan_aborted = true;
	mutex_unlock(&radio->scan_lock);

	cancel_delayed_work_sync(&radio->scan_work);

	mutex_lock(&radio->scan_lock);
	if (radio->scan_req) {
		req = radio->scan_req;
		radio->scan_req = NULL;
		radio->scan_vap = NULL;
		radio->scan_in_progress = false;
		radio->scan_aborted = false;
		radio->scan_freq = 0;
	}
	mutex_unlock(&radio->scan_lock);

	if (req) {
		cfg80211_scan_done(req, &info);
		return true;
	}
	return false;
}

static int wave600_cfg80211_scan(struct wiphy *wiphy,
				 struct cfg80211_scan_request *request)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);
	struct wave600_vap *vap = wave600_wdev_to_vap(request ? request->wdev : NULL);
	struct wave600_dev *wdev;
	bool is_5g;
	int ret;

	if (!radio || !request || !request->n_channels)
		return -EINVAL;

	if (!vap)
		vap = wave600_radio_first_active_vap(radio);
	if (!vap)
		return -ENODEV;

	wdev = radio->wdev;
	if (!wdev || wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery))
		return -EBUSY;

	if (request->n_ssids > 16 || request->ie_len > 2048)
		return -EINVAL;

	/* Enforce consistent lock hierarchy: vap_lock -> scan_lock (matching stop_ap) */
	mutex_lock(&radio->vap_lock);
	mutex_lock(&radio->scan_lock);
	if (radio->scan_in_progress || radio->cac_in_progress ||
	    READ_ONCE(wdev->radios[radio->radio_idx ^ 1].scan_in_progress) ||
	    READ_ONCE(wdev->radios[radio->radio_idx ^ 1].cac_in_progress)) {
		mutex_unlock(&radio->scan_lock);
		mutex_unlock(&radio->vap_lock);
		return -EBUSY;
	}

	is_5g = (request->channels[0]->band == NL80211_BAND_5GHZ);

	ret = wave600_ensure_vap_ready_locked(vap, is_5g, 0, 0);
	if (ret)
		goto err_unlock;

	radio->scan_req = request;
	radio->scan_vap = vap;
	radio->scan_chan_idx = 0;
	radio->scan_aborted = false;
	radio->scan_in_progress = true;
	radio->scan_freq = request->channels[0]->center_freq;

	schedule_delayed_work(&radio->scan_work, 0);
	mutex_unlock(&radio->scan_lock);
	mutex_unlock(&radio->vap_lock);
	return 0;

err_unlock:
	mutex_unlock(&radio->scan_lock);
	mutex_unlock(&radio->vap_lock);
	return ret;
}

static void wave600_cfg80211_abort_scan_op(struct wiphy *wiphy,
					   struct wireless_dev *wdev_net)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);

	if (wave600_cfg80211_abort_scan(radio)) {
		struct wave600_dev *wdev = radio->wdev;

		mutex_lock(&radio->vap_lock);
		if (wdev && wdev->state == W600_STATE_RUNNING &&
		    !atomic_read(&wdev->in_recovery) &&
		    (wave600_radio_any_ap_started(radio) ||
		     wave600_radio_any_sta_connected(radio)) && radio->ap_channel &&
		    radio->last_switch_type == W600_SWITCH_TYPE_SCAN) {
			bool ap_5g = (radio->ap_freq >= 5000);

			wave600_send_tpc_config(radio, radio->ap_channel, ap_5g);
			wave600_send_tpc_ant_params(radio, radio->ap_channel, ap_5g);
			wave600_send_set_chan(radio, radio->ap_low_chan, radio->ap_width,
					      radio->ap_primary_idx, W600_SWITCH_TYPE_NORMAL, 0);
			radio->last_switch_type = W600_SWITCH_TYPE_NORMAL;
		}
		mutex_unlock(&radio->vap_lock);
	}
}

static int wave600_cfg80211_get_channel(struct wiphy *wiphy,
					struct wireless_dev *wdev,
					unsigned int link_id,
					struct cfg80211_chan_def *chandef)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);

	if (!radio || !radio->chandef.chan ||
	    (!wave600_radio_any_ap_started(radio) &&
	     !wave600_radio_any_sta_connected(radio)))
		return -EOPNOTSUPP;

	*chandef = radio->chandef;
	return 0;
}

static struct wave600_vap *
wave600_alloc_vap(struct wave600_radio *radio, const char *name,
		  unsigned char name_assign_type, enum nl80211_iftype type,
		  const u8 *macaddr, bool precreated, bool rtnl_held)
{
	struct wave600_vap *vap;
	struct wave600_vif_priv *priv;
	struct net_device *ndev;
	struct wireless_dev *wdev_net;
	u8 mac[ETH_ALEN];
	int vap_id = -1;
	int i, ret;

	mutex_lock(&radio->vap_lock);
	if (type == NL80211_IFTYPE_STATION) {
		/* Vendor reserves VAP 0 for master AP; allocate VSTA slots from top down (7..1). */
		for (i = WAVE600_MAX_VAPS_PER_RADIO - 1; i >= 1; i--) {
			if (!radio->vaps[i]) {
				vap_id = i;
				break;
			}
		}
	} else {
		for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
			if (!radio->vaps[i]) {
				vap_id = i;
				break;
			}
		}
	}
	if (vap_id < 0) {
		mutex_unlock(&radio->vap_lock);
		return ERR_PTR(-ENOSPC);
	}

	vap = kzalloc(sizeof(*vap), GFP_KERNEL);
	if (!vap) {
		mutex_unlock(&radio->vap_lock);
		return ERR_PTR(-ENOMEM);
	}

	ndev = alloc_netdev(sizeof(struct wave600_vif_priv), name,
			    name_assign_type, ether_setup);
	if (!ndev) {
		kfree(vap);
		mutex_unlock(&radio->vap_lock);
		return ERR_PTR(-ENOMEM);
	}

	SET_NETDEV_DEV(ndev, radio->wdev->dev);
	priv = netdev_priv(ndev);
	priv->vap = vap;
	wdev_net = &priv->wdev;
	wdev_net->iftype = type;
	wdev_net->wiphy = radio->wiphy;
	wdev_net->netdev = ndev;
	ndev->ieee80211_ptr = wdev_net;
	ndev->netdev_ops = &wave600_netdev_ops;

	if (macaddr && is_valid_ether_addr(macaddr)) {
		ether_addr_copy(mac, macaddr);
	} else {
		ether_addr_copy(mac, radio->wiphy->perm_addr);
		if (vap_id > 0) {
			mac[0] |= 0x02; /* locally administered BSSID */
			mac[ETH_ALEN - 1] ^= (u8)vap_id;
		}
	}
	eth_hw_addr_set(ndev, mac);

	spin_lock_init(&vap->beacon_lock);
	skb_queue_head_init(&vap->mlme_rx_queue);
	wiphy_work_init(&vap->mlme_rx_work, wave600_mlme_rx_work);
	wiphy_delayed_work_init(&vap->auth_timeout_work, wave600_auth_timeout_work);
	wiphy_delayed_work_init(&vap->assoc_timeout_work, wave600_assoc_timeout_work);
	vap->radio = radio;
	vap->vap_id = (u8)vap_id;
	vap->precreated = precreated;
	vap->ndev = ndev;
	vap->wdev_net = wdev_net;
	radio->vaps[vap_id] = vap;
	mutex_unlock(&radio->vap_lock);

	ret = rtnl_held ? cfg80211_register_netdevice(ndev) : register_netdev(ndev);
	if (ret) {
		mutex_lock(&radio->vap_lock);
		radio->vaps[vap_id] = NULL;
		mutex_unlock(&radio->vap_lock);
		free_netdev(ndev);
		kfree(vap);
		return ERR_PTR(ret);
	}

	wave600_dma_bind_vap(vap);
	netif_carrier_off(ndev);
	netif_start_queue(ndev);

	dev_info(radio->wdev->dev,
		 "Radio %u allocated VAP %u (%s, type %d, MAC %pM)\n",
		 radio->radio_idx, vap->vap_id, ndev->name, type, ndev->dev_addr);
	return vap;
}

static struct wireless_dev *
wave600_cfg80211_add_virt_intf(struct wiphy *wiphy, const char *name,
			       unsigned char name_assign_type,
			       enum nl80211_iftype type,
			       struct vif_params *params)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);
	struct wave600_vap *vap;

	dev_info(wiphy_dev(wiphy), "cfg80211 op: add_virtual_intf (%s, type %d)\n",
		 name, type);

	if (type != NL80211_IFTYPE_AP && type != NL80211_IFTYPE_STATION)
		return ERR_PTR(-EOPNOTSUPP);

	if (params && params->use_4addr > 0 && type != NL80211_IFTYPE_STATION)
		return ERR_PTR(-EOPNOTSUPP);

	vap = wave600_alloc_vap(radio, name, name_assign_type, type,
				params ? params->macaddr : NULL, false, true);
	if (IS_ERR(vap))
		return ERR_CAST(vap);

	if (params && params->use_4addr > 0) {
		vap->use_4addr = true;
		vap->wdev_net->use_4addr = true;
	}

	return vap->wdev_net;
}

static int wave600_cfg80211_del_virt_intf(struct wiphy *wiphy, struct wireless_dev *wdev_net)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);
	struct wave600_vap *vap = wave600_wdev_to_vap(wdev_net);
	struct net_device *ndev = wdev_net ? wdev_net->netdev : NULL;

	dev_info(wiphy_dev(wiphy), "cfg80211 op: del_virtual_intf (ndev %s)\n",
		 ndev ? ndev->name : "?");

	if (!vap)
		return -ENOENT;

	vap->removing = true;
	if (wave600_vap_is_sta(vap)) {
		wave600_cfg80211_stop_sta_locked(vap);
		mutex_lock(&radio->vap_lock);
		radio->vaps[vap->vap_id] = NULL;
		mutex_unlock(&radio->vap_lock);
	} else {
		mutex_lock(&radio->vap_lock);
		wave600_stop_vap_ap(vap);
		radio->vaps[vap->vap_id] = NULL;
		mutex_unlock(&radio->vap_lock);
	}

	if (ndev) {
		wave600_dma_unbind_vap(vap);
		cfg80211_unregister_netdevice(ndev);
	}
	kfree(vap);
	return 0;
}

static void wave600_sta_abort_assoc_locked(struct wave600_vap *vap, bool timeout)
{
	struct wave600_radio *radio = vap->radio;
	struct cfg80211_bss *bss;
	struct cfg80211_assoc_failure fail = {};

	wiphy_delayed_work_cancel(radio->wiphy, &vap->assoc_timeout_work);
	bss = vap->assoc_bss;
	if (!bss)
		return;

	vap->assoc_bss = NULL;
	fail.bss[0] = bss;
	fail.timeout = timeout;
	if (vap->ndev)
		cfg80211_assoc_failure(vap->ndev, &fail);
	cfg80211_put_bss(radio->wiphy, bss);
}

static void wave600_auth_timeout_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wiphy_delayed_work *dwork = container_of(work, struct wiphy_delayed_work, work);
	struct wave600_vap *vap = container_of(dwork, struct wave600_vap, auth_timeout_work);
	u8 bssid[ETH_ALEN];

	if (!vap->auth_pending)
		return;

	ether_addr_copy(bssid, vap->auth_sid_bssid);
	vap->auth_pending = false;
	dev_warn(vap->radio->wdev->dev, "Radio %u VAP %u STA auth timeout with %pM\n",
		 vap->radio->radio_idx, vap->vap_id, bssid);
	wave600_vap_sta_disconnect(vap);
	if (vap->ndev)
		cfg80211_auth_timeout(vap->ndev, bssid);
}

static void wave600_assoc_timeout_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wiphy_delayed_work *dwork = container_of(work, struct wiphy_delayed_work, work);
	struct wave600_vap *vap = container_of(dwork, struct wave600_vap, assoc_timeout_work);

	if (!vap->assoc_bss)
		return;

	dev_warn(vap->radio->wdev->dev, "Radio %u VAP %u STA assoc timeout with %pM\n",
		 vap->radio->radio_idx, vap->vap_id, vap->assoc_bss->bssid);
	wave600_sta_abort_assoc_locked(vap, true);
	wave600_vap_sta_disconnect(vap);
}

static void wave600_mlme_rx_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wave600_vap *vap = container_of(work, struct wave600_vap, mlme_rx_work);
	struct wave600_radio *radio = vap->radio;
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&vap->mlme_rx_queue)) != NULL) {
		const struct ieee80211_mgmt *mgmt = (const void *)skb->data;
		__le16 fc;

		if (!vap->ndev || !wave600_vap_is_sta(vap) ||
		    skb->len < sizeof(struct ieee80211_hdr_3addr)) {
			kfree_skb(skb);
			continue;
		}

		fc = mgmt->frame_control;
		if (ieee80211_is_auth(fc) &&
		    skb->len >= offsetof(struct ieee80211_mgmt, u.auth.variable)) {
			if (vap->auth_pending &&
			    ether_addr_equal(mgmt->bssid, vap->auth_sid_bssid)) {
				u16 status = le16_to_cpu(mgmt->u.auth.status_code);

				dev_dbg(radio->wdev->dev,
					"Radio %u VAP %u STA auth RX from %pM alg=%u tx=%u status=%u\n",
					radio->radio_idx, vap->vap_id, mgmt->sa,
					le16_to_cpu(mgmt->u.auth.auth_alg),
					le16_to_cpu(mgmt->u.auth.auth_transaction),
					status);
				wiphy_delayed_work_cancel(wiphy, &vap->auth_timeout_work);
				vap->auth_pending = false;
				if (status != WLAN_STATUS_SUCCESS)
					wave600_vap_sta_disconnect(vap);
				cfg80211_rx_mlme_mgmt(vap->ndev, skb->data, skb->len);
			}
		} else if ((ieee80211_is_assoc_resp(fc) || ieee80211_is_reassoc_resp(fc)) &&
			   skb->len >= offsetof(struct ieee80211_mgmt, u.assoc_resp.variable)) {
			if (vap->assoc_bss &&
			    ether_addr_equal(mgmt->bssid, vap->assoc_bss->bssid)) {
				struct cfg80211_bss *bss = vap->assoc_bss;
				struct cfg80211_rx_assoc_resp_data resp = {};
				u16 status = le16_to_cpu(mgmt->u.assoc_resp.status_code);
				u16 aid = le16_to_cpu(mgmt->u.assoc_resp.aid) & 0x3fff;

				dev_info(radio->wdev->dev,
					 "Radio %u VAP %u STA assoc_resp RX from %pM status=%u aid=%u\n",
					 radio->radio_idx, vap->vap_id, mgmt->sa, status, aid);
				wiphy_delayed_work_cancel(wiphy, &vap->assoc_timeout_work);
				vap->assoc_bss = NULL;

				if (status == WLAN_STATUS_SUCCESS) {
					struct station_parameters params = {};
					const u8 *ies = mgmt->u.assoc_resp.variable;
					size_t ies_len = skb->len -
						offsetof(struct ieee80211_mgmt, u.assoc_resp.variable);
					const struct element *elem;
					const u8 *ie;
					u8 rates[32];
					u8 rates_len = 0;
					int i, ret;

					params.aid = aid;
					if (vap->sta_use_mfp) {
						params.sta_flags_mask |= BIT(NL80211_STA_FLAG_MFP);
						params.sta_flags_set |= BIT(NL80211_STA_FLAG_MFP);
					}
					for_each_element(elem, ies, ies_len) {
						if (elem->id != WLAN_EID_SUPP_RATES &&
						    elem->id != WLAN_EID_EXT_SUPP_RATES)
							continue;
						for (i = 0; i < elem->datalen && rates_len < sizeof(rates); i++)
							rates[rates_len++] = elem->data[i] & 0x7f;
					}
					if (rates_len) {
						params.link_sta_params.supported_rates = rates;
						params.link_sta_params.supported_rates_len = rates_len;
					}
					ie = cfg80211_find_ie(WLAN_EID_EXT_CAPABILITY, ies, ies_len);
					if (ie && ie[1] > 0) {
						params.ext_capab = ie + 2;
						params.ext_capab_len = ie[1];
					}
					ie = cfg80211_find_ie(WLAN_EID_HT_CAPABILITY, ies, ies_len);
					if (vap->sta_ht_enabled && ie &&
					    ie[1] >= sizeof(struct ieee80211_ht_cap))
						params.link_sta_params.ht_capa = (const void *)(ie + 2);
					ie = cfg80211_find_ie(WLAN_EID_VHT_CAPABILITY, ies, ies_len);
					if (vap->sta_vht_enabled && ie &&
					    ie[1] >= sizeof(struct ieee80211_vht_cap))
						params.link_sta_params.vht_capa = (const void *)(ie + 2);
					ie = cfg80211_find_ext_ie(WLAN_EID_EXT_HE_CAPABILITY, ies, ies_len);
					if (vap->sta_he_enabled && ie && ie[1] > 1 &&
					    ieee80211_he_capa_size_ok(ie + 3, ie[1] - 1)) {
						params.link_sta_params.he_capa = (const void *)(ie + 3);
						params.link_sta_params.he_capa_len = ie[1] - 1;
					}

					ret = wave600_cfg80211_add_station(wiphy, vap->ndev,
									   bss->bssid, &params);
					if (ret) {
						struct cfg80211_assoc_failure fail = {
							.bss[0] = bss,
							.timeout = false,
						};

						dev_warn(radio->wdev->dev,
							 "Radio %u VAP %u STA_ADD for AP %pM failed: %d\n",
							 radio->radio_idx, vap->vap_id, bss->bssid, ret);
						wave600_vap_sta_disconnect(vap);
						cfg80211_assoc_failure(vap->ndev, &fail);
						cfg80211_put_bss(wiphy, bss);
						kfree_skb(skb);
						continue;
					}
					netif_carrier_on(vap->ndev);
					netif_tx_wake_all_queues(vap->ndev);
				} else {
					wave600_vap_sta_disconnect(vap);
				}

				resp.buf = skb->data;
				resp.len = skb->len;
				resp.links[0].bss = bss;
				resp.links[0].status = status;
				cfg80211_rx_assoc_resp(vap->ndev, &resp);
				cfg80211_put_bss(wiphy, bss);
			}
		} else if (ieee80211_is_deauth(fc) || ieee80211_is_disassoc(fc)) {
			wiphy_delayed_work_cancel(wiphy, &vap->auth_timeout_work);
			vap->auth_pending = false;
			if (vap->assoc_bss)
				wave600_sta_abort_assoc_locked(vap, false);
			wave600_vap_sta_disconnect(vap);
			cfg80211_rx_mlme_mgmt(vap->ndev, skb->data, skb->len);
		}

		kfree_skb(skb);
	}
}

void wave600_cfg80211_queue_mlme(struct wave600_vap *vap, const u8 *buf, size_t len)
{
	struct sk_buff *skb;

	if (!vap || !vap->radio || !vap->radio->wiphy || !buf || !len)
		return;

	skb = alloc_skb(len, GFP_ATOMIC);
	if (!skb)
		return;

	skb_put_data(skb, buf, len);
	skb_queue_tail(&vap->mlme_rx_queue, skb);
	wiphy_work_queue(vap->radio->wiphy, &vap->mlme_rx_work);
}

static void wave600_cfg80211_stop_sta_locked(struct wave600_vap *vap)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	struct {
		u16 status;
		u8 vap_id;
		u8 reserved;
	} __packed p;

	if (!wave600_vap_is_sta(vap))
		return;

	if (radio->scan_vap == vap)
		wave600_cfg80211_abort_scan(radio);

	wiphy_delayed_work_cancel(radio->wiphy, &vap->auth_timeout_work);
	wiphy_delayed_work_cancel(radio->wiphy, &vap->assoc_timeout_work);
	wiphy_work_cancel(radio->wiphy, &vap->mlme_rx_work);
	skb_queue_purge(&vap->mlme_rx_queue);
	vap->auth_pending = false;
	if (vap->assoc_bss)
		wave600_sta_abort_assoc_locked(vap, false);

	mutex_lock(&radio->vap_lock);
	{
		bool was_active = vap->sta_bss_ready;

		wave600_vap_sta_disconnect(vap);

		if (vap->vap_added) {
			if (wdev->state == W600_STATE_RUNNING && !atomic_read(&wdev->in_recovery)) {
				int ret = 0;

				memset(&p, 0, sizeof(p));
				p.vap_id = vap->vap_id;
				if (was_active)
					ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
								    WAVE600_UM_MAN_STOP_VAP_TRAFFIC_REQ,
								    WAVE600_MC_MAN_STOP_VAP_TRAFFIC_CFM,
								    &p, sizeof(p), NULL, 0, 5000,
								    vap->vap_id);
				if (!ret && wdev->state == W600_STATE_RUNNING &&
				    !atomic_read(&wdev->in_recovery))
					ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
								    WAVE600_UM_MAN_REMOVE_VAP_REQ,
								    WAVE600_MC_MAN_REMOVE_VAP_CFM,
								    &p, sizeof(p), NULL, 0, 5000,
								    vap->vap_id);
				if (!ret && wdev->state == W600_STATE_RUNNING &&
				    !atomic_read(&wdev->in_recovery))
					wave600_send_vap_db_del(vap);
			}
			vap->vap_added = false;
		}
	}

	memset(vap->group_keys, 0, sizeof(vap->group_keys));
	vap->has_default_group_key = false;
	vap->default_group_key_idx = 0;

	/*
	 * Keep the silent master VAP 0 and radio pre-activation intact across
	 * STA stop/start cycles: repeating MBSS_PRE_ACTIVATE on a live DBDC
	 * chip while the other radio is active disrupts management RX.
	 */
	if (!wave600_radio_any_active_vap(radio) &&
	    !wave600_radio_any_vap_added(radio) &&
	    !radio->cac_in_progress) {
		radio->last_switch_type = 0;
		memset(&radio->chandef, 0, sizeof(radio->chandef));
		radio->ap_channel = 0;
		radio->ap_width = 0;
		radio->ap_freq = 0;
	}
	mutex_unlock(&radio->vap_lock);
}

void wave600_cfg80211_stop_sta(struct wave600_vap *vap)
{
	if (!vap || vap->removing || !vap->radio || !vap->radio->wiphy ||
	    !wave600_vap_is_sta(vap))
		return;

	wiphy_lock(vap->radio->wiphy);
	wave600_cfg80211_stop_sta_locked(vap);
	wiphy_unlock(vap->radio->wiphy);
}

static int wave600_cfg80211_auth(struct wiphy *wiphy, struct net_device *ndev,
				 struct cfg80211_auth_request *req)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	struct ieee80211_mgmt *frame;
	struct cfg80211_chan_def chandef;
	bool is_5g, has_ap;
	u8 chan, width, low_chan, primary_idx = 0;
	u16 auth_alg;
	size_t len;
	int ret;

	if (!vap || !wave600_vap_is_sta(vap) || !req || !req->bss || !req->bss->channel)
		return -EINVAL;

	if (wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery))
		return -EBUSY;

	switch (req->auth_type) {
	case NL80211_AUTHTYPE_OPEN_SYSTEM:
		auth_alg = WLAN_AUTH_OPEN;
		break;
	case NL80211_AUTHTYPE_SHARED_KEY:
		auth_alg = WLAN_AUTH_SHARED_KEY;
		break;
	case NL80211_AUTHTYPE_SAE:
		auth_alg = WLAN_AUTH_SAE;
		break;
	default:
		return -EOPNOTSUPP;
	}

	wave600_cfg80211_abort_scan(radio);

	is_5g = (req->bss->channel->band == NL80211_BAND_5GHZ);
	cfg80211_chandef_create(&chandef, req->bss->channel, NL80211_CHAN_HT20);
	ret = wave600_chandef_to_params(radio, &chandef, &chan, &width,
					&low_chan, &primary_idx);
	if (ret)
		return ret;

	mutex_lock(&radio->vap_lock);
	has_ap = wave600_radio_any_ap_started(radio);
	if (has_ap && radio->ap_channel && radio->ap_channel != chan) {
		dev_warn(wdev->dev,
			 "Radio %u VAP %u STA auth: channel %u conflicts with active AP channel %u\n",
			 radio->radio_idx, vap->vap_id, chan, radio->ap_channel);
		mutex_unlock(&radio->vap_lock);
		return -EBUSY;
	}

	if (vap->auth_sid_valid && !ether_addr_equal(req->bss->bssid, vap->auth_sid_bssid)) {
		wiphy_delayed_work_cancel(wiphy, &vap->auth_timeout_work);
		vap->auth_pending = false;
		if (vap->assoc_bss)
			wave600_sta_abort_assoc_locked(vap, false);
		wave600_vap_sta_disconnect(vap);
	}

	ret = wave600_ensure_vap_ready_locked(vap, is_5g, width, primary_idx);
	if (ret)
		goto err_unlock;

	/* Vendor mac80211 requests the AP SID before channel/BSS auth setup. */
	if (!vap->auth_sid_valid) {
		struct wave600_umi_request_sid sid_req = {};
		struct wave600_umi_request_sid sid_cfm = {};

		ether_addr_copy(sid_req.addr, req->bss->bssid);
		ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
					    WAVE600_UM_MAN_REQUEST_SID_REQ,
					    WAVE600_MC_MAN_REQUEST_SID_CFM,
					    &sid_req, sizeof(sid_req),
					    &sid_cfm, sizeof(sid_cfm), 2000,
					    vap->vap_id);
		if (ret || sid_cfm.status) {
			dev_warn(wdev->dev, "Radio %u VAP %u STA pre-auth REQUEST_SID failed: ret=%d status=%u\n",
				 radio->radio_idx, vap->vap_id, ret, ret ? 0 : sid_cfm.status);
			ret = ret ? ret : -EIO;
			goto err_unlock;
		}
		vap->auth_sid = le16_to_cpu(sid_cfm.sid);
		ether_addr_copy(vap->auth_sid_bssid, req->bss->bssid);
		vap->auth_sid_valid = true;
		dev_dbg(wdev->dev, "Radio %u VAP %u STA auth peer %pM SID %u\n",
			radio->radio_idx, vap->vap_id, req->bss->bssid, vap->auth_sid);
	}

	if (!has_ap &&
	    (radio->last_switch_type != W600_SWITCH_TYPE_NORMAL ||
	     radio->ap_channel != chan || radio->ap_width != width)) {
		wave600_send_tpc_config(radio, chan, is_5g);
		wave600_send_tpc_ant_params(radio, chan, is_5g);
		ret = wave600_send_set_chan(radio, low_chan, width, primary_idx,
					    W600_SWITCH_TYPE_NORMAL, 0);
		if (ret)
			goto err_unlock;
		radio->ap_channel = chan;
		radio->ap_width = width;
		radio->ap_freq = req->bss->channel->center_freq;
		radio->ap_low_chan = low_chan;
		radio->ap_primary_idx = primary_idx;
		radio->last_switch_type = W600_SWITCH_TYPE_NORMAL;
		radio->chandef = chandef;
	}

	if (!vap->sta_bss_ready) {
		ret = wave600_send_set_sta_bss(vap, req->bss);
		if (ret)
			goto err_unlock;

		ret = wave600_send_sta_beacon_interval(vap, req->bss->beacon_interval);
		if (ret)
			dev_warn(wdev->dev, "Radio %u VAP %u STA SET_BEACON_INTERVAL failed: %d\n",
				 radio->radio_idx, vap->vap_id, ret);

		ret = wave600_send_set_wmm_params(vap);
		if (ret)
			goto err_unlock;

		ret = wave600_send_ts_vap_configure(vap, 1, 1, 64);
		if (ret)
			dev_warn(wdev->dev, "Radio %u VAP %u STA TS_VAP_CONFIGURE failed: %d\n",
				 radio->radio_idx, vap->vap_id, ret);

		vap->sta_bss_ready = true;
		dev_info(wdev->dev, "Radio %u VAP %u STA BSS configured for %pM (ch %u)\n",
			 radio->radio_idx, vap->vap_id, req->bss->bssid, chan);
	}
	mutex_unlock(&radio->vap_lock);

	if (req->auth_data && req->auth_data_len) {
		len = offsetof(struct ieee80211_mgmt, u.auth.auth_transaction) +
		      req->auth_data_len + req->ie_len;
	} else {
		len = offsetof(struct ieee80211_mgmt, u.auth.variable) + req->ie_len;
	}
	if (len > WAVE600_DMA_MGMT_BUF_SIZE)
		return -EMSGSIZE;

	frame = kzalloc(len, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;

	frame->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | IEEE80211_STYPE_AUTH);
	ether_addr_copy(frame->da, req->bss->bssid);
	ether_addr_copy(frame->sa, ndev->dev_addr);
	ether_addr_copy(frame->bssid, req->bss->bssid);
	frame->u.auth.auth_alg = cpu_to_le16(auth_alg);

	if (req->auth_data && req->auth_data_len) {
		u8 *pos = (u8 *)&frame->u.auth.auth_transaction;

		memcpy(pos, req->auth_data, req->auth_data_len);
		pos += req->auth_data_len;
		if (req->ie && req->ie_len)
			memcpy(pos, req->ie, req->ie_len);
	} else {
		frame->u.auth.auth_transaction = cpu_to_le16(1);
		frame->u.auth.status_code = cpu_to_le16(0);
		if (req->ie && req->ie_len)
			memcpy(frame->u.auth.variable, req->ie, req->ie_len);
	}

	vap->auth_pending = true;
	wiphy_delayed_work_queue(wiphy, &vap->auth_timeout_work, msecs_to_jiffies(5000));
	ret = wave600_dma_mgmt_tx(vap, (const u8 *)frame, len);
	kfree(frame);
	if (ret) {
		wiphy_delayed_work_cancel(wiphy, &vap->auth_timeout_work);
		vap->auth_pending = false;
	}
	return ret;

err_unlock:
	mutex_unlock(&radio->vap_lock);
	return ret;
}

static int wave600_cfg80211_assoc(struct wiphy *wiphy, struct net_device *ndev,
				  struct cfg80211_assoc_request *req)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	struct ieee80211_mgmt *frame;
	struct ieee80211_supported_band *sband;
	const struct cfg80211_bss_ies *ies;
	const struct ieee80211_sta_he_cap *he;
	struct ieee80211_ht_cap ht_cap = {};
	struct ieee80211_vht_cap vht_cap = {};
	struct cfg80211_chan_def chandef;
	u8 ssid_buf[IEEE80211_MAX_SSID_LEN];
	u8 ssid_len = 0;
	u8 he_data[sizeof(struct ieee80211_he_cap_elem) + 8];
	size_t he_data_len = 0;
	const u8 *ssid_ie, *ht_op, *vht_op;
	bool is_2g, is_reassoc, ht40_allowed, has_ap;
	bool ht_enabled = false, vht_enabled = false, he_enabled = false;
	bool add_ht = false, add_vht = false, add_he = false, add_wmm = false;
	bool use_160 = false;
	u8 chan_num, width, low_chan, primary_idx = 0;
	u8 *pos;
	static const u8 rates_5g[8] = { 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };
	static const u8 rates_2g[8] = { 0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36 };
	static const u8 ext_rates_2g[4] = { 48, 72, 96, 108 };
	static const u8 wmm_info[9] = { 0xdd, 0x07, 0x00, 0x50, 0xf2, 0x02, 0x00, 0x01, 0x00 };
	size_t len, cap_idx;
	int ret;

	if (!vap || !wave600_vap_is_sta(vap) || !req || !req->bss || !req->bss->channel)
		return -EINVAL;

	if (wdev->state != W600_STATE_RUNNING || atomic_read(&wdev->in_recovery))
		return -EBUSY;

	if (!vap->auth_sid_valid || vap->assoc_bss ||
	    !ether_addr_equal(req->bss->bssid, vap->auth_sid_bssid))
		return -EINVAL;

	is_2g = (req->bss->channel->band == NL80211_BAND_2GHZ);
	is_reassoc = (req->prev_bssid != NULL);
	sband = wiphy->bands[req->bss->channel->band];
	he = sband ? ieee80211_get_he_iftype_cap(sband, NL80211_IFTYPE_STATION) : NULL;
	ht40_allowed = sband && (sband->ht_cap.cap & IEEE80211_HT_CAP_SUP_WIDTH_20_40) &&
		(!(le16_to_cpu(req->ht_capa_mask.cap_info) & IEEE80211_HT_CAP_SUP_WIDTH_20_40) ||
		 (le16_to_cpu(req->ht_capa.cap_info) & IEEE80211_HT_CAP_SUP_WIDTH_20_40));

	cfg80211_chandef_create(&chandef, req->bss->channel, NL80211_CHAN_HT20);

	rcu_read_lock();
	ies = rcu_dereference(req->bss->ies);
	if (ies) {
		ssid_ie = cfg80211_find_ie(WLAN_EID_SSID, ies->data, ies->len);
		if (ssid_ie && ssid_ie[1] <= IEEE80211_MAX_SSID_LEN) {
			ssid_len = ssid_ie[1];
			memcpy(ssid_buf, ssid_ie + 2, ssid_len);
		}
		if (sband && sband->ht_cap.ht_supported &&
		    !(req->flags & ASSOC_REQ_DISABLE_HT) &&
		    cfg80211_find_ie(WLAN_EID_HT_CAPABILITY, ies->data, ies->len))
			ht_enabled = true;
		if (cfg80211_find_vendor_ie(0x0050f2, 2, ies->data, ies->len))
			add_wmm = !cfg80211_find_vendor_ie(0x0050f2, 2, req->ie, req->ie_len);
		if (ht_enabled && !is_2g && sband && sband->vht_cap.vht_supported &&
		    !(req->flags & ASSOC_REQ_DISABLE_VHT) &&
		    cfg80211_find_ie(WLAN_EID_VHT_CAPABILITY, ies->data, ies->len))
			vht_enabled = true;

		/* Derive AP operating bandwidth (20 / 40 / 80 / 160 MHz) */
		ht_op = cfg80211_find_ie(WLAN_EID_HT_OPERATION, ies->data, ies->len);
		if (ht_enabled && ht_op && ht_op[1] >= sizeof(struct ieee80211_ht_operation) &&
		    ht40_allowed) {
			const struct ieee80211_ht_operation *op = (const void *)(ht_op + 2);
			u8 secondary = op->ht_param & IEEE80211_HT_PARAM_CHA_SEC_OFFSET;

			if ((op->ht_param & IEEE80211_HT_PARAM_CHAN_WIDTH_ANY) &&
			    (secondary == IEEE80211_HT_PARAM_CHA_SEC_ABOVE ||
			     secondary == IEEE80211_HT_PARAM_CHA_SEC_BELOW)) {
				chandef.width = NL80211_CHAN_WIDTH_40;
				chandef.center_freq1 = chandef.chan->center_freq +
					(secondary == IEEE80211_HT_PARAM_CHA_SEC_ABOVE ? 10 : -10);
			}
		}

		vht_op = cfg80211_find_ie(WLAN_EID_VHT_OPERATION, ies->data, ies->len);
		if (vht_enabled && vht_op && vht_op[1] >= sizeof(struct ieee80211_vht_operation) &&
		    ht40_allowed) {
			const struct ieee80211_vht_operation *op = (const void *)(vht_op + 2);
			bool band_160 = !!(sband->vht_cap.cap & IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160MHZ);

			if (op->chan_width == IEEE80211_VHT_CHANWIDTH_80MHZ &&
			    op->center_freq_seg0_idx) {
				struct cfg80211_chan_def c80 = chandef;

				c80.width = NL80211_CHAN_WIDTH_80;
				c80.center_freq1 = ieee80211_channel_to_frequency(
					op->center_freq_seg0_idx, NL80211_BAND_5GHZ);
				if (cfg80211_chandef_valid(&c80) &&
				    cfg80211_chandef_usable(wiphy, &c80, IEEE80211_CHAN_DISABLED))
					chandef = c80;

				/* IEEE 802.11-2016 revised 160 MHz VHT Operation encoding */
				if (band_160 && op->center_freq_seg1_idx &&
				    abs((int)op->center_freq_seg1_idx - (int)op->center_freq_seg0_idx) == 8) {
					struct cfg80211_chan_def c160 = chandef;

					c160.width = NL80211_CHAN_WIDTH_160;
					c160.center_freq1 = ieee80211_channel_to_frequency(
						op->center_freq_seg1_idx, NL80211_BAND_5GHZ);
					if (cfg80211_chandef_valid(&c160) &&
					    cfg80211_chandef_usable(wiphy, &c160, IEEE80211_CHAN_DISABLED))
						chandef = c160;
				}
			} else if (band_160 &&
				   op->chan_width == IEEE80211_VHT_CHANWIDTH_160MHZ &&
				   op->center_freq_seg0_idx) {
				struct cfg80211_chan_def c160 = chandef;

				c160.width = NL80211_CHAN_WIDTH_160;
				c160.center_freq1 = ieee80211_channel_to_frequency(
					op->center_freq_seg0_idx, NL80211_BAND_5GHZ);
				if (cfg80211_chandef_valid(&c160) &&
				    cfg80211_chandef_usable(wiphy, &c160, IEEE80211_CHAN_DISABLED))
					chandef = c160;
			}
		}

		if (!cfg80211_chandef_valid(&chandef) ||
		    !cfg80211_chandef_usable(wiphy, &chandef, IEEE80211_CHAN_DISABLED))
			cfg80211_chandef_create(&chandef, req->bss->channel, NL80211_CHAN_HT20);

		/* Respect active coexisting AP channel width on the same radio */
		has_ap = wave600_radio_any_ap_started(radio);
		if (has_ap && radio->chandef.chan)
			chandef = radio->chandef;

		use_160 = (!is_2g && chandef.width == NL80211_CHAN_WIDTH_160);

		if (ht_enabled && he && he->has_he && !(req->flags & ASSOC_REQ_DISABLE_HE)) {
			const u8 *ap_he = cfg80211_find_ext_ie(WLAN_EID_EXT_HE_CAPABILITY,
							       ies->data, ies->len);

			if (ap_he && ap_he[1] > 1 &&
			    ieee80211_he_capa_size_ok(ap_he + 3, ap_he[1] - 1)) {
				struct ieee80211_he_cap_elem elem = he->he_cap_elem;

				elem.phy_cap_info[0] &=
					~IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_80PLUS80_MHZ_IN_5G;
				if (!use_160)
					elem.phy_cap_info[0] &=
						~IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G;
				elem.phy_cap_info[6] &= ~IEEE80211_HE_PHY_CAP6_PPE_THRESHOLD_PRESENT;
				memcpy(he_data, &elem, sizeof(elem));
				memcpy(he_data + sizeof(elem), &he->he_mcs_nss_supp.rx_mcs_80, 2);
				memcpy(he_data + sizeof(elem) + 2, &he->he_mcs_nss_supp.tx_mcs_80, 2);
				he_data_len = sizeof(elem) + 4;
				if (use_160 &&
				    (elem.phy_cap_info[0] &
				     IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G)) {
					memcpy(he_data + sizeof(elem) + 4,
					       &he->he_mcs_nss_supp.rx_mcs_160, 2);
					memcpy(he_data + sizeof(elem) + 6,
					       &he->he_mcs_nss_supp.tx_mcs_160, 2);
					he_data_len = sizeof(elem) + 8;
				}
				he_enabled = true;
				add_he = !cfg80211_find_ext_ie(WLAN_EID_EXT_HE_CAPABILITY,
							       req->ie, req->ie_len);
			}
		}

		if (vht_enabled && !cfg80211_find_ie(WLAN_EID_VHT_CAPABILITY, req->ie, req->ie_len)) {
			u32 vht_mask = sband->vht_cap.cap;

			if (!use_160)
				vht_mask &= ~(IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_MASK |
					      IEEE80211_VHT_CAP_SHORT_GI_160);
			vht_cap.vht_cap_info = cpu_to_le32(vht_mask);
			vht_cap.supp_mcs = sband->vht_cap.vht_mcs;
			for (cap_idx = 0; cap_idx < sizeof(vht_cap); cap_idx++) {
				u8 *cap = (u8 *)&vht_cap;
				const u8 *mask = (const u8 *)&req->vht_capa_mask;
				const u8 *override = (const u8 *)&req->vht_capa;

				cap[cap_idx] = (cap[cap_idx] & ~mask[cap_idx]) |
					(override[cap_idx] & mask[cap_idx]);
			}
			vht_cap.vht_cap_info &= cpu_to_le32(vht_mask);
			vht_cap.supp_mcs.rx_mcs_map |= cpu_to_le16(0xfff0);
			vht_cap.supp_mcs.tx_mcs_map |= cpu_to_le16(0xfff0);
			add_vht = true;
		}

		if (ht_enabled && !cfg80211_find_ie(WLAN_EID_HT_CAPABILITY, req->ie, req->ie_len)) {
			ht_cap.cap_info = cpu_to_le16((sband->ht_cap.cap |
				IEEE80211_HT_CAP_SM_PS) &
				~(IEEE80211_HT_CAP_SUP_WIDTH_20_40 | IEEE80211_HT_CAP_SGI_40 |
				  IEEE80211_HT_CAP_DSSSCCK40));
			if (chandef.width != NL80211_CHAN_WIDTH_20)
				ht_cap.cap_info |= cpu_to_le16(sband->ht_cap.cap &
					(IEEE80211_HT_CAP_SUP_WIDTH_20_40 | IEEE80211_HT_CAP_SGI_40 |
					 IEEE80211_HT_CAP_DSSSCCK40));
			ht_cap.ampdu_params_info = sband->ht_cap.ampdu_factor |
				(sband->ht_cap.ampdu_density << 2);
			ht_cap.mcs = sband->ht_cap.mcs;
			ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
			for (cap_idx = 0; cap_idx < sizeof(ht_cap); cap_idx++) {
				u8 *cap = (u8 *)&ht_cap;
				const u8 *mask = (const u8 *)&req->ht_capa_mask;
				const u8 *override = (const u8 *)&req->ht_capa;

				cap[cap_idx] = (cap[cap_idx] & ~mask[cap_idx]) |
					(override[cap_idx] & mask[cap_idx]);
			}
			ht_cap.cap_info &= cpu_to_le16(sband->ht_cap.cap | IEEE80211_HT_CAP_SM_PS);
			if (chandef.width == NL80211_CHAN_WIDTH_20)
				ht_cap.cap_info &= cpu_to_le16(~(IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
					IEEE80211_HT_CAP_SGI_40 | IEEE80211_HT_CAP_DSSSCCK40));
			for (cap_idx = 0; cap_idx < sizeof(ht_cap.mcs.rx_mask); cap_idx++)
				ht_cap.mcs.rx_mask[cap_idx] &= sband->ht_cap.mcs.rx_mask[cap_idx];
			add_ht = true;
		}
	}
	rcu_read_unlock();

	len = (is_reassoc ? offsetof(struct ieee80211_mgmt, u.reassoc_req.variable) :
			    offsetof(struct ieee80211_mgmt, u.assoc_req.variable)) +
	      2 + ssid_len + 10 + req->ie_len +
	      (add_ht ? 2 + sizeof(ht_cap) : 0) +
	      (add_vht ? 2 + sizeof(vht_cap) : 0) +
	      (add_he ? 3 + he_data_len : 0) +
	      (add_wmm ? sizeof(wmm_info) : 0) +
	      (is_2g ? 2 + sizeof(ext_rates_2g) : 0);
	if (len > WAVE600_DMA_MGMT_BUF_SIZE)
		return -EMSGSIZE;

	frame = kzalloc(len, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;

	frame->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT |
		(is_reassoc ? IEEE80211_STYPE_REASSOC_REQ : IEEE80211_STYPE_ASSOC_REQ));
	ether_addr_copy(frame->da, req->bss->bssid);
	ether_addr_copy(frame->sa, ndev->dev_addr);
	ether_addr_copy(frame->bssid, req->bss->bssid);

	vap->is_secure = (req->crypto.n_ciphers_pairwise > 0);
	vap->sta_use_mfp = req->use_mfp;
	vap->sta_ht_enabled = ht_enabled;
	vap->sta_vht_enabled = vht_enabled;
	vap->sta_he_enabled = he_enabled;

	{
		__le16 capab = cpu_to_le16(WLAN_CAPABILITY_ESS |
					   WLAN_CAPABILITY_SHORT_SLOT_TIME |
					   (vap->is_secure ? WLAN_CAPABILITY_PRIVACY : 0));

		if (is_reassoc) {
			frame->u.reassoc_req.capab_info = capab;
			frame->u.reassoc_req.listen_interval = cpu_to_le16(1);
			ether_addr_copy(frame->u.reassoc_req.current_ap, req->prev_bssid);
			pos = frame->u.reassoc_req.variable;
		} else {
			frame->u.assoc_req.capab_info = capab;
			frame->u.assoc_req.listen_interval = cpu_to_le16(1);
			pos = frame->u.assoc_req.variable;
		}
	}

	*pos++ = WLAN_EID_SSID;
	*pos++ = ssid_len;
	if (ssid_len) {
		memcpy(pos, ssid_buf, ssid_len);
		pos += ssid_len;
	}
	*pos++ = WLAN_EID_SUPP_RATES;
	*pos++ = 8;
	memcpy(pos, is_2g ? rates_2g : rates_5g, 8);
	pos += 8;
	if (is_2g) {
		*pos++ = WLAN_EID_EXT_SUPP_RATES;
		*pos++ = sizeof(ext_rates_2g);
		memcpy(pos, ext_rates_2g, sizeof(ext_rates_2g));
		pos += sizeof(ext_rates_2g);
	}
	if (req->ie && req->ie_len) {
		memcpy(pos, req->ie, req->ie_len);
		pos += req->ie_len;
	}
	if (add_ht) {
		*pos++ = WLAN_EID_HT_CAPABILITY;
		*pos++ = sizeof(ht_cap);
		memcpy(pos, &ht_cap, sizeof(ht_cap));
		pos += sizeof(ht_cap);
	}
	if (add_vht) {
		*pos++ = WLAN_EID_VHT_CAPABILITY;
		*pos++ = sizeof(vht_cap);
		memcpy(pos, &vht_cap, sizeof(vht_cap));
		pos += sizeof(vht_cap);
	}
	if (add_he) {
		*pos++ = WLAN_EID_EXTENSION;
		*pos++ = (u8)(1 + he_data_len);
		*pos++ = WLAN_EID_EXT_HE_CAPABILITY;
		memcpy(pos, he_data, he_data_len);
		pos += he_data_len;
	}
	if (add_wmm)
		memcpy(pos, wmm_info, sizeof(wmm_info));

	mutex_lock(&radio->vap_lock);
	if (!wave600_radio_any_ap_started(radio)) {
		ret = wave600_chandef_to_params(radio, &chandef, &chan_num, &width,
						&low_chan, &primary_idx);
		if (!ret)
			ret = wave600_send_set_chan(radio, low_chan, width, primary_idx,
						    W600_SWITCH_TYPE_NORMAL, 0);
		if (ret) {
			mutex_unlock(&radio->vap_lock);
			kfree(frame);
			return ret;
		}
		radio->ap_channel = chan_num;
		radio->ap_width = width;
		radio->ap_freq = chandef.chan->center_freq;
		radio->ap_low_chan = low_chan;
		radio->ap_primary_idx = primary_idx;
		radio->last_switch_type = W600_SWITCH_TYPE_NORMAL;
		radio->chandef = chandef;
		dev_info(wdev->dev,
			 "Radio %u VAP %u STA channel: primary=%u width=%u center=%u HT=%u VHT=%u HE=%u\n",
			 radio->radio_idx, vap->vap_id, chan_num, width,
			 chandef.center_freq1, ht_enabled, vht_enabled, he_enabled);
	}
	mutex_unlock(&radio->vap_lock);

	cfg80211_ref_bss(wiphy, req->bss);
	vap->assoc_bss = req->bss;
	wiphy_delayed_work_queue(wiphy, &vap->assoc_timeout_work, msecs_to_jiffies(5000));
	ret = wave600_dma_mgmt_tx(vap, (const u8 *)frame, len);
	kfree(frame);
	if (ret) {
		wiphy_delayed_work_cancel(wiphy, &vap->assoc_timeout_work);
		vap->assoc_bss = NULL;
		cfg80211_put_bss(wiphy, req->bss);
	}
	return ret;
}

static int wave600_sta_send_deauth_disassoc(struct wiphy *wiphy,
					    struct net_device *ndev,
					    u16 stype, const u8 *bssid,
					    u16 reason_code,
					    const u8 *ie, size_t ie_len,
					    bool local_state_change)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct ieee80211_mgmt *frame;
	size_t len;

	if (!vap || !wave600_vap_is_sta(vap) || !bssid)
		return -EINVAL;

	wiphy_delayed_work_cancel(wiphy, &vap->auth_timeout_work);
	vap->auth_pending = false;
	if (vap->assoc_bss)
		wave600_sta_abort_assoc_locked(vap, false);

	len = offsetof(struct ieee80211_mgmt, u.deauth) +
	      sizeof(frame->u.deauth) + ie_len;
	if (len > WAVE600_DMA_MGMT_BUF_SIZE)
		return -EMSGSIZE;

	frame = kzalloc(len, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;

	frame->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT | stype);
	ether_addr_copy(frame->da, bssid);
	ether_addr_copy(frame->sa, ndev->dev_addr);
	ether_addr_copy(frame->bssid, bssid);
	frame->u.deauth.reason_code = cpu_to_le16(reason_code);
	if (ie && ie_len)
		memcpy((u8 *)&frame->u.deauth + sizeof(frame->u.deauth), ie, ie_len);

	if (!local_state_change && wave600_vap_sta_active(vap))
		wave600_dma_mgmt_tx(vap, (const u8 *)frame, len);

	wave600_vap_sta_disconnect(vap);
	cfg80211_tx_mlme_mgmt(ndev, (const u8 *)frame, len, false);
	kfree(frame);
	return 0;
}

static int wave600_cfg80211_deauth(struct wiphy *wiphy, struct net_device *ndev,
				   struct cfg80211_deauth_request *req)
{
	if (!req)
		return -EINVAL;

	return wave600_sta_send_deauth_disassoc(wiphy, ndev, IEEE80211_STYPE_DEAUTH,
						req->bssid, req->reason_code,
						req->ie, req->ie_len,
						req->local_state_change);
}

static int wave600_cfg80211_disassoc(struct wiphy *wiphy, struct net_device *ndev,
				     struct cfg80211_disassoc_request *req)
{
	if (!req)
		return -EINVAL;

	return wave600_sta_send_deauth_disassoc(wiphy, ndev, IEEE80211_STYPE_DISASSOC,
						req->ap_addr, req->reason_code,
						req->ie, req->ie_len,
						req->local_state_change);
}

static int wave600_cfg80211_change_virt_intf(struct wiphy *wiphy,
					     struct net_device *ndev,
					     enum nl80211_iftype type,
					     struct vif_params *params)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);
	int i, new_id = -1;
	bool iftype_same;
	bool new_4addr;

	dev_info(wiphy_dev(wiphy), "cfg80211 op: change_virtual_intf (ndev %s -> type %d)\n",
		 ndev->name, type);

	if (type != NL80211_IFTYPE_AP && type != NL80211_IFTYPE_STATION) {
		dev_info(wiphy_dev(wiphy), "change_virtual_intf: type %d not supported\n",
			 type);
		return -EOPNOTSUPP;
	}

	if (!vap)
		return -ENODEV;

	if (params && params->use_4addr > 0 && type != NL80211_IFTYPE_STATION)
		return -EOPNOTSUPP;

	iftype_same = ndev->ieee80211_ptr && ndev->ieee80211_ptr->iftype == type;
	new_4addr = (params && params->use_4addr >= 0) ? (params->use_4addr > 0) : vap->use_4addr;
	if (type != NL80211_IFTYPE_STATION)
		new_4addr = false;

	if (iftype_same && new_4addr == vap->use_4addr)
		return 0;

	if (vap->ap_started || vap->vap_added)
		return -EBUSY;

	mutex_lock(&radio->vap_lock);
	if (!iftype_same && type == NL80211_IFTYPE_STATION && vap->vap_id == 0) {
		/* Keep VAP 0 reserved for master AP; re-slot STA to highest free slot (7..1). */
		for (i = WAVE600_MAX_VAPS_PER_RADIO - 1; i >= 1; i--) {
			if (!radio->vaps[i]) {
				new_id = i;
				break;
			}
		}
		if (new_id < 0) {
			mutex_unlock(&radio->vap_lock);
			return -ENOSPC;
		}
		radio->vaps[vap->vap_id] = NULL;
		vap->vap_id = (u8)new_id;
		radio->vaps[new_id] = vap;
	} else if (!iftype_same && type == NL80211_IFTYPE_AP && vap->vap_id != 0 && !radio->vaps[0]) {
		radio->vaps[vap->vap_id] = NULL;
		vap->vap_id = 0;
		radio->vaps[0] = vap;
	}
	vap->use_4addr = new_4addr;
	if (ndev->ieee80211_ptr) {
		ndev->ieee80211_ptr->iftype = type;
		ndev->ieee80211_ptr->use_4addr = new_4addr;
	}
	mutex_unlock(&radio->vap_lock);
	return 0;
}

static int wave600_cfg80211_mgmt_tx(struct wiphy *wiphy,
				    struct wireless_dev *wdev_net,
				    struct cfg80211_mgmt_tx_params *params,
				    u64 *cookie)
{
	struct wave600_vap *vap = wave600_wdev_to_vap(wdev_net);
	int ret;

	if (!vap || !params || !params->buf || !params->len)
		return -EINVAL;

	*cookie = ++vap->mgmt_tx_cookie;

	if (!vap->ap_started && !wave600_vap_sta_active(vap)) {
		cfg80211_mgmt_tx_status(wdev_net, *cookie, params->buf, params->len, false, GFP_KERNEL);
		return 0;
	}

	ret = wave600_dma_mgmt_tx(vap, params->buf, params->len);
	if (ret)
		return ret;

	cfg80211_mgmt_tx_status(wdev_net, *cookie, params->buf, params->len, true, GFP_KERNEL);
	return 0;
}

static int wave600_cfg80211_mgmt_tx_cancel_wait(struct wiphy *wiphy,
						struct wireless_dev *wdev_net,
						u64 cookie)
{
	return 0;
}

static int wave600_cfg80211_add_key(struct wiphy *wiphy,
				    struct net_device *ndev,
				    int link_id,
				    u8 key_index,
				    bool pairwise,
				    const u8 *mac_addr,
				    struct key_params *params)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev = radio->wdev;
	struct wave600_umi_set_key req;
	struct wave600_umi_set_key cfm;
	u16 u16_cipher;
	u16 sid;
	u16 key_type;
	int ret;

	if (!vap)
		return -ENODEV;

	if (!params || !params->key || params->key_len == 0 ||
	    params->key_len > WAVE600_UMI_RSN_TK_LEN)
		return -EINVAL;

	switch (params->cipher) {
	case WLAN_CIPHER_SUITE_CCMP:
		u16_cipher = WAVE600_UMI_CIPHER_SUITE_CCMP;
		break;
	case WLAN_CIPHER_SUITE_TKIP:
		u16_cipher = WAVE600_UMI_CIPHER_SUITE_TKIP;
		break;
	case WLAN_CIPHER_SUITE_GCMP:
		u16_cipher = WAVE600_UMI_CIPHER_SUITE_GCMP128;
		break;
	case WLAN_CIPHER_SUITE_GCMP_256:
		u16_cipher = WAVE600_UMI_CIPHER_SUITE_GCMP256;
		break;
	case WLAN_CIPHER_SUITE_AES_CMAC:
		u16_cipher = WAVE600_UMI_CIPHER_SUITE_BIP;
		break;
	default:
		dev_warn(wdev->dev, "Radio %u add_key: unsupported cipher 0x%08x\n",
			 radio->radio_idx, params->cipher);
		return -EOPNOTSUPP;
	}

	/*
	 * Firmware key table holds only indices 0..3 (MIB_WEP_N_DEFAULT_KEYS = 4).
	 * IGTK keys (indices 4/5 for AES-CMAC/BIP) must not be sent to FW,
	 * otherwise FW asserts in UM_MAN_SET_KEY_REQ. Accept in cfg80211 as in
	 * vendor wave_radio_key_add() / mac80211.c.
	 */
	if (key_index >= WAVE600_MAX_HW_KEY_INDEX) {
		dev_dbg(wdev->dev, "Radio %u add_key: key_idx=%u >= %u ignored by FW\n",
			radio->radio_idx, key_index, WAVE600_MAX_HW_KEY_INDEX);
		return 0;
	}

	if (pairwise && mac_addr) {
		int sta_sid = wave600_vap_find_sid(vap, mac_addr);
		if (sta_sid < 0) {
			dev_warn(wdev->dev, "Radio %u VAP %u add_key: station %pM not found\n",
				 radio->radio_idx, vap->vap_id, mac_addr);
			return -ENOENT;
		}
		sid = (u16)sta_sid;
		key_type = WAVE600_UMI_RSN_PAIRWISE_KEY;
		dev_dbg(wdev->dev, "Radio %u VAP %u add_key (PAIRWISE): STA %pM sid=%u key_idx=%u cipher=0x%04x len=%u\n",
			radio->radio_idx, vap->vap_id, mac_addr, sid, key_index, u16_cipher, params->key_len);
	} else {
		/* Vendor core.c:12912 uses UMI_RSN_GROUP_KEY for both GTK and IGTK/BIP in SET_KEY */
		sid = WAVE600_BCAST_DEST_SID;
		key_type = WAVE600_UMI_RSN_GROUP_KEY;
		if (params->cipher != WLAN_CIPHER_SUITE_AES_CMAC)
			vap->is_secure = true;
		dev_dbg(wdev->dev, "Radio %u VAP %u add_key (%s): bcast sid=0x%04x key_idx=%u cipher=0x%04x len=%u\n",
			radio->radio_idx, vap->vap_id,
			params->cipher == WLAN_CIPHER_SUITE_AES_CMAC ? "IGTK/BIP" : "GROUP",
			sid, key_index, u16_cipher, params->key_len);
	}

	memset(&req, 0, sizeof(req));
	req.sid = cpu_to_le16(sid);
	req.key_type = cpu_to_le16(key_type);
	req.cipher_suite = cpu_to_le16(u16_cipher);
	req.key_index = cpu_to_le16(key_index);

	if (params->seq && params->seq_len > 0) {
		size_t seq_len = min_t(size_t, params->seq_len, sizeof(req.rx_seq_num));
		memcpy(req.rx_seq_num, params->seq, seq_len);
	}

	req.tx_seq_num[0] = 1;

	memcpy(req.tk, params->key, min_t(size_t, params->key_len, sizeof(req.tk)));

	ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
				    WAVE600_UM_MAN_SET_KEY_REQ,
				    WAVE600_MC_MAN_SET_KEY_CFM,
				    &req, sizeof(req),
				    &cfm, sizeof(cfm), 2000,
				    vap->vap_id);
	if (ret) {
		dev_warn(wdev->dev, "Radio %u SET_KEY IPC failed: %d\n", radio->radio_idx, ret);
		return ret;
	}

	if (cfm.status) {
		dev_warn(wdev->dev, "Radio %u SET_KEY rejected by FW: status=%u\n",
			 radio->radio_idx, le16_to_cpu(cfm.status));
		return -EIO;
	}

	if (!pairwise && key_index < ARRAY_SIZE(vap->group_keys)) {
		vap->group_keys[key_index].valid = true;
		vap->group_keys[key_index].req = req;
	}

	dev_dbg(wdev->dev, "Radio %u SET_KEY confirmed: sid=0x%04x key_type=%u key_idx=%u\n",
		radio->radio_idx, sid, key_type, key_index);

	return 0;
}

static int wave600_cfg80211_del_key(struct wiphy *wiphy,
				    struct net_device *ndev,
				    int link_id,
				    u8 key_index,
				    bool pairwise,
				    const u8 *mac_addr)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);
	struct wave600_radio *radio = vap ? vap->radio : wave600_wiphy_to_radio(wiphy);

	if (!pairwise && vap && key_index < ARRAY_SIZE(vap->group_keys)) {
		vap->group_keys[key_index].valid = false;
		if (vap->has_default_group_key && vap->default_group_key_idx == key_index)
			vap->has_default_group_key = false;
	}

	dev_dbg(radio->wdev->dev, "Radio %u del_key: key_idx=%u pairwise=%d\n",
		radio->radio_idx, key_index, pairwise);
	return 0;
}

static int wave600_set_default_key_idx(struct wave600_vap *vap,
				       u16 key_type, u8 key_index)
{
	struct wave600_radio *radio = vap->radio;
	struct wave600_dev *wdev = radio->wdev;
	struct wave600_umi_default_key_index req;
	struct wave600_umi_default_key_index cfm;
	int ret;

	memset(&req, 0, sizeof(req));
	req.sid = cpu_to_le16(WAVE600_BCAST_DEST_SID);
	req.key_type = cpu_to_le16(key_type);
	req.key_index = cpu_to_le16(key_index);

	ret = wave600_ipc_cmd_radio(wdev, radio->radio_idx,
				    WAVE600_UM_MAN_SET_DEFAULT_KEY_INDEX_REQ,
				    WAVE600_MC_MAN_SET_DEFAULT_KEY_INDEX_CFM,
				    &req, sizeof(req),
				    &cfm, sizeof(cfm), 2000,
				    vap->vap_id);
	if (ret) {
		dev_warn(wdev->dev,
			 "Radio %u VAP %u SET_DEFAULT_KEY (type %u idx %u) IPC failed: %d\n",
			 radio->radio_idx, vap->vap_id, key_type, key_index, ret);
		return ret;
	}

	if (cfm.status) {
		dev_warn(wdev->dev,
			 "Radio %u VAP %u SET_DEFAULT_KEY (type %u idx %u) rejected by FW: status=%u\n",
			 radio->radio_idx, vap->vap_id, key_type, key_index,
			 le16_to_cpu(cfm.status));
		return -EIO;
	}

	return 0;
}

static int wave600_cfg80211_set_default_key(struct wiphy *wiphy,
					    struct net_device *ndev,
					    int link_id,
					    u8 key_index,
					    bool unicast,
					    bool multicast)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);

	if (!vap)
		return -ENODEV;

	dev_dbg(vap->radio->wdev->dev, "Radio %u VAP %u set_default_key: key_idx=%u unicast=%d multicast=%d\n",
		vap->radio->radio_idx, vap->vap_id, key_index, unicast, multicast);

	{
		int ret = wave600_set_default_key_idx(vap, WAVE600_UMI_RSN_GROUP_KEY, key_index);

		if (!ret) {
			vap->has_default_group_key = true;
			vap->default_group_key_idx = key_index;
		}
		return ret;
	}
}

static int wave600_cfg80211_set_default_mgmt_key(struct wiphy *wiphy,
						 struct net_device *ndev,
						 int link_id,
						 u8 key_index)
{
	struct wave600_vap *vap = wave600_ndev_to_vap(ndev);

	if (!vap)
		return -ENODEV;

	if (key_index >= WAVE600_MAX_HW_KEY_INDEX) {
		dev_dbg(vap->radio->wdev->dev,
			"Radio %u VAP %u set_default_mgmt_key: key_idx=%u >= %u ignored by FW\n",
			vap->radio->radio_idx, vap->vap_id, key_index, WAVE600_MAX_HW_KEY_INDEX);
		return 0;
	}

	dev_dbg(vap->radio->wdev->dev, "Radio %u VAP %u set_default_mgmt_key: key_idx=%u\n",
		vap->radio->radio_idx, vap->vap_id, key_index);

	return wave600_set_default_key_idx(vap, WAVE600_UMI_RSN_MGMT_GROUP_KEY, key_index);
}

static int wave600_cfg80211_get_txpower(struct wiphy *wiphy,
					struct wireless_dev *wdev,
					int *dbm)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);

	if (radio->tx_power_dbm > 0)
		*dbm = radio->tx_power_dbm;
	else
		*dbm = (radio->radio_idx == 0) ? 20 : 23;

	return 0;
}

static int wave600_cfg80211_set_txpower(struct wiphy *wiphy,
					struct wireless_dev *wdev,
					enum nl80211_tx_power_setting type,
					int mbm)
{
	struct wave600_radio *radio = wave600_wiphy_to_radio(wiphy);
	struct wave600_dev *wdev_dev = radio->wdev;
	int max_dbm = (radio->radio_idx == 0) ? 20 : 23;
	int old_dbm;

	mutex_lock(&radio->vap_lock);

	old_dbm = radio->tx_power_dbm;
	if (type == NL80211_TX_POWER_AUTOMATIC) {
		radio->tx_power_dbm = max_dbm;
	} else if (type == NL80211_TX_POWER_LIMITED || type == NL80211_TX_POWER_FIXED) {
		radio->tx_power_dbm = clamp(mbm / 100, 1, max_dbm);
	}

	if (radio->tx_power_dbm != old_dbm &&
	    wdev_dev->state == W600_STATE_RUNNING &&
	    !atomic_read(&wdev_dev->in_recovery) &&
	    !radio->cac_in_progress &&
	    wave600_radio_any_ap_started(radio)) {
		/*
		 * Vendor core.c:6324: Setting TX power limit is disabled while
		 * connected STAs exist (sending UM_MAN_SET_POWER_LIMIT_REQ on
		 * an active radio with associated STAs triggers a firmware
		 * assertion on LM1).
		 */
		if (wave600_radio_total_stations(radio) > 0) {
			dev_dbg(wdev_dev->dev,
				"Radio %u set_txpower: deferring SET_POWER_LIMIT while %u STAs connected\n",
				radio->radio_idx, wave600_radio_total_stations(radio));
		} else {
			/*
			 * Live path: SET_POWER_LIMIT (0x045F) with offset in dBm —
			 * the vendor way to change TX power on an active radio.
			 * SET_TPC_CONFIG on a beaconing radio crashes the LM core,
			 * so the full TPC reload with the new clamp is deferred to
			 * the next start_ap.
			 */
			u8 off = (radio->tx_power_dbm > 0) ?
				 (u8)(max_dbm - radio->tx_power_dbm) : 0;

			wave600_send_power_limit_offset_radio(radio, off);
		}
	}

	mutex_unlock(&radio->vap_lock);
	return 0;
}

static const struct ieee80211_txrx_stypes wave600_mgmt_stypes[NUM_NL80211_IFTYPES] = {
	[NL80211_IFTYPE_AP] = {
		.tx = 0xffff,
		.rx = BIT(IEEE80211_STYPE_ASSOC_REQ >> 4) |
		      BIT(IEEE80211_STYPE_REASSOC_REQ >> 4) |
		      BIT(IEEE80211_STYPE_PROBE_REQ >> 4) |
		      BIT(IEEE80211_STYPE_DISASSOC >> 4) |
		      BIT(IEEE80211_STYPE_AUTH >> 4) |
		      BIT(IEEE80211_STYPE_DEAUTH >> 4) |
		      BIT(IEEE80211_STYPE_ACTION >> 4),
	},
	[NL80211_IFTYPE_STATION] = {
		.tx = 0xffff,
		.rx = BIT(IEEE80211_STYPE_ASSOC_RESP >> 4) |
		      BIT(IEEE80211_STYPE_REASSOC_RESP >> 4) |
		      BIT(IEEE80211_STYPE_PROBE_RESP >> 4) |
		      BIT(IEEE80211_STYPE_BEACON >> 4) |
		      BIT(IEEE80211_STYPE_DISASSOC >> 4) |
		      BIT(IEEE80211_STYPE_AUTH >> 4) |
		      BIT(IEEE80211_STYPE_DEAUTH >> 4) |
		      BIT(IEEE80211_STYPE_ACTION >> 4),
	},
};

static const struct cfg80211_ops wave600_cfg80211_ops = {
	.add_virtual_intf = wave600_cfg80211_add_virt_intf,
	.del_virtual_intf = wave600_cfg80211_del_virt_intf,
	.change_virtual_intf = wave600_cfg80211_change_virt_intf,
	.start_ap = wave600_cfg80211_start_ap,
	.stop_ap = wave600_cfg80211_stop_ap,
	.scan = wave600_cfg80211_scan,
	.abort_scan = wave600_cfg80211_abort_scan_op,
	.get_channel = wave600_cfg80211_get_channel,
	.change_beacon = wave600_cfg80211_change_beacon,
	.set_monitor_channel = wave600_cfg80211_set_channel,
	.channel_switch = wave600_cfg80211_channel_switch,
	.start_radar_detection = wave600_cfg80211_start_radar_detection,
	.end_cac = wave600_cfg80211_end_cac,
	.mgmt_tx = wave600_cfg80211_mgmt_tx,
	.mgmt_tx_cancel_wait = wave600_cfg80211_mgmt_tx_cancel_wait,
	.add_station = wave600_cfg80211_add_station,
	.del_station = wave600_cfg80211_del_station,
	.change_station = wave600_cfg80211_change_station,
	.get_station = wave600_cfg80211_get_station,
	.dump_station = wave600_cfg80211_dump_station,
	.add_key = wave600_cfg80211_add_key,
	.del_key = wave600_cfg80211_del_key,
	.set_default_key = wave600_cfg80211_set_default_key,
	.set_default_mgmt_key = wave600_cfg80211_set_default_mgmt_key,
	.auth = wave600_cfg80211_auth,
	.assoc = wave600_cfg80211_assoc,
	.deauth = wave600_cfg80211_deauth,
	.disassoc = wave600_cfg80211_disassoc,
	.get_tx_power = wave600_cfg80211_get_txpower,
	.set_tx_power = wave600_cfg80211_set_txpower,
};

/* ------------------------------------------------------------------ */
/* Wiphy registration & 802.11ax (HE) Capabilities                    */
/* ------------------------------------------------------------------ */

static const struct ieee80211_sband_iftype_data wave600_iftype_data_2g[] = {
	{
		.types_mask = BIT(NL80211_IFTYPE_AP) | BIT(NL80211_IFTYPE_STATION),
		.he_cap = {
			.has_he = true,
			.he_cap_elem = {
				.mac_cap_info = {
					[0] = IEEE80211_HE_MAC_CAP0_HTC_HE,
					[1] = IEEE80211_HE_MAC_CAP1_MULTI_TID_AGG_RX_QOS_8,
					[2] = IEEE80211_HE_MAC_CAP2_ALL_ACK |
					      IEEE80211_HE_MAC_CAP2_BSR |
					      IEEE80211_HE_MAC_CAP2_ACK_EN,
					[3] = IEEE80211_HE_MAC_CAP3_OMI_CONTROL |
					      IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_EXT_2,
					[4] = IEEE80211_HE_MAC_CAP4_AMSDU_IN_AMPDU |
					      IEEE80211_HE_MAC_CAP4_BQR |
					      IEEE80211_HE_MAC_CAP4_MULTI_TID_AGG_TX_QOS_B39,
					[5] = IEEE80211_HE_MAC_CAP5_MULTI_TID_AGG_TX_QOS_B40 |
					      IEEE80211_HE_MAC_CAP5_OM_CTRL_UL_MU_DATA_DIS_RX,
				},
				.phy_cap_info = {
					[0] = IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G,
					[1] = IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD |
					      IEEE80211_HE_PHY_CAP1_HE_LTF_AND_GI_FOR_HE_PPDUS_0_8US,
					[2] = IEEE80211_HE_PHY_CAP2_STBC_TX_UNDER_80MHZ |
					      IEEE80211_HE_PHY_CAP2_STBC_RX_UNDER_80MHZ,
					[6] = IEEE80211_HE_PHY_CAP6_PARTIAL_BW_EXT_RANGE,
				},
			},
			.he_mcs_nss_supp = {
				.rx_mcs_80 = cpu_to_le16(0xfffa),
				.tx_mcs_80 = cpu_to_le16(0xfffa),
				.rx_mcs_160 = cpu_to_le16(0xffff),
				.tx_mcs_160 = cpu_to_le16(0xffff),
				.rx_mcs_80p80 = cpu_to_le16(0xffff),
				.tx_mcs_80p80 = cpu_to_le16(0xffff),
			},
		},
	},
};

static const struct ieee80211_sband_iftype_data wave600_iftype_data_5g[] = {
	{
		.types_mask = BIT(NL80211_IFTYPE_AP) | BIT(NL80211_IFTYPE_STATION),
		.he_cap = {
			.has_he = true,
			.he_cap_elem = {
				.mac_cap_info = {
					[0] = IEEE80211_HE_MAC_CAP0_HTC_HE,
					[1] = IEEE80211_HE_MAC_CAP1_MULTI_TID_AGG_RX_QOS_8,
					[2] = IEEE80211_HE_MAC_CAP2_ALL_ACK |
					      IEEE80211_HE_MAC_CAP2_BSR |
					      IEEE80211_HE_MAC_CAP2_ACK_EN,
					[3] = IEEE80211_HE_MAC_CAP3_OMI_CONTROL |
					      IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_EXT_2,
					[4] = IEEE80211_HE_MAC_CAP4_AMSDU_IN_AMPDU |
					      IEEE80211_HE_MAC_CAP4_BQR |
					      IEEE80211_HE_MAC_CAP4_MULTI_TID_AGG_TX_QOS_B39,
					[5] = IEEE80211_HE_MAC_CAP5_MULTI_TID_AGG_TX_QOS_B40 |
					      IEEE80211_HE_MAC_CAP5_OM_CTRL_UL_MU_DATA_DIS_RX,
				},
				.phy_cap_info = {
					[0] = IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G |
					      IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G,
					[1] = IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD |
					      IEEE80211_HE_PHY_CAP1_HE_LTF_AND_GI_FOR_HE_PPDUS_0_8US,
					[2] = IEEE80211_HE_PHY_CAP2_STBC_TX_UNDER_80MHZ |
					      IEEE80211_HE_PHY_CAP2_STBC_RX_UNDER_80MHZ,
					[6] = IEEE80211_HE_PHY_CAP6_PARTIAL_BW_EXT_RANGE,
				},
			},
			.he_mcs_nss_supp = {
				.rx_mcs_80 = cpu_to_le16(0xfffa),
				.tx_mcs_80 = cpu_to_le16(0xfffa),
				.rx_mcs_160 = cpu_to_le16(0xfffa),
				.tx_mcs_160 = cpu_to_le16(0xfffa),
				.rx_mcs_80p80 = cpu_to_le16(0xffff),
				.tx_mcs_80p80 = cpu_to_le16(0xffff),
			},
		},
	},
};

static void wave600_setup_band_2g(struct ieee80211_supported_band *band)
{
	static const struct ieee80211_channel channels_2g[] = {
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2412, .hw_value = 1, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2417, .hw_value = 2, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2422, .hw_value = 3, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2427, .hw_value = 4, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2432, .hw_value = 5, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2437, .hw_value = 6, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2442, .hw_value = 7, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2447, .hw_value = 8, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2452, .hw_value = 9, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2457, .hw_value = 10, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2462, .hw_value = 11, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2467, .hw_value = 12, .max_power = 20, .max_antenna_gain = 0 },
		{ .band = NL80211_BAND_2GHZ, .center_freq = 2472, .hw_value = 13, .max_power = 20, .max_antenna_gain = 0 },
	};

	memcpy(band->channels, channels_2g, sizeof(channels_2g));
	band->n_channels = ARRAY_SIZE(channels_2g);
}

static void wave600_setup_band_5g(struct ieee80211_supported_band *band)
{
	static const struct ieee80211_channel channels_5g[] = {
		/* UNII-1: Non-DFS indoor channels */
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5180, .hw_value = 36, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5200, .hw_value = 40, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5220, .hw_value = 44, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5240, .hw_value = 48, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },

		/* UNII-2A: DFS channels (Radar detection required) */
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5260, .hw_value = 52, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5280, .hw_value = 56, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5300, .hw_value = 60, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5320, .hw_value = 64, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },

		/* UNII-2C: DFS channels (Radar detection required) */
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5500, .hw_value = 100, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5520, .hw_value = 104, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5540, .hw_value = 108, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5560, .hw_value = 112, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5580, .hw_value = 116, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5600, .hw_value = 120, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5620, .hw_value = 124, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5640, .hw_value = 128, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5660, .hw_value = 132, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5680, .hw_value = 136, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5700, .hw_value = 140, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5720, .hw_value = 144, .max_power = 23, .max_antenna_gain = 0, .flags = IEEE80211_CHAN_RADAR },

		/* UNII-3: Non-DFS channels */
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5745, .hw_value = 149, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5765, .hw_value = 153, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5785, .hw_value = 157, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5805, .hw_value = 161, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
		{ .band = NL80211_BAND_5GHZ, .center_freq = 5825, .hw_value = 165, .max_power = 23, .max_antenna_gain = 0, .flags = 0 },
	};

	memcpy(band->channels, channels_5g, sizeof(channels_5g));
	band->n_channels = ARRAY_SIZE(channels_5g);
}

/* ------------------------------------------------------------------ */
/* Handler-liveness diagnostic (one-shot, end of probe)               */
/* ------------------------------------------------------------------ */

void wave600_diag_handlers_probe(struct wave600_dev *wdev)
{
	struct wave600_mac_version ver;
	u8 req[sizeof(ver)];
	int ret;
	int i;
	bool nonzero = false;

	/* Positive control: GET_MAC_VERSION (read-only) */
	memset(req, 0, sizeof(req));
	memset(&ver, 0, sizeof(ver));
	ret = wave600_ipc_cmd(wdev, WAVE600_UM_MAN_GET_MAC_VERSION_REQ,
			      WAVE600_MC_MAN_GET_MAC_VERSION_CFM,
			      req, sizeof(req), &ver, sizeof(ver), 5000);
	if (ret) {
		dev_info(wdev->dev, "diag: GET_MAC_VERSION send failed: %d\n", ret);
	} else {
		for (i = 0; i < sizeof(ver.ver); i++) {
			if (ver.ver[i])
				nonzero = true;
		}
		dev_info(wdev->dev, "diag: GET_MAC_VERSION cfm: length=%u head=%16ph\n",
			 ver.length, &ver);
		if (nonzero) {
			dev_info(wdev->dev, "diag: GET_MAC_VERSION returned real FW content: '%.*s'\n",
				 (int)sizeof(ver.ver), ver.ver);
			dev_info(wdev->dev, "diag: VERDICT: handler set is ALLOCATED (FW computes response content)\n");
		} else {
			dev_info(wdev->dev, "diag: GET_MAC_VERSION cfm payload is ALL ZERO\n");
			dev_info(wdev->dev, "diag: VERDICT: pseudo-ACK suspected (no handler content in cfm)\n");
		}
	}
}

/* ------------------------------------------------------------------ */
/* DBDC Radio Registration                                            */
/* ------------------------------------------------------------------ */

static const u8 wlan_macs[2][ETH_ALEN] = {
	{ 0x02, 0x50, 0x43, 0x00, 0x00, 0x01 }, /* wlan0: 2.4 GHz */
	{ 0x02, 0x50, 0x43, 0x00, 0x00, 0x02 }, /* wlan1: 5 GHz */
};

static const u32 wave600_cipher_suites[] = {
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_GCMP,
	WLAN_CIPHER_SUITE_GCMP_256,
	WLAN_CIPHER_SUITE_AES_CMAC,
};

static const u8 wave600_ext_capa_ap[] = {
	[0] = WLAN_EXT_CAPA1_EXT_CHANNEL_SWITCHING,
	[7] = WLAN_EXT_CAPA8_OPMODE_NOTIF,
	[9] = WLAN_EXT_CAPA10_OBSS_NARROW_BW_RU_TOLERANCE_SUPPORT,
};

static const struct ieee80211_iface_limit wave600_if_limits[] = {
	{
		.max = 8,
		.types = BIT(NL80211_IFTYPE_AP) | BIT(NL80211_IFTYPE_STATION),
	},
};

static const struct ieee80211_iface_combination wave600_if_comb_2g[] = {
	{
		.limits = wave600_if_limits,
		.n_limits = ARRAY_SIZE(wave600_if_limits),
		.max_interfaces = 8,
		.num_different_channels = 1,
	},
};

static const struct ieee80211_iface_combination wave600_if_comb_5g[] = {
	{
		.limits = wave600_if_limits,
		.n_limits = ARRAY_SIZE(wave600_if_limits),
		.max_interfaces = 8,
		.num_different_channels = 1,
		.radar_detect_widths = BIT(NL80211_CHAN_WIDTH_20_NOHT) |
				       BIT(NL80211_CHAN_WIDTH_20) |
				       BIT(NL80211_CHAN_WIDTH_40) |
				       BIT(NL80211_CHAN_WIDTH_80) |
				       BIT(NL80211_CHAN_WIDTH_160),
	},
};

static int wave600_radio_init(struct wave600_dev *wdev, u8 radio_idx)
{
	struct wave600_radio *radio = &wdev->radios[radio_idx];
	struct wiphy *wiphy;
	struct ieee80211_supported_band *band;
	struct wave600_vap *vap;
	int ret;

	radio->wdev = wdev;
	radio->radio_idx = radio_idx;
	radio->ep = (radio_idx == 0) ? 1 : 0;
	radio->antenna_mask = (radio_idx == 0) ? 0x05 : 0x0A;
	mutex_init(&radio->vap_lock);
	INIT_DELAYED_WORK(&radio->cac_work, wave600_cac_work);
	INIT_DELAYED_WORK(&radio->scan_work, wave600_scan_work);
	mutex_init(&radio->scan_lock);

	wiphy = wiphy_new(&wave600_cfg80211_ops, sizeof(struct wave600_radio *));
	if (!wiphy)
		return -ENOMEM;

	set_wiphy_dev(wiphy, wdev->dev);
	ether_addr_copy(wiphy->perm_addr, wlan_macs[radio_idx]);
	memset(wiphy->addr_mask, 0, ETH_ALEN);
	wiphy->addr_mask[0] = 0x02;
	wiphy->addr_mask[ETH_ALEN - 1] = 0x07;

	/* priv points back at radio */
	*(struct wave600_radio **)wiphy_priv(wiphy) = radio;
	radio->wiphy = wiphy;

	wiphy->interface_modes = BIT(NL80211_IFTYPE_AP) | BIT(NL80211_IFTYPE_STATION);
	wiphy->flags |= WIPHY_FLAG_REPORTS_OBSS;
	wiphy->features |= NL80211_FEATURE_AP_MODE_CHAN_WIDTH_CHANGE | NL80211_FEATURE_SAE;
	wiphy->extended_capabilities = wave600_ext_capa_ap;
	wiphy->extended_capabilities_mask = wave600_ext_capa_ap;
	wiphy->extended_capabilities_len = sizeof(wave600_ext_capa_ap);
	wiphy->cipher_suites = wave600_cipher_suites;
	wiphy->n_cipher_suites = ARRAY_SIZE(wave600_cipher_suites);
	wiphy->mgmt_stypes = wave600_mgmt_stypes;
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wiphy->reg_notifier = wave600_reg_notifier;
	wiphy->max_scan_ssids = 16;
	wiphy->max_scan_ie_len = 2048;
	strscpy(wiphy->fw_version, wdev->fw_version, sizeof(wiphy->fw_version));

	if (radio_idx == 0) {
		wiphy->iface_combinations = wave600_if_comb_2g;
		wiphy->n_iface_combinations = ARRAY_SIZE(wave600_if_comb_2g);

		/* 2.4 GHz Band Only */
		wiphy->bands[NL80211_BAND_2GHZ] =
			kzalloc(sizeof(*wiphy->bands[NL80211_BAND_2GHZ]), GFP_KERNEL);
		if (!wiphy->bands[NL80211_BAND_2GHZ]) {
			ret = -ENOMEM;
			goto err_wiphy;
		}

		band = wiphy->bands[NL80211_BAND_2GHZ];
		band->channels = kcalloc(13, sizeof(struct ieee80211_channel), GFP_KERNEL);
		band->bitrates = kcalloc(12, sizeof(struct ieee80211_rate), GFP_KERNEL);
		if (!band->channels || !band->bitrates) {
			ret = -ENOMEM;
			goto err_band;
		}
		wave600_setup_band_2g(band);

		{
			static const int rates[] = { 10, 20, 55, 110, 60, 90, 120, 180, 240, 360, 480, 540 };
			static const u32 flags[] = {
				IEEE80211_RATE_SHORT_PREAMBLE | IEEE80211_RATE_MANDATORY_B,
				IEEE80211_RATE_SHORT_PREAMBLE | IEEE80211_RATE_MANDATORY_B,
				IEEE80211_RATE_SHORT_PREAMBLE | IEEE80211_RATE_MANDATORY_B,
				IEEE80211_RATE_SHORT_PREAMBLE | IEEE80211_RATE_MANDATORY_B,
				0, 0, 0, 0, 0, 0, 0, 0
			};
			int i;

			for (i = 0; i < 12; i++) {
				band->bitrates[i].bitrate = rates[i];
				band->bitrates[i].flags = flags[i];
				band->bitrates[i].hw_value = i;
			}
			band->n_bitrates = 12;
		}

		band->ht_cap.ht_supported = true;
		band->ht_cap.cap = IEEE80211_HT_CAP_SGI_20 | IEEE80211_HT_CAP_SGI_40 |
				   IEEE80211_HT_CAP_SUP_WIDTH_20_40 | BIT(8) |
				   IEEE80211_HT_CAP_LDPC_CODING |
				   IEEE80211_HT_CAP_MAX_AMSDU;
		band->ht_cap.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
		band->ht_cap.ampdu_density = IEEE80211_HT_MPDU_DENSITY_NONE;
		memset(&band->ht_cap.mcs, 0, sizeof(band->ht_cap.mcs));
		band->ht_cap.mcs.rx_mask[0] = 0xff; /* MCS 0-7 */
		band->ht_cap.mcs.rx_mask[1] = 0xff; /* MCS 8-15 (2x2 MIMO) */

		ieee80211_set_sband_iftype_data(band, wave600_iftype_data_2g);
	} else {
		wiphy->iface_combinations = wave600_if_comb_5g;
		wiphy->n_iface_combinations = ARRAY_SIZE(wave600_if_comb_5g);

		/* 5 GHz Band Only */
		wiphy->bands[NL80211_BAND_5GHZ] =
			kzalloc(sizeof(*wiphy->bands[NL80211_BAND_5GHZ]), GFP_KERNEL);
		if (!wiphy->bands[NL80211_BAND_5GHZ]) {
			ret = -ENOMEM;
			goto err_wiphy;
		}

		band = wiphy->bands[NL80211_BAND_5GHZ];
		band->channels = kcalloc(25, sizeof(struct ieee80211_channel), GFP_KERNEL);
		band->bitrates = kcalloc(8, sizeof(struct ieee80211_rate), GFP_KERNEL);
		if (!band->channels || !band->bitrates) {
			ret = -ENOMEM;
			goto err_band;
		}
		wave600_setup_band_5g(band);

		{
			static const int rates_5g[] = { 60, 90, 120, 180, 240, 360, 480, 540 };
			static const u32 flags_5g[] = {
				IEEE80211_RATE_MANDATORY_A,
				0,
				IEEE80211_RATE_MANDATORY_A,
				0,
				IEEE80211_RATE_MANDATORY_A,
				0, 0, 0
			};
			int i;

			for (i = 0; i < 8; i++) {
				band->bitrates[i].bitrate = rates_5g[i];
				band->bitrates[i].flags = flags_5g[i];
				band->bitrates[i].hw_value = i;
			}
			band->n_bitrates = 8;
		}

		band->ht_cap.ht_supported = true;
		band->ht_cap.cap = IEEE80211_HT_CAP_SGI_20 | IEEE80211_HT_CAP_SGI_40 |
				   IEEE80211_HT_CAP_SUP_WIDTH_20_40 | BIT(8) |
				   IEEE80211_HT_CAP_LDPC_CODING |
				   IEEE80211_HT_CAP_MAX_AMSDU;
		band->ht_cap.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
		band->ht_cap.ampdu_density = IEEE80211_HT_MPDU_DENSITY_NONE;
		memset(&band->ht_cap.mcs, 0, sizeof(band->ht_cap.mcs));
		band->ht_cap.mcs.rx_mask[0] = 0xff; /* MCS 0-7 */
		band->ht_cap.mcs.rx_mask[1] = 0xff; /* MCS 8-15 (2x2 MIMO) */

		band->vht_cap.vht_supported = true;
		band->vht_cap.cap = IEEE80211_VHT_CAP_SHORT_GI_80 |
				    IEEE80211_VHT_CAP_SHORT_GI_160 |
				    IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160MHZ |
				    IEEE80211_VHT_CAP_RXSTBC_1 |
				    IEEE80211_VHT_CAP_RXLDPC |
				    IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454 |
				    IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK;
		band->vht_cap.vht_mcs.rx_mcs_map = cpu_to_le16(0xfffa);
		band->vht_cap.vht_mcs.tx_mcs_map = cpu_to_le16(0xfffa);

		ieee80211_set_sband_iftype_data(band, wave600_iftype_data_5g);
	}

	u8 base_mac[ETH_ALEN];

	if (wdev->cal.mac_valid) {
		ether_addr_copy(base_mac, wdev->cal.mac_addr);
		if (radio_idx > 0)
			eth_addr_add(base_mac, radio_idx);
	} else {
		ether_addr_copy(base_mac, wlan_macs[radio_idx]);
	}
	ether_addr_copy(wiphy->perm_addr, base_mac);

	ret = wiphy_register(wiphy);
	if (ret)
		goto err_band;

	vap = wave600_alloc_vap(radio, (radio_idx == 0) ? "wlan0" : "wlan1",
				NET_NAME_UNKNOWN, NL80211_IFTYPE_AP,
				base_mac, true, false);
	if (IS_ERR(vap)) {
		ret = PTR_ERR(vap);
		goto err_wiphy_reg;
	}

	dev_info(wdev->dev, "cfg80211 wiphy registered for Radio %u (%s, AP %s, MAC %pM)\n",
		 radio_idx, (radio_idx == 0) ? "2.4GHz" : "5GHz",
		 vap->ndev->name, vap->ndev->dev_addr);
	return 0;

err_wiphy_reg:
	wiphy_unregister(wiphy);
err_band:
	if (wiphy->bands[NL80211_BAND_2GHZ]) {
		kfree(wiphy->bands[NL80211_BAND_2GHZ]->bitrates);
		kfree(wiphy->bands[NL80211_BAND_2GHZ]->channels);
		kfree(wiphy->bands[NL80211_BAND_2GHZ]);
		wiphy->bands[NL80211_BAND_2GHZ] = NULL;
	}
	if (wiphy->bands[NL80211_BAND_5GHZ]) {
		kfree(wiphy->bands[NL80211_BAND_5GHZ]->bitrates);
		kfree(wiphy->bands[NL80211_BAND_5GHZ]->channels);
		kfree(wiphy->bands[NL80211_BAND_5GHZ]);
		wiphy->bands[NL80211_BAND_5GHZ] = NULL;
	}
err_wiphy:
	wiphy_free(wiphy);
	radio->wiphy = NULL;
	return ret;
}

static void wave600_radio_cleanup(struct wave600_radio *radio)
{
	struct ieee80211_supported_band *band;
	int i;

	wave600_cfg80211_abort_scan(radio);
	cancel_delayed_work_sync(&radio->cac_work);
	radio->cac_in_progress = false;
	radio->cac_vap = NULL;

	for (i = 0; i < WAVE600_MAX_VAPS_PER_RADIO; i++) {
		struct wave600_vap *vap = radio->vaps[i];

		if (!vap)
			continue;

		vap->removing = true;
		if (wave600_vap_is_sta(vap) && radio->wiphy) {
			wiphy_lock(radio->wiphy);
			wave600_cfg80211_stop_sta_locked(vap);
			wiphy_unlock(radio->wiphy);
		}
		wave600_vap_free_beacons(vap);
		if (vap->ndev) {
			wave600_dma_unbind_vap(vap);
			unregister_netdev(vap->ndev);
			free_netdev(vap->ndev);
			vap->ndev = NULL;
		}
		radio->vaps[i] = NULL;
		kfree(vap);
	}

	if (!radio->wiphy)
		return;

	wiphy_unregister(radio->wiphy);

	band = radio->wiphy->bands[NL80211_BAND_5GHZ];
	if (band) {
		kfree(band->bitrates);
		kfree(band->channels);
		kfree(band);
		radio->wiphy->bands[NL80211_BAND_5GHZ] = NULL;
	}

	band = radio->wiphy->bands[NL80211_BAND_2GHZ];
	if (band) {
		kfree(band->bitrates);
		kfree(band->channels);
		kfree(band);
		radio->wiphy->bands[NL80211_BAND_2GHZ] = NULL;
	}

	wiphy_free(radio->wiphy);
	radio->wiphy = NULL;
}

int wave600_cfg80211_init(struct wave600_dev *wdev)
{
	int ret;

	ret = wave600_radio_init(wdev, 0);
	if (ret) {
		dev_err(wdev->dev, "failed to initialize Radio 0 (2.4 GHz): %d\n", ret);
		return ret;
	}

	ret = wave600_radio_init(wdev, 1);
	if (ret) {
		dev_err(wdev->dev, "failed to initialize Radio 1 (5 GHz): %d\n", ret);
		wave600_radio_cleanup(&wdev->radios[0]);
		return ret;
	}

	dev_info(wdev->dev, "DBDC Wi-Fi ready: wlan0 (2.4 GHz) and wlan1 (5 GHz) registered\n");

	/* Initial default country: PL / ETSI (AX50 EU retail hardware) */
	wave600_set_country(wdev, "PL");

	return 0;
}

void wave600_cfg80211_cleanup(struct wave600_dev *wdev)
{
	wave600_radio_cleanup(&wdev->radios[1]);
	wave600_radio_cleanup(&wdev->radios[0]);
}
