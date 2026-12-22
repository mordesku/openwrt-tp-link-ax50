/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Intel / MaxLinear Wave600 (WAV654) Station Table & Lifecycle Management
 */

#ifndef __WAVE600_STA_H__
#define __WAVE600_STA_H__

#include <linux/types.h>

struct net_device;
struct station_del_parameters;
struct station_info;
struct station_parameters;
struct wiphy;
struct wave600_vap;
struct wave600_station;

int wave600_vap_find_sid(struct wave600_vap *vap, const u8 *mac);
int wave600_vap_find_tx_sid(struct wave600_vap *vap, const u8 *dest);
struct wave600_station *wave600_find_sta(struct wave600_vap *vap, const u8 *mac);
struct wave600_station *wave600_find_tx_sta(struct wave600_vap *vap, const u8 *dest);
void wave600_vap_flush_stations(struct wave600_vap *vap);
void wave600_vap_sta_disconnect(struct wave600_vap *vap);

int wave600_cfg80211_add_station(struct wiphy *wiphy, struct net_device *ndev,
				 const u8 *mac, struct station_parameters *params);
int wave600_cfg80211_change_station(struct wiphy *wiphy, struct net_device *ndev,
				    const u8 *mac, struct station_parameters *params);
int wave600_cfg80211_del_station(struct wiphy *wiphy, struct net_device *ndev,
				 struct station_del_parameters *params);
int wave600_cfg80211_get_station(struct wiphy *wiphy, struct net_device *ndev,
				 const u8 *mac, struct station_info *sinfo);
int wave600_cfg80211_dump_station(struct wiphy *wiphy, struct net_device *ndev,
				  int idx, u8 *mac, struct station_info *sinfo);

#endif /* __WAVE600_STA_H__ */
