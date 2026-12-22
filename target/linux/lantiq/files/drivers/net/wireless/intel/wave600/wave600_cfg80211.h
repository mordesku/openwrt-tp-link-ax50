/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __WAVE600_CFG80211_H__
#define __WAVE600_CFG80211_H__

struct wave600_dev;
struct wave600_vap;

int wave600_cfg80211_init(struct wave600_dev *wdev);
void wave600_cfg80211_cleanup(struct wave600_dev *wdev);
void wave600_cfg80211_queue_mlme(struct wave600_vap *vap, const u8 *buf, size_t len);
void wave600_cfg80211_stop_sta(struct wave600_vap *vap);

#endif /* __WAVE600_CFG80211_H__ */
