/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (C) 2018-2026 Intel Corporation */

/* Link Aggregation code */

#include "ice.h"
#include "ice_lib.h"
#ifdef HAVE_NETDEV_UPPER_INFO
#include "ice_lag.h"

static DEFINE_IDA(ice_lag_ida);

#define ICE_LAG_RES_SHARED	BIT(14)
#define ICE_LAG_RES_VALID	BIT(15)

#define ICE_TRAIN_PKT_LEN		16
static const u8 ice_lacp_mc_addr[ETH_ALEN] = {
	0x01, 0x80, 0xc2, 0x00, 0x00, 0x02 };
static const u8 lacp_train_pkt[ICE_TRAIN_PKT_LEN] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x88, 0x09, 0, 0 };

/* driver-internal LAG work events, not netdev notifier events */
#define ICE_LAG_EVENT_REJOIN		ULONG_MAX
#define ICE_LAG_EVENT_DETACH		(ULONG_MAX - 1)

#define ICE_RECIPE_LEN			64
#define ICE_LAG_SRIOV_CP_RECIPE		10

static const u8 ice_dflt_vsi_rcp[ICE_RECIPE_LEN] = {
	0x05, 0, 0, 0, 0x20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0x85, 0, 0x01, 0, 0, 0, 0xff, 0xff, 0x08, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0x30 };
static const u8 ice_lport_rcp[ICE_RECIPE_LEN] = {
	0x05, 0, 0, 0, 0x20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0x85, 0, 0x16, 0, 0, 0, 0xff, 0xff, 0x07, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0x30 };
static const u8 ice_pfmac_rcp[ICE_RECIPE_LEN] = {
	0x05, 0, 0, 0, 0x20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0x85, 0, 0x16, 0x05, 0x06, 0x07, 0xff, 0xff, 0x07, 0x00,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0, 0, 0, 0, 0, 0, 0x30 };

static const struct {
	const u8 *base;
	u8 prio;
} ice_lag_rcp_tmpl[ICE_LAG_NUM_RECIPES] = {
	[ICE_LAG_RCP_DFLT_VSI]	= { ice_dflt_vsi_rcp, 1 },
	[ICE_LAG_RCP_LPORT]	= { ice_lport_rcp, 3 },
	[ICE_LAG_RCP_ACT_ACT]	= { ice_lport_rcp, 1 },
	[ICE_LAG_RCP_PFMAC]	= { ice_pfmac_rcp, 3 },
};

/**
 * netif_is_same_ice - determine if netdev is on the same ice NIC as local PF
 * @pf: local PF struct
 * @netdev: netdev we are evaluating
 */
static bool netif_is_same_ice(struct ice_pf *pf, struct net_device *netdev)
{
	struct ice_netdev_priv *np;
	struct ice_pf *test_pf;
	struct ice_vsi *vsi;

	if (!netif_is_ice(netdev))
		return false;

	np = netdev_priv(netdev);
	if (!np)
		return false;

	vsi = np->vsi;
	if (!vsi)
		return false;

	test_pf = vsi->back;
	if (!test_pf)
		return false;

	if (pf->pdev->bus != test_pf->pdev->bus ||
	    pf->pdev->slot != test_pf->pdev->slot)
		return false;

	return true;
}

/**
 * ice_netdev_to_lag - return pointer to associated lag struct from netdev
 * @netdev: pointer to net_device struct to query
 */
static struct ice_lag *ice_netdev_to_lag(struct net_device *netdev)
{
	struct ice_netdev_priv *np;
	struct ice_vsi *vsi;

	if (!netif_is_ice(netdev))
		return NULL;

	np = netdev_priv(netdev);
	if (!np)
		return NULL;

	vsi = np->vsi;
	if (!vsi)
		return NULL;

	return vsi->back->lag;
}

/**
 * ice_lag_upper_rcu - get the bond lag->netdev is enslaved to
 * @lag: local lag struct
 *
 * lag->upper_netdev is updated asynchronously and can outlive the bond, so
 * only dereference it once it is confirmed as lag->netdev's current master.
 *
 * Context: rcu_read_lock() held.
 * Return: bond netdev, or NULL if lag->netdev is no longer enslaved to it.
 */
static struct net_device *ice_lag_upper_rcu(struct ice_lag *lag)
{
	struct net_device *upper = READ_ONCE(lag->upper_netdev);

	if (!upper || !lag->netdev ||
	    netdev_master_upper_dev_get_rcu(lag->netdev) != upper)
		return NULL;

	return upper;
}

/**
 * ice_lag_find_hw_by_lport - return an hw struct from bond members lport
 * @lag: lag struct
 * @lport: lport value to search for
 */
static struct ice_hw *
ice_lag_find_hw_by_lport(struct ice_lag *lag, u8 lport)
{
	struct ice_lag_netdev_list *entry;
	struct net_device *tmp_netdev;
	struct ice_netdev_priv *np;
	struct ice_hw *hw;

	list_for_each_entry(entry, lag->netdev_head, node) {
		tmp_netdev = entry->netdev;
		if (!tmp_netdev || !netif_is_ice(tmp_netdev))
			continue;

		np = netdev_priv(tmp_netdev);
		if (!np || !np->vsi)
			continue;

		hw = &np->vsi->back->hw;
		if (hw->port_info->lport == lport)
			return hw;
	}

	return NULL;
}

/**
 * ice_pkg_has_lport_extract - check if lport extraction supported
 * @hw: HW struct
 */
static bool ice_pkg_has_lport_extract(struct ice_hw *hw)
{
	int i;

	for (i = 0; i < hw->blk[ICE_BLK_SW].es.count; i++) {
		u16 offset;
		u8 fv_prot;

		ice_find_prot_off(hw, ICE_BLK_SW, ICE_SW_DEFAULT_PROFILE, i,
				  &fv_prot, &offset);
		if (fv_prot == ICE_FV_PROT_MDID &&
		    offset == ICE_LP_EXT_BUF_OFFSET)
			return true;
	}

	return false;
}

/**
 * ice_lag_find_member
 * @lag: local interfaces lag struct
 * @primary: true for primary, false for secondary
 *
 * Returns a pointer to lag struct of bond member with a specified role, or NULL
 * if not found.
 */
static struct ice_lag *ice_lag_find_member(struct ice_lag *lag, bool primary)
{
	struct ice_lag *primary_lag = NULL;
	struct list_head *tmp;

	if (!lag->netdev_head)
		return NULL;

	list_for_each(tmp, lag->netdev_head) {
		struct ice_lag_netdev_list *entry;
		struct ice_lag *tmp_lag;

		entry = list_entry(tmp, struct ice_lag_netdev_list, node);
		tmp_lag = ice_netdev_to_lag(entry->netdev);
		if (tmp_lag && tmp_lag->primary == primary) {
			primary_lag = tmp_lag;
			break;
		}
	}

	return primary_lag;
}

/**
 * ice_lag_cfg_fltr - Add/Remove rule for LAG
 * @lag: lag struct for local interface
 * @act: rule action
 * @recipe_id: recipe id for the new rule
 * @rule_idx: pointer to rule index
 * @direction: ICE_FLTR_RX or ICE_FLTR_TX
 * @add: boolean on whether we are adding filters
 */
static int
ice_lag_cfg_fltr(struct ice_lag *lag, u32 act, u16 recipe_id, u16 *rule_idx,
		 u8 direction, bool add)
{
	struct ice_sw_rule_lkup_rx_tx *s_rule;
	struct ice_hw *hw = &lag->pf->hw;
	u16 s_rule_sz, vsi_num;
	u8 *eth_hdr;
	u32 opc;
	int err;

	vsi_num = ice_get_hw_vsi_num(hw, 0);

	s_rule_sz = ICE_SW_RULE_RX_TX_ETH_HDR_SIZE(s_rule);
	s_rule = kzalloc(s_rule_sz, GFP_KERNEL);
	if (!s_rule) {
		dev_err(ice_pf_to_dev(lag->pf), "error allocating rule for LAG\n");
		return -ENOMEM;
	}

	if (add) {
		eth_hdr = s_rule->hdr_data;
		ice_fill_eth_hdr(eth_hdr);

		act |= FIELD_PREP(ICE_SINGLE_ACT_VSI_ID_M, vsi_num);

		s_rule->recipe_id = cpu_to_le16(recipe_id);
		if (direction == ICE_FLTR_RX) {
			s_rule->hdr.type =
				cpu_to_le16(ICE_AQC_SW_RULES_T_LKUP_RX);
			s_rule->src = cpu_to_le16(hw->port_info->lport);
		} else {
			s_rule->hdr.type =
				cpu_to_le16(ICE_AQC_SW_RULES_T_LKUP_TX);
			s_rule->src = cpu_to_le16(vsi_num);
		}
		s_rule->act = cpu_to_le32(act);
		s_rule->hdr_len = cpu_to_le16(DUMMY_ETH_HDR_LEN);
		opc = ice_aqc_opc_add_sw_rules;
	} else {
		s_rule->index = cpu_to_le16(*rule_idx);
		opc = ice_aqc_opc_remove_sw_rules;
	}

	err = ice_aq_sw_rules(&lag->pf->hw, s_rule, s_rule_sz, 1, opc, NULL);
	if (err)
		goto dflt_fltr_free;

	if (add)
		*rule_idx = le16_to_cpu(s_rule->index);
	else
		*rule_idx = 0;

dflt_fltr_free:
	kfree(s_rule);
	return err;
}

/**
 * ice_lag_cfg_dflt_fltr - Add/Remove default VSI rule for LAG
 * @lag: lag struct for local interface
 * @add: boolean on whether to add filter
 */
static int
ice_lag_cfg_dflt_fltr(struct ice_lag *lag, bool add)
{
	u32 act = ICE_SINGLE_ACT_VSI_FORWARDING |
		ICE_SINGLE_ACT_VALID_BIT | ICE_SINGLE_ACT_LAN_ENABLE;
	u16 recipe = lag->pf->adapter->lag_recipes[ICE_LAG_RCP_DFLT_VSI];
	int err;

	err = ice_lag_cfg_fltr(lag, act, recipe, &lag->pf_rx_rule_id,
			       ICE_FLTR_RX, add);
	if (err)
		goto err_rx;

	act = ICE_SINGLE_ACT_VSI_FORWARDING | ICE_SINGLE_ACT_VALID_BIT |
	      ICE_SINGLE_ACT_LB_ENABLE;
	err = ice_lag_cfg_fltr(lag, act, recipe, &lag->pf_tx_rule_id,
			       ICE_FLTR_TX, add);
	if (err)
		goto err_tx;

	return 0;

err_tx:
	ice_lag_cfg_fltr(lag, act, recipe, &lag->pf_rx_rule_id,
			 ICE_FLTR_RX, !add);
err_rx:
	return err;
}

/**
 * ice_lag_cfg_drop_fltr - Add/Remove lport drop rule
 * @lag: lag struct for local interface
 * @add: boolean on whether to add filter
 */
static int
ice_lag_cfg_drop_fltr(struct ice_lag *lag, bool add)
{
	struct ice_adapter *adapter = lag->pf->adapter;
	u32 act = ICE_SINGLE_ACT_VSI_FORWARDING |
		  ICE_SINGLE_ACT_VALID_BIT |
		  ICE_SINGLE_ACT_DROP;

	return ice_lag_cfg_fltr(lag, act,
				adapter->lag_recipes[ICE_LAG_RCP_LPORT],
				&lag->lport_rule_idx, ICE_FLTR_RX, add);
}

/**
 * ice_lag_cfg_pf_fltrs_act_bkup - set filters up for new active port
 * @lag: local interfaces lag struct
 * @bonding_info: netdev event bonding info
 */
static void
ice_lag_cfg_pf_fltrs_act_bkup(struct ice_lag *lag,
			      struct netdev_bonding_info *bonding_info)
{
	struct device *dev = ice_pf_to_dev(lag->pf);

	/* interface not active - remove old default VSI rule */
	if (bonding_info->slave.state && lag->pf_rx_rule_id) {
		if (ice_lag_cfg_dflt_fltr(lag, false))
			dev_err(dev, "Error removing old default VSI filter\n");
		if (ice_lag_cfg_drop_fltr(lag, true))
			dev_err(dev, "Error adding new drop filter\n");
		return;
	}

	/* interface becoming active - add new default VSI rule */
	if (!bonding_info->slave.state && !lag->pf_rx_rule_id) {
		if (ice_lag_cfg_dflt_fltr(lag, true))
			dev_err(dev, "Error adding new default VSI filter\n");
		if (lag->lport_rule_idx && ice_lag_cfg_drop_fltr(lag, false))
			dev_err(dev, "Error removing old drop filter\n");
	}
}

/**
 * ice_lag_resync_fltr - apply address list changes deferred while bonded
 * @lag: local interface's lag struct
 *
 * ice_set_rx_mode() ignores a bonded primary, so changes bonding made to the
 * address lists while releasing it would otherwise never reach HW.
 */
static void ice_lag_resync_fltr(struct ice_lag *lag)
{
	struct ice_vsi *vsi = ice_get_main_vsi(lag->pf);

	if (!vsi)
		return;

	set_bit(ICE_VSI_UMAC_FLTR_CHANGED, vsi->state);
	set_bit(ICE_VSI_MMAC_FLTR_CHANGED, vsi->state);
	set_bit(ICE_FLAG_FLTR_SYNC, lag->pf->flags);
	ice_service_task_schedule(lag->pf);
}

/**
 * ice_lag_cfg_lp_fltr - configure lport filters
 * @lag: local interface's lag struct
 * @add: add or remove rule
 * @cp: control packet only or general PF lport rule
 */
static void
ice_lag_cfg_lp_fltr(struct ice_lag *lag, bool add, bool cp)
{
	u16 *idx = cp ? &lag->cp_rule_idx : &lag->act_act_rule_idx;
	struct ice_vsi *vsi = ice_get_main_vsi(lag->pf);
	struct ice_sw_rule_lkup_rx_tx *s_rule;
	u16 buf_len, opc;

	if (add == !!*idx)
		return;

	buf_len = ICE_SW_RULE_RX_TX_HDR_SIZE(s_rule, ICE_TRAIN_PKT_LEN);
	s_rule = kzalloc(buf_len, GFP_KERNEL);
	if (!s_rule) {
		netdev_warn(lag->netdev, "-ENOMEM error configuring CP filter\n");
		return;
	}

	if (add) {
		if (cp) {
			s_rule->recipe_id =
				cpu_to_le16(ICE_LAG_SRIOV_CP_RECIPE);
			memcpy(s_rule->hdr_data, lacp_train_pkt,
			       ICE_TRAIN_PKT_LEN);
		} else {
			u16 *rid = lag->pf->adapter->lag_recipes;

			s_rule->recipe_id =
				cpu_to_le16(rid[ICE_LAG_RCP_ACT_ACT]);
			memset(s_rule->hdr_data, 0, ICE_TRAIN_PKT_LEN);
		}

		s_rule->src = cpu_to_le16(vsi->port_info->lport);
		s_rule->act = cpu_to_le32(ICE_FWD_TO_VSI |
					  ICE_SINGLE_ACT_LAN_ENABLE |
					  ICE_SINGLE_ACT_VALID_BIT |
					  FIELD_PREP(ICE_SINGLE_ACT_VSI_ID_M,
						     vsi->vsi_num));
		s_rule->hdr_len = cpu_to_le16(ICE_TRAIN_PKT_LEN);
		s_rule->hdr.type = cpu_to_le16(ICE_AQC_SW_RULES_T_LKUP_RX);
		opc = ice_aqc_opc_add_sw_rules;
	} else {
		opc = ice_aqc_opc_remove_sw_rules;
		s_rule->index = cpu_to_le16(*idx);
	}

	if (ice_aq_sw_rules(&lag->pf->hw, s_rule, buf_len, 1, opc, NULL)) {
		netdev_warn(lag->netdev, "Error %s %s rule for aggregate\n",
			    add ? "ADDING" : "REMOVING",
			    cp ? "CONTROL PACKET" : "LPORT");
		goto err_cp_free;
	}

	*idx = add ? le16_to_cpu(s_rule->index) : 0;

err_cp_free:
	kfree(s_rule);
}

/**
 * ice_lag_cfg_pf_fltrs - set filters up for PF traffic
 * @lag: local interfaces lag struct
 * @ptr: opaque data containing notifier event
 * @sriov_compliant: whether the aggregate is currently SR-IOV LAG compliant
 *
 * The active-active aggregate filter is required for LACP negotiation to
 * work even on a non-compliant aggregate, so it is installed unconditionally.
 * The active-backup per-port filter exists solely to steer VF traffic to the
 * currently active port, so only run it once the aggregate is confirmed SR-IOV
 * compliant.
 */
static void
ice_lag_cfg_pf_fltrs(struct ice_lag *lag, void *ptr, bool sriov_compliant)
{
	struct netdev_notifier_bonding_info *info =
ptr;
	struct netdev_bonding_info *bonding_info;
	struct net_device *event_netdev;

	event_netdev = netdev_notifier_info_to_dev(ptr);
	if (event_netdev != lag->netdev || !lag->bonded)
		return;

	bonding_info = &info->bonding_info;

	if (lag->bond_aa) {
		if (lag->need_fltr_cfg) {
			ice_lag_cfg_lp_fltr(lag, true, false);
			lag->need_fltr_cfg = false;
		}
	} else if (ice_is_feature_supported(lag->pf, ICE_F_SRIOV_LAG) &&
		   sriov_compliant) {
		ice_lag_cfg_pf_fltrs_act_bkup(lag, bonding_info);
	} else if (lag->need_fltr_cfg) {
		/* steer the new active port's traffic to its own VSI */
		ice_lag_cfg_lp_fltr(lag, true, false);
		lag->need_fltr_cfg = false;
	}
}

/**
 * ice_lag_cfg_mode_fltrs - install the rules that depend on the bond mode
 * @lag: lag struct of a bonded member
 * @p_lag: lag struct of the bond's primary
 *
 * Used when a member is linked again without a BONDING_INFO event to follow.
 * An A/B SR-IOV member whose role is not known yet waits for that event.
 */
static void ice_lag_cfg_mode_fltrs(struct ice_lag *lag, struct ice_lag *p_lag)
{
	struct device *dev = ice_pf_to_dev(lag->pf);

	if (lag->bond_aa ||
	    !ice_is_feature_supported(lag->pf, ICE_F_SRIOV_LAG)) {
		ice_lag_cfg_lp_fltr(lag, true, false);
	} else if (p_lag->active_port == lag->pf->hw.port_info->lport) {
		ice_lag_cfg_lp_fltr(lag, true, true);
		if (ice_lag_cfg_dflt_fltr(lag, true))
			dev_err(dev, "Error adding default VSI filter\n");
	} else if (p_lag->active_port != ICE_LAG_INVALID_PORT) {
		ice_lag_cfg_lp_fltr(lag, true, true);
		if (ice_lag_cfg_drop_fltr(lag, true))
			dev_err(dev, "Error adding drop filter\n");
	} else {
		return;
	}

	lag->need_fltr_cfg = false;
}

/**
 * ice_plug_aux_dev_lock - plug aux dev while handling lag mutex lock
 * @cdev: pointer to struct for aux device
 * @name: name of aux dev to use in plug call
 * @lag: pointer to lag struct containing the mutex to unlock/lock
 */
static void ice_plug_aux_dev_lock(struct iidc_core_dev_info *cdev,
				  const char *name, struct ice_lag *lag)
{
	mutex_unlock(&lag->pf->lag_mutex);
	ice_plug_aux_dev(cdev, name);
	mutex_lock(&lag->pf->lag_mutex);
}

/**
 * ice_unplug_aux_dev_lock - unplug aux dev while handling lag mutex lock
 * @cdev: pointer to struct for aux device
 * @lag: pointer to lag struct containing the mutex to unlock/lock
 */
static void ice_unplug_aux_dev_lock(struct iidc_core_dev_info *cdev,
				    struct ice_lag *lag)
{
	mutex_unlock(&lag->pf->lag_mutex);
	ice_unplug_aux_dev(cdev);
	mutex_lock(&lag->pf->lag_mutex);
}

#define ICE_LAG_NUM_RULES		0x1
#define ICE_LAG_LA_VSI_S		3
#define ICE_LAG_RDMA_LKUPS		2

/**
 * ice_lag_add_lg_action - add a large action to redirect RDMA traffic
 * @hw: pointer to the HW struct
 * @lkup: recipe for lookup (ICE_LAG_RDMA_LKUPS entries)
 * @rinfo: information related to rule that needs to be programmed
 * @entry: return struct for recipe_id, rule_id and vsi_handle.
 * @cached_rid: NULL to create a new recipe, or a pointer to an already-known
 *	       recipe ID to reuse instead of creating a duplicate one
 */
static int
ice_lag_add_lg_action(struct ice_hw *hw, struct ice_adv_lkup_elem *lkup,
		      struct ice_adv_rule_info *rinfo,
		      struct ice_rule_query_data *entry, u16 *cached_rid)
{
	struct ice_sw_rule_lkup_rx_tx *s_rule = NULL;
	struct ice_pf *pf = hw->back;
	const struct ice_dummy_pkt_profile *profile;
	u16 rule_buf_sz, vsi_handle, rid = 0;
	int ret = 0;
	u32 act = 0;

	if (!entry)
		return -EINVAL;

	if (entry->rid || entry->rule_id) {
		dev_warn(ice_pf_to_dev(pf), "Error: Secondary interface already has filter defined\n");
		return -EINVAL;
	}
	if (!hw->switch_info->prof_res_bm_init) {
		hw->switch_info->prof_res_bm_init = 1;
		ice_init_prof_result_bm(hw);
	}

	profile = ice_find_dummy_packet(lkup, ICE_LAG_RDMA_LKUPS,
					rinfo->tun_type);

	vsi_handle = rinfo->sw_act.vsi_handle;
	if (!ice_is_vsi_valid(hw, vsi_handle)) {
		dev_warn(ice_pf_to_dev(pf), "VSI not valid for adding Lg Action\n");
		return -EINVAL;
	}

	if (cached_rid) {
		/* match template is fixed/identical for every bond, so an
		 * already-created recipe can be reused as-is instead of
		 * allocating (and leaking) another copy of the same recipe
		 */
		rid = *cached_rid;
	} else {
		ret = ice_add_adv_recipe(hw, lkup, ICE_LAG_RDMA_LKUPS, rinfo,
					 &rid);
		if (ret) {
			dev_warn(ice_pf_to_dev(pf), "Failed adding advance recipe\n");
			return ret;
		}
	}

	rule_buf_sz = struct_size(s_rule, hdr_data, 0) + profile->pkt_len;
	s_rule = kzalloc(rule_buf_sz, GFP_KERNEL);
	if (!s_rule)
		return -ENOMEM;

	act = (rinfo->lg_id << ICE_SINGLE_ACT_PTR_VAL_S) | ICE_SINGLE_ACT_PTR |
	      ICE_SINGLE_ACT_PTR_HAS_FWD | ICE_SINGLE_ACT_PTR_BIT |
	      ICE_SINGLE_ACT_LAN_ENABLE;

	s_rule->hdr.type = cpu_to_le16(ICE_AQC_SW_RULES_T_LKUP_RX);
	s_rule->src = cpu_to_le16(hw->port_info->lport);
	s_rule->recipe_id = cpu_to_le16(rid);
	s_rule->act = cpu_to_le32(act);

	ret = ice_fill_adv_dummy_packet(lkup, ICE_LAG_RDMA_LKUPS, s_rule,
					profile);
	if (ret) {
		dev_warn(ice_pf_to_dev(pf), "Could not file dummy packet for Lg Action\n");
		goto ice_lag_lg_act_err;
	}

	ret = ice_aq_sw_rules(hw, s_rule, rule_buf_sz, 1,
			      ice_aqc_opc_add_sw_rules, NULL);
	if (ret) {
		dev_warn(ice_pf_to_dev(pf), "Fail adding switch rule for Lg Action, recipe %u%s, err %d aq_err %s\n",
			 rid, cached_rid ? " (cached)" : "", ret,
			 ice_aq_str(hw->adminq.sq_last_status));
		goto ice_lag_lg_act_err;
	}

	entry->rid = rid;
	entry->rule_id = le16_to_cpu(s_rule->index);
	entry->vsi_handle = rinfo->sw_act.vsi_handle;

ice_lag_lg_act_err:
	kfree(s_rule);
	return ret;
}

/**
 * ice_lag_rdma_create_fltr - Create switch rule to redirect RoCEv2 traffic
 * @lag: lag info struct
 */
static int ice_lag_rdma_create_fltr(struct ice_lag *lag)
{
	struct ice_aqc_alloc_free_res_elem *sw_buf;
	struct ice_aqc_res_elem *sw_ele;
	struct ice_lag *primary_lag;
	struct ice_vsi *primary_vsi;
	struct ice_netdev_priv *np;
	u16 buf_len;
	int ret = 0;

	if (!lag->primary)
		primary_lag = ice_lag_find_member(lag, true);
	else
		primary_lag = lag;

	if (!primary_lag)
		return -EINVAL;

	np = netdev_priv(primary_lag->netdev);
	primary_vsi = np->vsi;

	buf_len = struct_size(sw_buf, elem, ICE_LAG_NUM_RULES);
	sw_buf = kzalloc(buf_len, GFP_KERNEL);
	if (!sw_buf)
		return -ENOMEM;

	sw_buf->num_elems = cpu_to_le16(ICE_LAG_NUM_RULES);
	sw_buf->res_type = cpu_to_le16(ICE_AQC_RES_TYPE_WIDE_TABLE_1 |
				       ICE_LAG_RES_SHARED);
	if (lag->primary) {
		struct ice_sw_rule_lg_act *s_rule;
		u32 large_action = 0x0;
		u16 rule_sz;

		dev_dbg(ice_pf_to_dev(lag->pf), "Configuring filter on Primary\n");
		/* Allocate a shared Large Action on primary interface
		 * This allows for the creation of a filter
		 * to direct traffic from one interface to another.
		 */
		ret = ice_aq_alloc_free_res(&lag->pf->hw, ICE_LAG_NUM_RULES,
					    sw_buf, buf_len,
					    ice_aqc_opc_alloc_res, NULL);
		if (ret) {
			dev_dbg(ice_pf_to_dev(lag->pf),
				"Failed Allocating Lg Action item %d\n", ret);
			goto create_fltr_out;
		}

		sw_ele = &sw_buf->elem[0];
		lag->action_idx = le16_to_cpu(sw_ele->e.flu_resp);
		lag->action_valid = true;

		large_action |= (primary_vsi->vsi_num << ICE_LAG_LA_VSI_S) |
				ICE_LG_ACT_VALID_BIT;

		rule_sz = struct_size(s_rule, act, ICE_LAG_NUM_RULES);
		s_rule = kzalloc(rule_sz, GFP_KERNEL);
		if (!s_rule) {
			ret = -ENOMEM;
			goto create_fltr_out;
		}
		/* Fill out add switch rule structure */
		s_rule->hdr.type = cpu_to_le16(ICE_AQC_SW_RULES_T_LG_ACT);
		s_rule->index = cpu_to_le16(lag->action_idx);
		s_rule->size = cpu_to_le16(ICE_LAG_NUM_RULES);
		s_rule->act[0] = cpu_to_le32(large_action);

		/* call add switch rule */
		ret = ice_aq_sw_rules(&lag->pf->hw, s_rule, rule_sz,
				      ICE_LAG_NUM_RULES,
				      ice_aqc_opc_add_sw_rules, NULL);
		kfree(s_rule);
		if (ret)
			dev_dbg(ice_pf_to_dev(lag->pf),
				"Failed configuring shared Lg Action item %d\n",
				ret);
	} else {
		struct ice_adapter *adapter = lag->pf->adapter;
		struct ice_adv_rule_info rule_info = { 0 };
		struct ice_adv_lkup_elem *items;

		dev_dbg(ice_pf_to_dev(lag->pf), "Configuring filter on Secondary\n");
		sw_buf->res_type |= cpu_to_le16(ICE_LAG_RES_VALID);
		sw_buf->elem[0].e.flu_resp =
			cpu_to_le16(primary_lag->action_idx);

		/* Subscribe to shared large action on non-primary interface.
		 * This allows this PF to use shared item to direct RDMA
		 * traffic to another interface's resource.
		 */
		ret = ice_aq_alloc_free_res(&lag->pf->hw, ICE_LAG_NUM_RULES,
					    sw_buf, buf_len,
					    ice_aqc_opc_alloc_res, NULL);
		if (ret) {
			dev_dbg(ice_pf_to_dev(lag->pf),
				"Failed subscribing to Lg Action item %d\n",
				ret);
			goto create_fltr_out;
		}
		/* the primary may leave the bond before this port */
		lag->action_idx = primary_lag->action_idx;
		lag->action_valid = true;

		/* Add switch rule */
		items = kzalloc_objs(*items, ICE_LAG_RDMA_LKUPS);
		if (!items) {
			ret = -ENOMEM;
			goto create_fltr_out;
		}

		/* only Rx */
		ice_rule_add_direction_metadata(&items[0]);

		items[1].type = ICE_UDP_ILOS;
		memcpy(&items[1].h_u.l4_hdr.dst_port, "\x12\xB7", 2);
		memset(&items[1].m_u.l4_hdr.dst_port, 0xFF, 2);

		rule_info.sw_act.src = lag->pf->hw.port_info->lport;
		rule_info.sw_act.fltr_act = ICE_LG_ACTION;
		rule_info.sw_act.vsi_handle = primary_vsi->idx;
		rule_info.sw_act.flag |= ICE_FLTR_RX;
		rule_info.priority = 7;
		rule_info.lg_id = primary_lag->action_idx;
		rule_info.tun_type = ICE_SW_TUN_AND_NON_TUN;

		/* one recipe for all bonds, freed in ice_lag_put_recipes() */
		mutex_lock(&adapter->whole_dev_lock);
		ret = ice_lag_add_lg_action(&lag->pf->hw, items, &rule_info,
					    &lag->fltr,
					    adapter->lag_rdma_recipe_created ?
					    &adapter->lag_rdma_recipe_id :
					    NULL);
		if (!ret && !adapter->lag_rdma_recipe_created) {
			adapter->lag_rdma_recipe_id = lag->fltr.rid;
			adapter->lag_rdma_recipe_created = true;
		}
		mutex_unlock(&adapter->whole_dev_lock);
		kfree(items);
	}

create_fltr_out:
	kfree(sw_buf);
	return ret;
}

/**
 * ice_lag_rdma_del_fltr - Delete switch rule filter for RoCEv2 traffic
 * @lag: lag info struct
 */
static void ice_lag_rdma_del_fltr(struct ice_lag *lag)
{
	struct ice_rule_query_data *rm_entry = &lag->fltr;
	struct ice_sw_rule_lkup_rx_tx *s_rule;
	struct ice_hw *hw = &lag->pf->hw;
	u16 rule_buf_sz;

	if (!rm_entry->rid || !rm_entry->rule_id)
		return;

	rule_buf_sz = sizeof(struct ice_sw_rule_lkup_rx_tx);
	s_rule = kzalloc(rule_buf_sz, GFP_KERNEL);
	if (!s_rule)
		return;

	s_rule->act = 0;
	s_rule->index = cpu_to_le16(rm_entry->rule_id);
	s_rule->hdr_len = 0;
	if (ice_aq_sw_rules(hw, (struct ice_aqc_sw_rules *)s_rule,
			    rule_buf_sz, 1,
			    ice_aqc_opc_remove_sw_rules, NULL))
		dev_warn(ice_pf_to_dev(lag->pf),
			 "Failed to remove RDMA switch rule\n");

	rm_entry->rid = 0;
	rm_entry->rule_id = 0;

	kfree(s_rule);
}

/**
 * ice_lag_rdma_del_action - free / unsub large action
 * @lag: LAG structure of the primary interface
 */
static void ice_lag_rdma_del_action(struct ice_lag *lag)
{
	struct ice_aqc_alloc_free_res_elem *sw_buf;
	const u16 buf_len = struct_size(sw_buf, elem, 1);
	int ret;

	if (!lag->action_valid)
		return;

	sw_buf = kzalloc(buf_len, GFP_KERNEL);
	if (!sw_buf)
		return;

	sw_buf->num_elems = cpu_to_le16(ICE_LAG_NUM_RULES);
	sw_buf->res_type = cpu_to_le16(ICE_AQC_RES_TYPE_WIDE_TABLE_1);
	sw_buf->elem[0].e.flu_resp = cpu_to_le16(lag->action_idx);

	ret = ice_aq_alloc_free_res(&lag->pf->hw, ICE_LAG_NUM_RULES,
				    sw_buf, buf_len, ice_aqc_opc_free_res,
				    NULL);
	if (ret)
		dev_warn(ice_pf_to_dev(lag->pf),
			 "Failed to delete/unsub from large action %d\n",
			 ret);

	lag->action_valid = false;
	kfree(sw_buf);
}

/**
 * ice_display_lag_info - print LAG info
 * @lag: LAG info struct
 */
static void ice_display_lag_info(struct ice_lag *lag)
{
	struct device *dev = &lag->pf->pdev->dev;
	const char *name, *bonded, *primary;
	struct net_device *upper;

	name = lag->netdev ? netdev_name(lag->netdev) : "unset";
	primary = lag->primary ? "TRUE" : "FALSE";
	bonded = lag->bonded ? "BONDED" : "UNBONDED";

	rcu_read_lock();
	upper = ice_lag_upper_rcu(lag);
	dev_dbg(dev, "%s %s, upper:%s, primary:%s\n", name, bonded,
		upper ? netdev_name(upper) : "unset", primary);
	rcu_read_unlock();
}

/**
 * ice_lag_qbuf_recfg - generate a buffer of queues for a reconfigure command
 * @hw: HW struct that contains the queue contexts
 * @qbuf: pointer to buffer to populate
 * @vsi_num: index of the VSI in PF space
 * @numq: number of queues to search for
 * @tc: traffic class that contains the queues
 *
 * function returns the number of valid queues in buffer
 */
static u16
ice_lag_qbuf_recfg(struct ice_hw *hw, struct ice_aqc_cfg_txqs_buf *qbuf,
		   u16 vsi_num, u16 numq, u8 tc)
{
	struct ice_pf *pf = hw->back;
	struct ice_q_ctx *q_ctx;
	u16 qid, count = 0;
	int i;

	for (i = 0; i < numq; i++) {
		q_ctx = ice_get_lan_q_ctx(hw, vsi_num, tc, i);
		if (!q_ctx) {
			dev_dbg(ice_hw_to_dev(hw), "%s queue %d NO Q CONTEXT\n",
				__func__, i);
			continue;
		}
		if (q_ctx->q_teid == ICE_INVAL_TEID) {
			dev_dbg(ice_hw_to_dev(hw), "%s queue %d INVAL TEID\n",
				__func__, i);
			continue;
		}
		if (q_ctx->q_handle == ICE_INVAL_Q_HANDLE) {
			dev_dbg(ice_hw_to_dev(hw), "%s queue %d INVAL Q HANDLE\n",
				__func__, i);
			continue;
		}

		qid = pf->vsi[vsi_num]->txq_map[q_ctx->q_handle];
		qbuf->queue_info[count].q_handle = cpu_to_le16(qid);
		qbuf->queue_info[count].tc = tc;
		qbuf->queue_info[count].q_teid = cpu_to_le32(q_ctx->q_teid);
		count++;
	}

	return count;
}

/**
 * ice_lag_get_sched_parent - locate or create a sched node parent
 * @hw: HW struct for getting parent in
 * @tc: traffic class on parent/node
 */
static struct ice_sched_node *
ice_lag_get_sched_parent(struct ice_hw *hw, u8 tc)
{
	struct ice_sched_node *tc_node, *aggnode, *parent = NULL;
	u16 num_nodes[ICE_AQC_TOPO_MAX_LEVEL_NUM] = { 0 };
	struct ice_port_info *pi = hw->port_info;
	struct device *dev;
	u8 aggl, vsil;
	int n;

	dev = ice_hw_to_dev(hw);

	tc_node = ice_sched_get_tc_node(pi, tc);
	if (!tc_node) {
		dev_warn(dev, "Failure to find TC node for LAG move\n");
		return parent;
	}

	aggnode = ice_sched_get_agg_node(pi, tc_node, ICE_DFLT_AGG_ID);
	if (!aggnode) {
		dev_warn(dev, "Failure to find aggregate node for LAG move\n");
		return parent;
	}

	aggl = ice_sched_get_agg_layer(hw);
	vsil = ice_sched_get_vsi_layer(hw);

	for (n = aggl + 1; n < vsil; n++)
		num_nodes[n] = 1;

	for (n = 0; n < aggnode->num_children; n++) {
		parent = ice_sched_get_free_vsi_parent(hw, aggnode->children[n],
						       num_nodes);
		if (parent)
			return parent;
	}

	/* if free parent not found - add one */
	parent = aggnode;
	for (n = aggl + 1; n < vsil; n++) {
		u16 num_nodes_added;
		u32 first_teid;
		int err;

		err = ice_sched_add_nodes_to_layer(pi, tc_node, parent, n,
						   num_nodes[n], &first_teid,
						   &num_nodes_added);
		if (err || num_nodes[n] != num_nodes_added)
			return NULL;

		if (num_nodes_added)
			parent = ice_sched_find_node_by_teid(tc_node,
							     first_teid);
		else
			parent = parent->children[0];
		if (!parent) {
			dev_warn(dev, "Failure to add new parent for LAG move\n");
			return parent;
		}
	}

	return parent;
}

/**
 * ice_is_bond_rdma_cap - check bond netdevs for RDMA compliance
 * @lag: pointer to local lag struct
 */
static bool ice_is_bond_rdma_cap(struct ice_lag *lag)
{
	struct list_head *tmp;

	list_for_each(tmp, lag->netdev_head) {
		struct ice_dcbx_cfg *dcb_cfg, *peer_dcb_cfg;
		struct ice_lag_netdev_list *entry;
		struct ice_netdev_priv *peer_np;
		struct net_device *peer_netdev;
		struct ice_vsi *vsi, *peer_vsi;

		entry = list_entry(tmp, struct ice_lag_netdev_list, node);
		peer_netdev = entry->netdev;
		/* non ice netdevs can't be used for RDMA */
		if (!netif_is_ice(peer_netdev)) {
			netdev_info(lag->netdev, "Found non-ice netdev %s\n",
				    netdev_name(peer_netdev));
			return false;
		}

		peer_np = netdev_priv(peer_netdev);
		vsi = ice_get_main_vsi(lag->pf);
		peer_vsi = peer_np->vsi;

		/* interfaces on different devices cannot be used for RDMA */
		if (lag->pf->pdev->bus != peer_vsi->back->pdev->bus ||
		    lag->pf->pdev->slot != peer_vsi->back->pdev->slot) {
			netdev_info(lag->netdev, "Found netdev %s on different device\n",
				    netdev_name(peer_netdev));
			return false;
		}

		dcb_cfg = &vsi->port_info->qos_cfg.local_dcbx_cfg;
		peer_dcb_cfg = &peer_vsi->port_info->qos_cfg.local_dcbx_cfg;

		/* interfaces with different DCB config cannot be used for
		 * RDMA
		 */
		if (memcmp(dcb_cfg, peer_dcb_cfg,
			   sizeof(struct ice_dcbx_cfg))) {
			netdev_info(lag->netdev, "Found netdev %s with different DCB config\n",
				    netdev_name(peer_netdev));
			return false;
		}
	}

	return true;
}

/**
 * ice_lag_eval_rdma - plug or unplug RDMA based on the current bond members
 * @lag: LAG struct of the primary interface
 * Returns true if the aggregate may use RDMA, false otherwise.
 */
static bool ice_lag_eval_rdma(struct ice_lag *lag)
{
	struct iidc_core_dev_info *cdev;

	cdev = ICE_FIND_CDEV_INFO(lag->pf, IIDC_RDMA_ID);
	if (!cdev)
		return true;

	if (cdev->rdma_protocol != IIDC_RDMA_PROTOCOL_ROCEV2)
		goto unplug_out;

	if (!ice_is_bond_rdma_cap(lag))
		goto unplug_out;

	ice_set_rdma_cap(lag->pf);
	if (!ice_is_reset_in_progress(lag->pf->state))
		ice_plug_aux_dev_lock(cdev, IIDC_RDMA_ROCE_NAME, lag);

	return true;

unplug_out:
	ice_clear_rdma_cap(lag->pf);
	ice_unplug_aux_dev_lock(cdev, lag);
	return false;
}

/**
 * ice_lag_chk_rdma - verify aggregate valid to support RDMA
 * @lag: LAG struct for this interface
 * @ptr: opaque data for netdev event info
 * Returns true on verification success or when further verification is not
 * required, or false on fail.
 */
static bool ice_lag_chk_rdma(struct ice_lag *lag, void *ptr)
{
	struct net_device *event_netdev, *event_upper;

	/* if we are not primary, or this event for a netdev not in our
	 * bond, then we don't need to evaluate.
	 */
	if (!lag->primary)
		return true;

	event_netdev = netdev_notifier_info_to_dev(ptr);
	rcu_read_lock();
	event_upper = netdev_master_upper_dev_get_rcu(event_netdev);
	rcu_read_unlock();
	if (event_upper != lag->upper_netdev)
		return true;

	return ice_lag_eval_rdma(lag);
}

/**
 * ice_lag_move_vf_node_tc - move scheduling nodes for one VF on one TC
 * @lag: lag info struct
 * @oldport: lport of previous nodes location
 * @newport: lport of destination nodes location
 * @vsi_num: array index of VSI in PF space
 * @tc: traffic class to move
 */
static void
ice_lag_move_vf_node_tc(struct ice_lag *lag, u8 oldport, u8 newport,
			u16 vsi_num, u8 tc)
{
	DEFINE_RAW_FLEX(struct ice_aqc_move_elem, buf, teid, 1);
	struct device *dev = ice_pf_to_dev(lag->pf);
	u16 numq, valq, num_moved, qbuf_size;
	u16 buf_size = __struct_size(buf);
	struct ice_aqc_cfg_txqs_buf *qbuf;
	struct ice_sched_node *n_prt;
	struct ice_hw *new_hw = NULL;
	__le32 teid, parent_teid;
	struct ice_vsi_ctx *ctx;
	u32 tmp_teid;

	ctx = ice_get_vsi_ctx(&lag->pf->hw, vsi_num);
	if (!ctx) {
		dev_warn(dev, "Unable to locate VSI context for LAG failover\n");
		return;
	}

	/* check to see if this VF is enabled on this TC */
	if (!ctx->sched.vsi_node[tc])
		return;

	/* locate HW struct for destination port */
	new_hw = ice_lag_find_hw_by_lport(lag, newport);
	if (!new_hw) {
		dev_warn(dev, "Unable to locate HW struct for LAG node destination\n");
		return;
	}

	numq = ctx->num_lan_q_entries[tc];
	teid = ctx->sched.vsi_node[tc]->info.node_teid;
	tmp_teid = le32_to_cpu(teid);
	parent_teid = ctx->sched.vsi_node[tc]->info.parent_teid;
	/* if no teid assigned or numq == 0, then this TC is not active */
	if (!tmp_teid || !numq)
		return;

	/* suspend VSI subtree for Traffic Class "tc" on
	 * this VF's VSI
	 */
	if (ice_sched_suspend_resume_elems(&lag->pf->hw, 1, &tmp_teid, true))
		dev_dbg(dev, "Problem suspending traffic for LAG node move\n");

	/* reconfigure all VF's queues on this Traffic Class
	 * to new port
	 */
	qbuf_size = struct_size(qbuf, queue_info, numq);
	qbuf = kzalloc(qbuf_size, GFP_KERNEL);
	if (!qbuf) {
		dev_warn(dev, "Failure allocating memory for VF queue recfg buffer\n");
		goto resume_traffic;
	}

	/* add the per queue info for the reconfigure command buffer */
	valq = ice_lag_qbuf_recfg(&lag->pf->hw, qbuf, vsi_num, numq, tc);
	if (!valq) {
		dev_dbg(dev, "No valid queues found for LAG failover\n");
		goto qbuf_none;
	}

	if (ice_aq_cfg_lan_txq(&lag->pf->hw, qbuf, qbuf_size, valq, oldport,
			       newport, ICE_AQC_Q_CFG_TC_CHNG, NULL)) {
		dev_warn(dev, "Failure to configure queues for LAG failover\n");
		goto qbuf_err;
	}

qbuf_none:
	kfree(qbuf);

	/* find new parent in destination port's tree for VF VSI node on this
	 * Traffic Class
	 */
	n_prt = ice_lag_get_sched_parent(new_hw, tc);
	if (!n_prt)
		goto resume_traffic;

	/* Move Vf's VSI node for this TC to newport's scheduler tree */
	buf->hdr.src_parent_teid = parent_teid;
	buf->hdr.dest_parent_teid = n_prt->info.node_teid;
	buf->hdr.num_elems = cpu_to_le16(1);
	buf->hdr.mode = ICE_AQC_MOVE_ELEM_MODE_KEEP_OWN;
	buf->teid[0] = teid;

	if (ice_aq_move_sched_elems(&lag->pf->hw, 1, buf, buf_size, &num_moved,
				    NULL))
		dev_warn(dev, "Failure to move VF nodes for failover\n");
	else
		ice_sched_update_parent(n_prt, ctx->sched.vsi_node[tc]);

	goto resume_traffic;

qbuf_err:
	kfree(qbuf);

resume_traffic:
	/* restart traffic for VSI node */
	if (ice_sched_suspend_resume_elems(&lag->pf->hw, 1, &tmp_teid, false))
		dev_dbg(dev, "Problem restarting traffic for LAG node move\n");
}

/**
 * ice_lag_build_netdev_list - populate the lag struct's netdev list
 * @lag: local lag struct
 * @ndlist: pointer to netdev list to populate
 */
static void ice_lag_build_netdev_list(struct ice_lag *lag,
				      struct ice_lag_netdev_list *ndlist)
{
	struct net_device *upper, *tmp_nd;
	struct ice_lag_netdev_list *nl;

	INIT_LIST_HEAD(&ndlist->node);
	rcu_read_lock();
	upper = ice_lag_upper_rcu(lag);
	if (!upper)
		goto unlock;

	for_each_netdev_in_bond_rcu(upper, tmp_nd) {
		nl = kzalloc(sizeof(*nl), GFP_ATOMIC);
		if (!nl)
			break;

		nl->netdev = tmp_nd;
		list_add(&nl->node, &ndlist->node);
	}
unlock:
	rcu_read_unlock();
	lag->netdev_head = &ndlist->node;
}

/**
 * ice_lag_destroy_netdev_list - free lag struct's netdev list
 * @lag: pointer to local lag struct
 * @ndlist: pointer to lag struct netdev list
 */
static void ice_lag_destroy_netdev_list(struct ice_lag *lag,
					struct ice_lag_netdev_list *ndlist)
{
	struct ice_lag_netdev_list *entry, *n;

	rcu_read_lock();
	list_for_each_entry_safe(entry, n, &ndlist->node, node) {
		list_del(&entry->node);
		kfree(entry);
	}
	rcu_read_unlock();
	lag->netdev_head = NULL;
}

/**
 * ice_lag_move_single_vf_nodes - Move Tx scheduling nodes for single VF
 * @lag: primary interface LAG struct
 * @oldport: lport of previous interface
 * @newport: lport of destination interface
 * @vsi_num: SW index of VF's VSI
 */
static void
ice_lag_move_single_vf_nodes(struct ice_lag *lag, u8 oldport, u8 newport,
			     u16 vsi_num)
{
	u8 tc;

	ice_for_each_traffic_class(tc)
		ice_lag_move_vf_node_tc(lag, oldport, newport, vsi_num, tc);
}

/**
 * ice_lag_move_vf_nodes - move Tx scheduling nodes for all VFs to new port
 * @lag: lag info struct
 * @oldport: lport of previous interface
 * @newport: lport of destination interface
 */
static void ice_lag_move_vf_nodes(struct ice_lag *lag, u8 oldport, u8 newport)
{
	struct ice_pf *pf;
	int i;

	if (!lag->primary)
		return;

	pf = lag->pf;
	ice_for_each_vsi(pf, i)
		if (pf->vsi[i] && pf->vsi[i]->type == ICE_VSI_VF)
			ice_lag_move_single_vf_nodes(lag, oldport, newport, i);
}

/**
 * ice_lag_move_vf_nodes_cfg - move vf nodes outside LAG netdev event context
 * @lag: local lag struct
 * @src_prt: lport value for source port
 * @dst_prt: lport value for destination port
 *
 * This function is used to move nodes during an out-of-netdev-event situation,
 * primarily when the driver needs to reconfigure or recreate resources.
 *
 * Must be called while holding the lag_mutex to avoid lag events from
 * processing while out-of-sync moves are happening.  Also, paired moves,
 * such as used in a reset flow, should both be called under the same mutex
 * lock to avoid changes between start of reset and end of reset.
 */
void ice_lag_move_vf_nodes_cfg(struct ice_lag *lag, u8 src_prt, u8 dst_prt)
{
	struct ice_lag_netdev_list ndlist;

	ice_lag_build_netdev_list(lag, &ndlist);
	ice_lag_move_vf_nodes(lag, src_prt, dst_prt);
	ice_lag_destroy_netdev_list(lag, &ndlist);
}

/**
 * ice_lag_prepare_vf_reset - helper to adjust vf lag for reset
 * @lag: lag struct for interface that owns VF
 *
 * Context: must be called with the lag_mutex lock held.
 *
 * Return: active lport value or ICE_LAG_INVALID_PORT if nothing moved.
 */
u8 ice_lag_prepare_vf_reset(struct ice_lag *lag)
{
	u8 pri_prt, act_prt = ICE_LAG_INVALID_PORT;

	if (lag && lag->bonded && lag->primary && lag->upper_netdev) {
		if (!lag->bond_aa) {
			pri_prt = lag->pf->hw.port_info->lport;
			act_prt = lag->active_port;
			if (act_prt != pri_prt &&
			    act_prt != ICE_LAG_INVALID_PORT)
				ice_lag_move_vf_nodes_cfg(lag, act_prt,
							  pri_prt);
			else
				act_prt = ICE_LAG_INVALID_PORT;
		} else {
			if (lag->port_bitmap & ICE_LAGS_M) {
				lag->port_bitmap &= ~ICE_LAGS_M;
				ice_lag_sriov_aa_failover(lag,
							  ICE_LAGP_IDX, NULL);
				lag->port_bitmap |= ICE_LAGS_M;
			}
		}
	}

	return act_prt;
}

/**
 * ice_lag_complete_vf_reset - helper for lag after reset
 * @lag: lag struct for primary interface
 * @act_prt: which port should be active for lag
 *
 * Context: must be called while holding the lag_mutex.
 */
void ice_lag_complete_vf_reset(struct ice_lag *lag, u8 act_prt)
{
	u8 pri_prt;

	if (lag && lag->bonded && lag->primary) {
		if (!lag->bond_aa) {
			pri_prt = lag->pf->hw.port_info->lport;
			if (act_prt != ICE_LAG_INVALID_PORT)
				ice_lag_move_vf_nodes_cfg(lag, pri_prt,
							  act_prt);
		} else {
			ice_lag_sriov_aa_failover(lag, ICE_LAGS_IDX, NULL);
		}
	}
}

/**
 * ice_lag_info_event - handle NETDEV_BONDING_INFO event
 * @lag: LAG info struct
 * @ptr: opaque data pointer
 *
 * ptr is to be cast to (netdev_notifier_bonding_info *)
 */
static void ice_lag_info_event(struct ice_lag *lag, void *ptr)
{
	struct netdev_notifier_bonding_info *info =
ptr;
	struct netdev_bonding_info *bonding_info;
	struct net_device *event_netdev;
	const char *lag_netdev_name;

	event_netdev = netdev_notifier_info_to_dev(ptr);
	if (!netif_is_ice(event_netdev))
		return;

	lag_netdev_name = netdev_name(lag->netdev);
	bonding_info = &info->bonding_info;

	if (event_netdev != lag->netdev || !lag->bonded || !lag->upper_netdev)
		return;

	if (strcmp(bonding_info->slave.slave_name, lag_netdev_name)) {
		netdev_dbg(lag->netdev, "Bonding event recv, but secondary info not for us\n");
		goto lag_out;
	}

lag_out:
	ice_display_lag_info(lag);
}

/**
 * ice_lag_config_eswitch - configure eswitch to work with LAG
 * @lag: LAG info struct
 * @netdev: active network interface device struct
 *
 * Updates all port representors in eswitch to use @netdev for Tx.
 *
 * Configures the netdev to keep dst metadata (also used in representor Tx).
 * This is required for an uplink without switchdev mode configured.
 */
static void ice_lag_config_eswitch(struct ice_lag *lag,
				   struct net_device *netdev)
{
	struct radix_tree_iter id;
	struct ice_repr *repr;
	void __rcu **slot;

	rcu_read_lock();
	radix_tree_for_each_slot(slot, &lag->pf->eswitch.reprs, &id, 0) {
		repr = (struct ice_repr *)radix_tree_deref_slot(slot);
		repr->dst->u.port_info.lower_dev = netdev;
	}
	rcu_read_unlock();

	netif_keep_dst(netdev);
}

/**
 * ice_lag_aa_qbuf_recfg - fill a single queue buffer for recfg cmd
 * @hw: HW struct that contains the queue context
 * @qbuf: pointer to single queue buffer
 * @vsi_num: index of the VF VSI in PF space
 * @qnum: queue index
 *
 * Return: Zero on success, error code on failure.
 */
static int
ice_lag_aa_qbuf_recfg(struct ice_hw *hw, struct ice_aqc_cfg_txqs_buf *qbuf,
		      u16 vsi_num, int qnum)
{
	struct ice_pf *pf = hw->back;
	struct ice_q_ctx *q_ctx;
	u16 q_id;

	q_ctx = ice_get_lan_q_ctx(hw, vsi_num, 0, qnum);
	if (!q_ctx) {
		dev_dbg(ice_hw_to_dev(hw), "LAG queue %d no Q context\n", qnum);
		return -ENOENT;
	}

	if (q_ctx->q_teid == ICE_INVAL_TEID) {
		dev_dbg(ice_hw_to_dev(hw), "LAG queue %d INVAL TEID\n", qnum);
		return -EINVAL;
	}

	if (q_ctx->q_handle == ICE_INVAL_Q_HANDLE) {
		dev_dbg(ice_hw_to_dev(hw), "LAG queue %d INVAL Q HANDLE\n",
			qnum);
		return -EINVAL;
	}

	q_id = pf->vsi[vsi_num]->txq_map[q_ctx->q_handle];
	qbuf->queue_info[0].q_handle = cpu_to_le16(q_id);
	qbuf->queue_info[0].tc = 0;
	qbuf->queue_info[0].q_teid = cpu_to_le32(q_ctx->q_teid);

	return 0;
}

/**
 * ice_lag_aa_move_vf_qs - Move some/all VF queues to destination
 * @lag: primary interface's lag struct
 * @dest: index of destination port
 * @vsi_num: index of VF VSI in PF space
 * @all: if true move all queues to destination
 * @odd: VF wide q indicator for odd/even
 * @e_pf: PF struct for the event interface
 *
 * the parameter "all" is to control whether we are splitting the queues
 * between two interfaces or moving them all to the destination interface
 */
static void ice_lag_aa_move_vf_qs(struct ice_lag *lag, u8 dest, u16 vsi_num,
				  bool all, bool *odd, struct ice_pf *e_pf)
{
	DEFINE_RAW_FLEX(struct ice_aqc_cfg_txqs_buf, qbuf, queue_info, 1);
	struct ice_hw *old_hw, *new_hw, *pri_hw, *sec_hw;
	struct device *dev = ice_pf_to_dev(lag->pf);
	struct ice_vsi_ctx *pv_ctx, *sv_ctx;
	struct ice_lag_netdev_list ndlist;
	u16 num_q, qbuf_size, sec_vsi_num;
	u8 pri_lport, sec_lport;
	u32 pvf_teid, svf_teid;
	u16 vf_id;

	vf_id = lag->pf->vsi[vsi_num]->vf->vf_id;
	/* If sec_vf[] not defined, then no second interface to share with */
	if (lag->sec_vf[vf_id])
		sec_vsi_num = lag->sec_vf[vf_id]->idx;
	else
		return;

	pri_lport = lag->bond_lport_pri;
	sec_lport = lag->bond_lport_sec;

	if (pri_lport == ICE_LAG_INVALID_PORT ||
	    sec_lport == ICE_LAG_INVALID_PORT)
		return;

	if (!e_pf)
		ice_lag_build_netdev_list(lag, &ndlist);

	pri_hw = &lag->pf->hw;
	if (e_pf && lag->pf != e_pf)
		sec_hw = &e_pf->hw;
	else
		sec_hw = ice_lag_find_hw_by_lport(lag, sec_lport);

	if (!pri_hw || !sec_hw)
		return;

	if (dest == ICE_LAGP_IDX) {
		struct ice_vsi *vsi;

		vsi = ice_get_main_vsi(lag->pf);
		if (!vsi)
			return;

		old_hw = sec_hw;
		new_hw = pri_hw;
		ice_lag_config_eswitch(lag, vsi->netdev);
	} else {
		struct ice_pf *sec_pf = sec_hw->back;
		struct ice_vsi *vsi;

		vsi = ice_get_main_vsi(sec_pf);
		if (!vsi)
			return;

		old_hw = pri_hw;
		new_hw = sec_hw;
		ice_lag_config_eswitch(lag, vsi->netdev);
	}

	pv_ctx = ice_get_vsi_ctx(pri_hw, vsi_num);
	if (!pv_ctx) {
		dev_warn(dev, "Unable to locate primary VSI %d context for LAG failover\n",
			 vsi_num);
		return;
	}

	sv_ctx = ice_get_vsi_ctx(sec_hw, sec_vsi_num);
	if (!sv_ctx) {
		dev_warn(dev, "Unable to locate secondary VSI %d context for LAG failover\n",
			 vsi_num);
		return;
	}

	num_q = pv_ctx->num_lan_q_entries[0];
	qbuf_size = __struct_size(qbuf);

	/* Suspend traffic for primary VSI VF */
	pvf_teid = le32_to_cpu(pv_ctx->sched.vsi_node[0]->info.node_teid);
	ice_sched_suspend_resume_elems(pri_hw, 1, &pvf_teid, true);

	/* Suspend traffic for secondary VSI VF */
	svf_teid = le32_to_cpu(sv_ctx->sched.vsi_node[0]->info.node_teid);
	ice_sched_suspend_resume_elems(sec_hw, 1, &svf_teid, true);

	for (int i = 0; i < num_q; i++) {
		struct ice_sched_node *n_prt, *q_node, *parent;
		struct ice_port_info *pi, *new_pi;
		struct ice_vsi_ctx *src_ctx;
		struct ice_sched_node *p;
		struct ice_q_ctx *q_ctx;
		u16 dst_vsi_num;

		pi = old_hw->port_info;
		new_pi = new_hw->port_info;

		*odd = !(*odd);
		if ((dest == ICE_LAGP_IDX && *odd && !all) ||
		    (dest == ICE_LAGS_IDX && !(*odd) && !all) ||
		    lag->q_home[vf_id][i] == dest)
			continue;

		if (dest == ICE_LAGP_IDX)
			dst_vsi_num = vsi_num;
		else
			dst_vsi_num = sec_vsi_num;

		n_prt = ice_sched_get_free_qparent(new_hw->port_info,
						   dst_vsi_num, 0,
						   ICE_SCHED_NODE_OWNER_LAN);
		if (!n_prt)
			continue;

		q_ctx = ice_get_lan_q_ctx(pri_hw, vsi_num, 0, i);
		if (!q_ctx)
			continue;

		if (dest == ICE_LAGP_IDX)
			src_ctx = sv_ctx;
		else
			src_ctx = pv_ctx;

		q_node = ice_sched_find_node_by_teid(src_ctx->sched.vsi_node[0],
						     q_ctx->q_teid);
		if (!q_node)
			continue;

		qbuf->src_parent_teid = q_node->info.parent_teid;
		qbuf->dst_parent_teid = n_prt->info.node_teid;

		/* Move the node in the HW/FW */
		if (ice_lag_aa_qbuf_recfg(pri_hw, qbuf, vsi_num, i))
			continue;

		if (dest == ICE_LAGP_IDX)
			ice_aq_cfg_lan_txq(pri_hw, qbuf, qbuf_size, 1,
					   sec_lport, pri_lport,
					   ICE_AQC_Q_CFG_MOVE_TC_CHNG,
					   NULL);
		else
			ice_aq_cfg_lan_txq(pri_hw, qbuf, qbuf_size, 1,
					   pri_lport, sec_lport,
					   ICE_AQC_Q_CFG_MOVE_TC_CHNG,
					   NULL);

		/* Move the node in the SW */
		parent = q_node->parent;
		if (!parent)
			continue;

		for (int n = 0; n < parent->num_children; n++) {
			int j;

			if (parent->children[n] != q_node)
				continue;

			for (j = n + 1; j < parent->num_children; j++) {
				parent->children[j - 1] =
					parent->children[j];
			}
			parent->children[j - 1] = NULL;
			parent->num_children--;
			break;
		}

		p = pi->sib_head[0][q_node->tx_sched_layer];
		while (p) {
			if (p->sibling == q_node) {
				p->sibling = q_node->sibling;
				break;
			}
			p = p->sibling;
		}

		if (pi->sib_head[0][q_node->tx_sched_layer] == q_node)
			pi->sib_head[0][q_node->tx_sched_layer] =
				q_node->sibling;

		q_node->parent = n_prt;
		q_node->info.parent_teid = n_prt->info.node_teid;
		q_node->sibling = NULL;
		p = new_pi->sib_head[0][q_node->tx_sched_layer];
		if (p) {
			while (p) {
				if (!p->sibling) {
					p->sibling = q_node;
					break;
				}
				p = p->sibling;
			}
		} else {
			new_pi->sib_head[0][q_node->tx_sched_layer] =
				q_node;
		}

		n_prt->children[n_prt->num_children++] = q_node;
		lag->q_home[vf_id][i] = dest;
	}

	ice_sched_suspend_resume_elems(pri_hw, 1, &pvf_teid, false);
	ice_sched_suspend_resume_elems(sec_hw, 1, &svf_teid, false);

	if (!e_pf)
		ice_lag_destroy_netdev_list(lag, &ndlist);
}

/**
 * ice_lag_sriov_aa_failover - move VF queues in A/A mode in SR-IOV bond
 * @lag: primary lag struct
 * @dest: index of destination port
 * @e_pf: PF struct for event port
 */
void ice_lag_sriov_aa_failover(struct ice_lag *lag, u8 dest,
			       struct ice_pf *e_pf)
{
	bool odd = true, all = false;
	int i;

	/* Primary can be a target if down (cleanup), but secondary can't */
	if (dest == ICE_LAGS_IDX && !(lag->port_bitmap & ICE_LAGS_M))
		return;

	/* Move all queues to a destination if only one port is active,
	 * or no ports are active and dest is primary.
	 */
	if ((lag->port_bitmap ^ (ICE_LAGP_M | ICE_LAGS_M)) ||
	    (!lag->port_bitmap && dest == ICE_LAGP_IDX))
		all = true;

	ice_for_each_vsi(lag->pf, i)
		if (lag->pf->vsi[i] && lag->pf->vsi[i]->type == ICE_VSI_VF)
			ice_lag_aa_move_vf_qs(lag, dest, i, all, &odd, e_pf);
}

/**
 * ice_lag_reclaim_vf_tc - move scheduling nodes back to primary interface
 * @lag: primary interface lag struct
 * @src_hw: HW struct current node location
 * @vsi_num: VSI index in PF space
 * @tc: traffic class to move
 */
static void
ice_lag_reclaim_vf_tc(struct ice_lag *lag, struct ice_hw *src_hw, u16 vsi_num,
		      u8 tc)
{
	DEFINE_RAW_FLEX(struct ice_aqc_move_elem, buf, teid, 1);
	struct device *dev = ice_pf_to_dev(lag->pf);
	u16 numq, valq, num_moved, qbuf_size;
	u16 buf_size = __struct_size(buf);
	struct ice_aqc_cfg_txqs_buf *qbuf;
	struct ice_hw *hw = &lag->pf->hw;
	struct ice_sched_node *n_prt;
	__le32 teid, parent_teid;
	struct ice_vsi_ctx *ctx;
	u32 tmp_teid;

	ctx = ice_get_vsi_ctx(hw, vsi_num);
	if (!ctx) {
		dev_warn(dev, "Unable to locate VSI context for LAG reclaim\n");
		return;
	}

	/* check to see if this VF is enabled on this TC */
	if (!ctx->sched.vsi_node[tc])
		return;

	numq = ctx->num_lan_q_entries[tc];
	teid = ctx->sched.vsi_node[tc]->info.node_teid;
	tmp_teid = le32_to_cpu(teid);
	parent_teid = ctx->sched.vsi_node[tc]->info.parent_teid;

	/* if !teid or !numq, then this TC is not active */
	if (!tmp_teid || !numq)
		return;

	/* suspend traffic */
	if (ice_sched_suspend_resume_elems(hw, 1, &tmp_teid, true))
		dev_dbg(dev, "Problem suspending traffic for LAG node move\n");

	/* reconfig queues for new port */
	qbuf_size = struct_size(qbuf, queue_info, numq);
	qbuf = kzalloc(qbuf_size, GFP_KERNEL);
	if (!qbuf) {
		dev_warn(dev, "Failure allocating memory for VF queue recfg buffer\n");
		goto resume_reclaim;
	}

	/* add the per queue info for the reconfigure command buffer */
	valq = ice_lag_qbuf_recfg(hw, qbuf, vsi_num, numq, tc);
	if (!valq) {
		dev_dbg(dev, "No valid queues found for LAG reclaim\n");
		goto reclaim_none;
	}

	if (ice_aq_cfg_lan_txq(hw, qbuf, qbuf_size, numq,
			       src_hw->port_info->lport, hw->port_info->lport,
			       ICE_AQC_Q_CFG_TC_CHNG, NULL)) {
		dev_warn(dev, "Failure to configure queues for LAG failover\n");
		goto reclaim_qerr;
	}

reclaim_none:
	kfree(qbuf);

	/* find parent in primary tree */
	n_prt = ice_lag_get_sched_parent(hw, tc);
	if (!n_prt)
		goto resume_reclaim;

	/* Move node to new parent */
	buf->hdr.src_parent_teid = parent_teid;
	buf->hdr.dest_parent_teid = n_prt->info.node_teid;
	buf->hdr.num_elems = cpu_to_le16(1);
	buf->hdr.mode = ICE_AQC_MOVE_ELEM_MODE_KEEP_OWN;
	buf->teid[0] = teid;

	if (ice_aq_move_sched_elems(&lag->pf->hw, 1, buf, buf_size, &num_moved,
				    NULL))
		dev_warn(dev, "Failure to move VF nodes for LAG reclaim\n");
	else
		ice_sched_update_parent(n_prt, ctx->sched.vsi_node[tc]);

	goto resume_reclaim;

reclaim_qerr:
	kfree(qbuf);

resume_reclaim:
	/* restart traffic */
	if (ice_sched_suspend_resume_elems(hw, 1, &tmp_teid, false))
		dev_warn(dev, "Problem restarting traffic for LAG node reclaim\n");
}

/**
 * ice_lag_reclaim_vf_nodes - When interface leaving bond primary reclaims nodes
 * @lag: primary interface lag struct
 * @src_hw: HW struct for current node location
 */
static void
ice_lag_reclaim_vf_nodes(struct ice_lag *lag, struct ice_hw *src_hw)
{
	struct ice_pf *pf;
	int i, tc;

	if (!lag->primary || !src_hw)
		return;

	pf = lag->pf;
	ice_for_each_vsi(pf, i)
		if (pf->vsi[i] && pf->vsi[i]->type == ICE_VSI_VF)
			ice_for_each_traffic_class(tc)
				ice_lag_reclaim_vf_tc(lag, src_hw, i, tc);
}

/**
 * ice_lag_move_node - move scheduling node for RDMA LAG failover
 * @lag: lag info struct
 * @oldport: number of previous active port
 * @newport: number of new active port
 * @tc: traffic class of the qset node to move
 * @teid: id of node that is moving
 * @qs_handle: qset handle in rdma space
 */
int
ice_lag_move_node(struct ice_lag *lag, u8 oldport, u8 newport, u8 tc, u32 teid,
		  u16 qs_handle)
{
	struct ice_hw *old_hw = NULL, *new_hw = NULL;
	u16 max_rdmaqs[ICE_MAX_TRAFFIC_CLASS] = {};
	struct ice_aqc_move_rdma_qset_buffer *buf;
	struct ice_sched_node *node, *new_parent;
	struct ice_aqc_move_rdma_qset_cmd *cmd;
	struct ice_vsi *new_vsi = NULL;
	struct net_device *tmp_nd;
	struct ice_aq_desc desc;
	int err;

	max_rdmaqs[tc]++;

	/* locate the HW struct for old and new ports */
	rcu_read_lock();
	for_each_netdev_rcu(&init_net, tmp_nd) {
		struct ice_netdev_priv *tmp_ndp;
		struct ice_lag *tmp_lag;
		struct ice_vsi *tmp_vsi;
		struct ice_hw *tmp_hw;

		if (!netif_is_ice(tmp_nd))
			continue;

		tmp_ndp = netdev_priv(tmp_nd);
		tmp_vsi = tmp_ndp->vsi;
		tmp_lag = tmp_vsi->back->lag;
		/* a leaving member's bond ID is already cleared */
		if (!tmp_lag || !tmp_lag->bonded ||
		    tmp_lag->upper_netdev != lag->upper_netdev)
			continue;

		tmp_hw = &tmp_vsi->back->hw;
		if (tmp_hw->port_info->lport == oldport)
			old_hw = tmp_hw;

		if (tmp_hw->port_info->lport == newport) {
			new_vsi = tmp_vsi;
			new_hw = tmp_hw;
		}
	}
	rcu_read_unlock();

	if (!old_hw || !new_hw || !new_vsi) {
		dev_warn(ice_pf_to_dev(lag->pf),
			 "Could not locate resources to move node\n");
		return -EINVAL;
	}

	/* a reset frees the node, and the rebuild forgets it */
	if (ice_is_reset_in_progress(((struct ice_pf *)old_hw->back)->state) ||
	    ice_is_reset_in_progress(((struct ice_pf *)new_hw->back)->state))
		return -EBUSY;

	node = ice_sched_find_node_by_teid(old_hw->port_info->root, teid);
	if (!node) {
		dev_dbg(ice_pf_to_dev(lag->pf),
			"did not find teid %d in old port, checking new\n",
			teid);
		node = ice_sched_find_node_by_teid(new_hw->port_info->root,
						   teid);
		if (!node) {
			dev_warn(ice_pf_to_dev(lag->pf),
				 "Failed to find TEID %d to move for TC %d\n",
				 teid, tc);
			return -EINVAL;
		}
	}

	err = ice_cfg_vsi_rdma(new_hw->port_info, new_vsi->idx,
			       new_vsi->tc_cfg.ena_tc, max_rdmaqs);
	if (err) {
		dev_warn(ice_pf_to_dev(lag->pf), "Failed configuring port RDMA\n");
		return err;
	}

	cmd = &desc.params.move_rdma_qset;
	ice_fill_dflt_direct_cmd_desc(&desc, ice_aqc_opc_move_rdma_qset);

	cmd->num_rdma_qset = 1;
	cmd->flags = ICE_AQC_PF_MODE_KEEP_OWNERSHIP;
	desc.flags |= cpu_to_le16(ICE_AQ_FLAG_RD);

	buf = kzalloc(ICE_LAG_SINGLE_FILTER_SIZE, GFP_ATOMIC);
	if (!buf)
		return -ENOMEM;

	new_parent = ice_sched_get_free_qparent(new_hw->port_info, new_vsi->idx,
						tc, ICE_SCHED_NODE_OWNER_RDMA);
	if (!new_parent) {
		dev_warn(ice_pf_to_dev(lag->pf), "Could not find free qparent\n");
		err = -EINVAL;
		goto node_move_err;
	}

	buf->src_parent_teid = node->info.parent_teid;
	buf->dest_parent_teid = new_parent->info.node_teid;
	buf->descs[0].qset_teid = cpu_to_le16(teid);
	buf->descs[0].tx_qset_id = cpu_to_le16(qs_handle);

	err = ice_aq_send_cmd(&lag->pf->hw, &desc, buf,
			      ICE_LAG_SINGLE_FILTER_SIZE, NULL);
	if (!err)
		ice_sched_update_parent(new_parent, node);
	else
		dev_warn(ice_pf_to_dev(lag->pf), "Failed to move LAG sched node\n");

node_move_err:
	kfree(buf);
	return err;
}

/**
 * ice_lag_move_nodes - move scheduling nodes for RDMA LAG failover
 * @lag: lag info struct
 * @oldport: number of previous active port
 * @newport: number of new active port
 */
static void ice_lag_move_nodes(struct ice_lag *lag, u8 oldport, u8 newport)
{
	int err;
	u8 i;

	ice_for_each_traffic_class(i)
		if (lag->rdma_qset[i].teid) {
			err = ice_lag_move_node(lag, oldport, newport, i,
						lag->rdma_qset[i].teid,
						lag->rdma_qset[i].qs_handle);
			if (err)
				dev_err(&lag->pf->pdev->dev, "Error moving qset for TC %d: %d\n",
					i, err);
		}
}

/**
 * ice_lag_reclaim_node - reclaim node for specific TC back to original owner
 * @lag: ice_lag struct for primary interface
 * @active_hw: ice_hw struct for the currently active interface
 * @tc: which TC to reclaim qset node for
 */
static int
ice_lag_reclaim_node(struct ice_lag *lag, struct ice_hw *active_hw, u8 tc)
{
	struct ice_aqc_move_rdma_qset_buffer *buf;
	struct ice_sched_node *node, *new_parent;
	struct ice_aqc_move_rdma_qset_cmd *cmd;
	struct ice_aq_desc desc;
	struct ice_hw *prim_hw;
	int err;

	prim_hw = &lag->pf->hw;
	/* a failover re-parented the node into the active port's tree */
	node = ice_sched_find_node_by_teid(active_hw->port_info->root,
					   lag->rdma_qset[tc].teid);
	if (!node)
		node = ice_sched_find_node_by_teid(prim_hw->port_info->root,
						   lag->rdma_qset[tc].teid);
	if (!node) {
		dev_warn(ice_pf_to_dev(lag->pf), "Cannot find node to reclaim for TC %d\n",
			 tc);
		return -EINVAL;
	}

	cmd = &desc.params.move_rdma_qset;
	ice_fill_dflt_direct_cmd_desc(&desc, ice_aqc_opc_move_rdma_qset);

	cmd->num_rdma_qset = 1;
	cmd->flags = ICE_AQC_PF_MODE_KEEP_OWNERSHIP;
	desc.flags |= cpu_to_le16(ICE_AQ_FLAG_RD);

	new_parent = ice_sched_get_free_qparent(prim_hw->port_info,
						ice_get_main_vsi(lag->pf)->idx,
						tc, ICE_SCHED_NODE_OWNER_RDMA);
	if (!new_parent) {
		dev_warn(ice_pf_to_dev(lag->pf), "Could not find free qparent\n");
		return -EINVAL;
	}

	buf = kzalloc(ICE_LAG_SINGLE_FILTER_SIZE, GFP_ATOMIC);
	if (!buf)
		return -ENOMEM;

	buf->src_parent_teid = node->info.parent_teid;
	buf->dest_parent_teid = new_parent->info.node_teid;
	buf->descs[0].qset_teid = cpu_to_le16(lag->rdma_qset[tc].teid);
	buf->descs[0].tx_qset_id = cpu_to_le16(lag->rdma_qset[tc].qs_handle);

	err = ice_aq_send_cmd(&lag->pf->hw, &desc, buf,
			      ICE_LAG_SINGLE_FILTER_SIZE, NULL);
	if (!err)
		ice_sched_update_parent(new_parent, node);

	kfree(buf);
	return err;
}

/**
 * ice_lag_reclaim_nodes - helper function to reclaim nodes back to originator
 * @lag: ice_lag struct for primary interface
 * @active_hw: ice_hw struct for the currently active interface
 */
static void ice_lag_reclaim_nodes(struct ice_lag *lag, struct ice_hw *active_hw)
{
	u8 tc;

	ice_for_each_traffic_class(tc)
		if (lag->rdma_qset[tc].teid) {
			if (ice_lag_reclaim_node(lag, active_hw, tc))
				dev_err(ice_pf_to_dev(lag->pf), "Error reclaiming qset for TC %d\n",
					tc);
		}
}

/**
 * ice_lag_move_node_sync - move RDMA nodes out of sync with bonding events
 * @old_hw: HW struct where the node currently resides
 * @new_hw: HW struct where node is moving to
 * @new_vsi: new vsi that will be parent to node
 * @qset: params of the qset that is moving
 *
 * When qsets are allocated or freed on a bonded interface by the RDMA aux
 * driver making calls into the IDC interface, depending on the state of that
 * aggregate, it might be necessary to move the scheduleing nodes for that
 * qset to a different interfaces tree.  This happens without the advent of a
 * netdev bonding info event. ice_lag_move_node_sync will handle that case.
 */
int ice_lag_move_node_sync(struct ice_hw *old_hw, struct ice_hw *new_hw,
			   struct ice_vsi *new_vsi,
			   struct iidc_rdma_qset_params *qset)
{
	u16 max_rdmaqs[ICE_MAX_TRAFFIC_CLASS] = {};
	struct ice_aqc_move_rdma_qset_buffer *buf;
	struct ice_sched_node *node, *new_parent;
	struct ice_aqc_move_rdma_qset_cmd *cmd;
	struct ice_aq_desc desc;
	struct ice_hw *prim_hw;
	struct ice_pf *old_pf;
	int ret = 0;

	max_rdmaqs[qset->tc]++;

	node = ice_sched_find_node_by_teid(old_hw->port_info->root, qset->teid);
	if (!node) {
		node = ice_sched_find_node_by_teid(new_hw->port_info->root,
						   qset->teid);
		if (!node)
			return -ENOMEM;
	}

	cmd = &desc.params.move_rdma_qset;
	ice_fill_dflt_direct_cmd_desc(&desc, ice_aqc_opc_move_rdma_qset);
	cmd->num_rdma_qset = 1;
	cmd->flags = ICE_AQC_PF_MODE_KEEP_OWNERSHIP;
	desc.flags |= cpu_to_le16(ICE_AQ_FLAG_RD);

	buf = kzalloc(ICE_LAG_SINGLE_FILTER_SIZE, GFP_ATOMIC);
	if (!buf)
		return -ENOMEM;

	ice_cfg_vsi_rdma(new_hw->port_info, new_vsi->idx,
			 new_vsi->tc_cfg.ena_tc, max_rdmaqs);

	new_parent = ice_sched_get_free_qparent(new_hw->port_info, new_vsi->idx,
						qset->tc,
						ICE_SCHED_NODE_OWNER_RDMA);
	if (!new_parent) {
		ret = -ENOMEM;
		goto node_sync_out;
	}

	old_pf = old_hw->back;
	if (old_pf->lag->primary)
		prim_hw = old_hw;
	else
		prim_hw = new_hw;

	buf->src_parent_teid = node->info.parent_teid;
	buf->dest_parent_teid = new_parent->info.node_teid;
	buf->descs[0].qset_teid = cpu_to_le16(qset->teid);
	buf->descs[0].tx_qset_id = cpu_to_le16(qset->qs_handle);

	ret = ice_aq_send_cmd(prim_hw, &desc, buf, ICE_LAG_SINGLE_FILTER_SIZE,
			      NULL);
	if (ret)
		goto node_sync_out;

	node->info.parent_teid = new_parent->info.node_teid;

node_sync_out:
	kfree(buf);
	return ret;
}

/**
 * ice_lag_link - handle LAG link event
 * @lag: LAG info struct
 */
static void ice_lag_link(struct ice_lag *lag)
{
	struct iidc_core_dev_info *cdev;
	struct ice_pf *pf = lag->pf;

	if (lag->bonded)
		dev_warn(ice_pf_to_dev(pf), "%s Already part of a bond\n",
			 netdev_name(lag->netdev));

	cdev = ICE_FIND_CDEV_INFO(pf, IIDC_RDMA_ID);
	if (cdev && lag->primary) {
		cdev->rdma_active_port = lag->pf->hw.port_info->lport;
		/* the secondary's BONDING_INFO may be handled first */
		cdev->rdma_ports[ICE_LAGP_IDX] = lag->pf->hw.port_info->lport;
	}
	ice_clear_rdma_cap(pf);
	ice_unplug_aux_dev_lock(cdev, lag);

	lag->bonded = true;
	lag->need_fltr_cfg = true;
	netdev_info(lag->netdev, "Shared SR-IOV resources in bond are active\n");
}

/**
 * ice_lag_sriov_ab_unlink - handle unlink event for A/B SR-IOV bond
 * @lag: LAG info struct
 */
static void ice_lag_sriov_ab_unlink(struct ice_lag *lag)
{
	u8 pri_port, act_port, loc_port;
	struct ice_pf *pf = lag->pf;

	if (lag->primary) {
		act_port = lag->active_port;
		pri_port = lag->pf->hw.port_info->lport;
		if (act_port != pri_port && act_port != ICE_LAG_INVALID_PORT)
			ice_lag_move_vf_nodes(lag, act_port, pri_port);
	} else {
		struct ice_lag *primary_lag;

		primary_lag = ice_lag_find_member(lag, true);
		if (primary_lag) {
			act_port = primary_lag->active_port;
			loc_port = pf->hw.port_info->lport;
			if (act_port == loc_port &&
			    act_port != ICE_LAG_INVALID_PORT) {
				ice_lag_reclaim_vf_nodes(primary_lag,
							 &lag->pf->hw);
				primary_lag->active_port = ICE_LAG_INVALID_PORT;
			}
		}
	}
}

/**
 * ice_lag_ab_unlink - handle unlink event for A/B bond
 * @lag: LAG info struct
 */
static void ice_lag_ab_unlink(struct ice_lag *lag)
{
	if (!lag->bonded) {
		netdev_dbg(lag->netdev, "bonding unlink event on non-LAG netdev\n");
		return;
	}

	ice_lag_sriov_ab_unlink(lag);

	/* Config primary's eswitch back to normal operation. */
	if (lag->primary)
		ice_lag_config_eswitch(lag, lag->netdev);
}

/**
 * ice_lag_sriov_aa_unlink - handle unlink event for SR-IOV Active-Active bond
 * @lag: LAG info struct
 */
static void ice_lag_sriov_aa_unlink(struct ice_lag *lag)
{
	struct ice_lag *pri_lag;

	if (lag->primary) {
		pri_lag = lag;
		lag->port_bitmap &= ~ICE_LAGP_M;
	} else {
		pri_lag = ice_lag_find_member(lag, true);
		if (pri_lag)
			pri_lag->port_bitmap &= ICE_LAGS_M;
	}

	if (pri_lag) {
		ice_lag_sriov_aa_failover(pri_lag, ICE_LAGP_IDX, lag->pf);
		if (lag->primary)
			pri_lag->bond_lport_pri = ICE_LAG_INVALID_PORT;
		else
			pri_lag->bond_lport_sec = ICE_LAG_INVALID_PORT;
	}
}

/**
 * ice_lag_rdma_unlink - handle unlink event for RDMA bond
 * @lag: LAG info struct
 * @own_rdma: give the port its own RDMA device
 */
static void ice_lag_rdma_unlink(struct ice_lag *lag, bool own_rdma)
{
	struct iidc_core_dev_info *cdev;
	u8 pri_port, act_port, loc_port;
	struct ice_pf *pf = lag->pf;

	/* a member detached by a reset only lacks its own RDMA device */
	if (!lag->bonded)
		goto own;

	/* Unplug aux dev from aggregate interface if primary*/
	if (lag->primary) {
		cdev = ICE_FIND_CDEV_INFO(pf, IIDC_RDMA_ID);
		if (cdev) {
			ice_unplug_aux_dev_lock(cdev, lag);
			ice_clear_rdma_cap(pf);
			/* the secondary's unlink can no longer find this PF */
			cdev->rdma_active_port = ICE_LAG_INVALID_PORT;
			cdev->rdma_ports[ICE_LAGP_IDX] = IIDC_RDMA_INVALID_PORT;
			cdev->rdma_ports[ICE_LAGS_IDX] = IIDC_RDMA_INVALID_PORT;
			cdev->rdma_port_bitmap = 0;
			cdev->bond_aa = false;
		}
	} else {
		struct ice_lag *primary_lag;

		primary_lag = ice_lag_find_member(lag, true);
		if (primary_lag) {
			cdev = ICE_FIND_CDEV_INFO(primary_lag->pf,
						  IIDC_RDMA_ID);
			pri_port = primary_lag->pf->hw.port_info->lport;
			loc_port = pf->hw.port_info->lport;
			if (cdev) {
				act_port = cdev->rdma_active_port;
				if (cdev->bond_aa) {
					u8 port;

					port = IIDC_RDMA_PRIMARY_PORT;
					cdev->rdma_port_bitmap &=
						~IIDC_RDMA_SECONDARY_PORT;
					ice_lag_rdma_aa_failover(primary_lag,
								 pf, cdev,
								 port, true);
					cdev->rdma_ports[ICE_LAGS_IDX] =
						IIDC_RDMA_INVALID_PORT;
				} else {
					if (act_port == loc_port)
						ice_lag_move_nodes(primary_lag,
								   loc_port,
								   pri_port);
				}
			}
		}
	}

own:
	if (!own_rdma)
		return;

	ice_set_rdma_cap(pf);
	cdev = ICE_FIND_CDEV_INFO(pf, IIDC_RDMA_ID);
	if (cdev && !ice_is_reset_in_progress(lag->pf->state))
		ice_plug_aux_dev_lock(cdev, ice_rdma_aux_name(cdev), lag);
}

/**
 * ice_lag_rdma_rejoin - add a rejoined secondary to the bond's RDMA device
 * @lag: lag struct of the rejoined secondary
 * @p_lag: lag struct of the primary
 *
 * Counterpart of the secondary part of ice_lag_rdma_unlink(). The port is
 * normally added on its first BONDING_INFO after linking, which a rejoined
 * port does not get.
 */
static void ice_lag_rdma_rejoin(struct ice_lag *lag, struct ice_lag *p_lag)
{
	struct iidc_core_dev_info *cdev;

	cdev = ICE_FIND_CDEV_INFO(p_lag->pf, IIDC_RDMA_ID);
	if (!cdev || !cdev->bond_aa || !netif_carrier_ok(lag->netdev))
		return;

	cdev->rdma_port_bitmap |= IIDC_RDMA_SECONDARY_PORT;
	cdev->rdma_ports[ICE_LAGS_IDX] = lag->pf->hw.port_info->lport;
	ice_lag_rdma_aa_failover(p_lag, lag->pf, cdev, IIDC_RDMA_SECONDARY_PORT,
				 true);
}

/**
 * ice_lag_cfg_pfmac_fltr - add or remove one PF MAC rule
 * @lag: local lag info struct
 * @addr: destination MAC address the rule matches
 * @idx: rule index, 0 while the rule is not installed
 * @add: add or remove the rule
 *
 * The rule steers frames for @addr received on this port to this PF's VSI,
 * also while the port is switched in the primary's SWID.
 */
static void ice_lag_cfg_pfmac_fltr(struct ice_lag *lag, const u8 *addr,
				   u16 *idx, bool add)
{
	u16 *rid = lag->pf->adapter->lag_recipes;
	struct ice_vsi *vsi = ice_get_main_vsi(lag->pf);
	struct ice_sw_rule_lkup_rx_tx *s_rule;
	struct ice_hw *hw = &lag->pf->hw;
	u16 s_rule_sz;
	int err;
	u32 opc;

	if (add == !!*idx)
		return;

	s_rule_sz = ICE_SW_RULE_RX_TX_HDR_SIZE(s_rule, ICE_TRAIN_PKT_LEN);
	s_rule = kzalloc(s_rule_sz, GFP_KERNEL);
	if (!s_rule) {
		netdev_warn(lag->netdev, "-ENOMEM error configuring PFMAC filters\n");
		return;
	}

	if (add) {
		ether_addr_copy(s_rule->hdr_data, addr);
		s_rule->recipe_id = cpu_to_le16(rid[ICE_LAG_RCP_PFMAC]);
		s_rule->src = cpu_to_le16(hw->port_info->lport);
		s_rule->act = cpu_to_le32(ICE_FWD_TO_VSI |
					  ICE_SINGLE_ACT_LAN_ENABLE |
					  ICE_SINGLE_ACT_VALID_BIT |
					  FIELD_PREP(ICE_SINGLE_ACT_VSI_ID_M,
						     vsi->vsi_num));
		s_rule->hdr_len = cpu_to_le16(ICE_TRAIN_PKT_LEN);
		s_rule->hdr.type = cpu_to_le16(ICE_AQC_SW_RULES_T_LKUP_RX);
		opc = ice_aqc_opc_add_sw_rules;
	} else {
		s_rule->index = cpu_to_le16(*idx);
		opc = ice_aqc_opc_remove_sw_rules;
	}

	err = ice_aq_sw_rules(hw, s_rule, s_rule_sz, ICE_LAG_NUM_RULES, opc,
			      NULL);
	if (err && add)
		netdev_warn(lag->netdev, "Error adding PFMAC rule for %pM\n",
			    addr);
	else if (err)
		netdev_warn(lag->netdev, "Error removing PFMAC rule %u\n",
			    *idx);

	*idx = add && !err ? le16_to_cpu(s_rule->index) : 0;
	kfree(s_rule);
}

/**
 * ice_lag_cfg_pfmac_fltrs - add or remove the PF MAC rules
 * @lag: local lag info struct
 * @link: is this a linking action
 *
 * Steer the bond's unicast and broadcast traffic and the LACPDUs received on
 * this port to this PF's VSI.
 */
static void ice_lag_cfg_pfmac_fltrs(struct ice_lag *lag, bool link)
{
	u8 bcast[ETH_ALEN], mac[ETH_ALEN] = {};
	struct net_device *upper;

	if (link) {
		rcu_read_lock();
		upper = ice_lag_upper_rcu(lag);
		if (upper)
			ether_addr_copy(mac, upper->dev_addr);
		rcu_read_unlock();
		/* bond already released us, the queued unlink cleans up */
		if (!upper)
			return;
	}

	eth_broadcast_addr(bcast);
	ice_lag_cfg_pfmac_fltr(lag, mac, &lag->pfmac_unicst_idx, link);
	ice_lag_cfg_pfmac_fltr(lag, bcast, &lag->pfmac_bdcst_idx, link);
	ice_lag_cfg_pfmac_fltr(lag, ice_lacp_mc_addr, &lag->pfmac_lacp_idx,
			       link);
}

/**
 * ice_lag_del_fltrs - remove all LAG rules of a member
 * @lag: lag struct of the member
 */
static void ice_lag_del_fltrs(struct ice_lag *lag)
{
	struct device *dev = ice_pf_to_dev(lag->pf);

	ice_lag_cfg_pfmac_fltrs(lag, false);
	ice_lag_cfg_lp_fltr(lag, false, true);
	ice_lag_cfg_lp_fltr(lag, false, false);
	if (lag->pf_rx_rule_id && ice_lag_cfg_dflt_fltr(lag, false))
		dev_err(dev, "Error removing default VSI filter\n");
	if (lag->lport_rule_idx && ice_lag_cfg_drop_fltr(lag, false))
		dev_err(dev, "Error removing drop filter\n");
}

/**
 * ice_lag_unlink - take a port off the LAG offload
 * @lag: lag info struct
 * @own_rdma: give the port its own RDMA device
 *
 * The port keeps its bond membership and bond mode, the caller clears them
 * when the port leaves the bond.
 */
static void ice_lag_unlink(struct ice_lag *lag, bool own_rdma)
{
	ice_lag_del_fltrs(lag);
	if (lag->bond_aa)
		ice_lag_sriov_aa_unlink(lag);
	else
		ice_lag_ab_unlink(lag);
	ice_lag_rdma_unlink(lag, own_rdma);

	lag->bonded = false;
	/* A/A unlink does not clear this, and a stale primary flag
	 * makes the next enslave find itself as primary and skip
	 * marking its SWID shared.
	 */
	lag->primary = false;
	lag->active_port = ICE_LAG_INVALID_PORT;
	lag->need_fltr_cfg = false;
	ice_lag_resync_fltr(lag);
}

/**
 * ice_lag_link_unlink - helper function to call lag_link/unlink
 * @lag: lag info struct
 * @ptr: opaque pointer data
 */
static void ice_lag_link_unlink(struct ice_lag *lag, void *ptr)
{
	struct net_device *netdev = netdev_notifier_info_to_dev(ptr);
	struct netdev_notifier_changeupper_info *info =
ptr;

	if (netdev != lag->netdev)
		return;

	if (info->linking) {
		ice_lag_link(lag);
		ice_lag_cfg_pfmac_fltrs(lag, true);
	} else {
		ice_lag_unlink(lag, true);
		WRITE_ONCE(lag->upper_netdev, NULL);
		lag->bond_aa = false;
	}
}

/**
 * ice_lag_set_swid - set the SWID on secondary interface
 * @primary_swid: primary interface's SWID
 * @local_lag: local interfaces LAG struct
 * @link: Is this a linking activity
 *
 * If link is false, then primary_swid should be expected to not be valid
 * This function should never be called in interrupt context.
 */
static void ice_lag_set_swid(u16 primary_swid, struct ice_lag *local_lag,
			     bool link)
{
	struct ice_aqc_alloc_free_res_elem *buf;
	struct ice_aqc_set_port_params *cmd;
	struct ice_aq_desc desc;
	u16 buf_len, swid;
	int status, i;

	if (link == local_lag->swid_linked)
		return;

	buf_len = struct_size(buf, elem, 1);
	buf = kzalloc(buf_len, GFP_KERNEL);
	if (!buf) {
		dev_err(ice_pf_to_dev(local_lag->pf), "-ENOMEM error setting SWID\n");
		return;
	}

	buf->num_elems = cpu_to_le16(1);
	buf->res_type = cpu_to_le16(ICE_AQC_RES_TYPE_SWID);
	/* if unlinking, need to free the shared resource */
	if (!link) {
		buf->elem[0].e.sw_resp = cpu_to_le16(local_lag->bond_swid);
		status = ice_aq_alloc_free_res(&local_lag->pf->hw,
					       ICE_LAG_NUM_RULES, buf, buf_len,
					       ice_aqc_opc_free_res, NULL);
		if (status)
			dev_err(ice_pf_to_dev(local_lag->pf), "Error freeing SWID during LAG unlink\n");
		local_lag->bond_swid = 0;
		local_lag->swid_linked = false;
	}

	if (link) {
		buf->res_type |=  cpu_to_le16(ICE_LAG_RES_SHARED |
					      ICE_LAG_RES_VALID);
		/* store the primary's SWID in case it leaves bond first */
		local_lag->bond_swid = primary_swid;
		buf->elem[0].e.sw_resp = cpu_to_le16(local_lag->bond_swid);
	} else {
		buf->elem[0].e.sw_resp =
			cpu_to_le16(local_lag->pf->hw.port_info->sw_id);
	}

	status = ice_aq_alloc_free_res(&local_lag->pf->hw, ICE_LAG_NUM_RULES,
				       buf, buf_len, ice_aqc_opc_alloc_res,
				       NULL);
	if (status)
		dev_err(ice_pf_to_dev(local_lag->pf), "Error subscribing to SWID 0x%04X\n",
			local_lag->bond_swid);
	else if (link)
		local_lag->swid_linked = true;

	kfree(buf);

	/* Configure port param SWID to correct value */
	if (link)
		swid = primary_swid;
	else
		swid = local_lag->pf->hw.port_info->sw_id;

	cmd = &desc.params.set_port_params;
	ice_fill_dflt_direct_cmd_desc(&desc, ice_aqc_opc_set_port_params);

	/* the command rewrites all port flags, keep the VLAN mode */
	if (ice_is_dvm_ena(&local_lag->pf->hw))
		cmd->cmd_flags =
			cpu_to_le16(ICE_AQC_SET_P_PARAMS_DOUBLE_VLAN_ENA);
	cmd->swid = cpu_to_le16(ICE_AQC_PORT_SWID_VALID | swid);
	/* If this is happening in reset context, it is possible that the
	 * primary interface has not finished setting its SWID to SHARED
	 * yet. Allow retries to account for this timing issue between
	 * interfaces.
	 */
	for (i = 0; i < ICE_LAG_RESET_RETRIES; i++) {
		status = ice_aq_send_cmd(&local_lag->pf->hw, &desc, NULL, 0,
					 NULL);
		if (!status)
			break;

		usleep_range(1000, 2000);
	}

	if (status)
		dev_err(ice_pf_to_dev(local_lag->pf), "Error setting SWID in port params %d\n",
			status);
}

/**
 * ice_lag_primary_swid - set/clear the SHARED attrib of primary's SWID
 * @lag: primary interface's lag struct
 * @link: is this a linking activity
 *
 * Implement setting primary SWID as shared using 0x020B
 */
static void ice_lag_primary_swid(struct ice_lag *lag, bool link)
{
	struct ice_hw *hw = &lag->pf->hw;
	u16 swid = hw->port_info->sw_id;
	struct ice_lag *secondary_lag;

	if (link == lag->swid_shared)
		return;

	secondary_lag = ice_lag_find_member(lag, false);
	if (secondary_lag && !link) {
		/* When unlinking, in case the secondary is still subscribed to
		 * primary's SWID, resetting primary shared status is not
		 * possible, so unsubscribe secondary before that.
		 */
		ice_lag_set_swid(0, secondary_lag, false);
	}

	if (ice_share_res(hw, ICE_AQC_RES_TYPE_SWID, link, swid))
		dev_warn(ice_pf_to_dev(lag->pf), "Failure to set primary interface shared status\n");
	else
		lag->swid_shared = link;
}

/**
 * ice_lag_add_prune_list - Adds event_pf's VSI to primary's prune list
 * @lag: LAG info struct
 * @event_pf: PF struct for VSI we are adding to primary's prune list
 */
static void ice_lag_add_prune_list(struct ice_lag *lag, struct ice_pf *event_pf)
{
	u16 rule_buf_sz, vsi_list_id, event_vsi_num, prim_vsi_idx, num_vsi = 1;
	struct ice_sw_rule_vsi_list *s_rule;
	struct ice_sw_recipe *recp_list;
	struct device *dev;

	dev = ice_pf_to_dev(lag->pf);
	event_vsi_num = ice_get_main_vsi(event_pf)->vsi_num;
	prim_vsi_idx = ice_get_main_vsi(lag->pf)->idx;
	recp_list = &lag->pf->hw.switch_info->recp_list[ICE_SW_LKUP_VLAN];

	if (!ice_find_vsi_list_entry(recp_list, prim_vsi_idx, &vsi_list_id)) {
		dev_warn(dev, "Could not locate prune list when setting up LAG\n");
		return;
	}

	rule_buf_sz = (u16)ICE_SW_RULE_VSI_LIST_SIZE(s_rule, num_vsi);
	s_rule = kzalloc(rule_buf_sz, GFP_KERNEL);
	if (!s_rule)
		return;

	s_rule->hdr.type = cpu_to_le16(ICE_AQC_SW_RULES_T_PRUNE_LIST_SET);
	s_rule->index = cpu_to_le16(vsi_list_id);
	s_rule->number_vsi = cpu_to_le16(num_vsi);
	s_rule->vsi[0] = cpu_to_le16(event_vsi_num);

	if (ice_aq_sw_rules(&event_pf->hw, s_rule, rule_buf_sz, 1,
			    ice_aqc_opc_update_sw_rules, NULL))
		dev_warn(dev, "Error adding VSI prune list\n");
	kfree(s_rule);
}

/**
 * ice_lag_del_prune_list - Remove secondary's vsi from primary's prune list
 * @lag: primary interface's ice_lag struct
 * @event_pf: PF struct for unlinking interface
 */
static void ice_lag_del_prune_list(struct ice_lag *lag, struct ice_pf *event_pf)
{
	u16 vsi_num, vsi_idx, rule_buf_sz, vsi_list_id, num_vsi = 1;
	struct ice_sw_rule_vsi_list *s_rule;
	struct ice_sw_recipe *recp_list;
	struct device *dev;

	dev = ice_pf_to_dev(lag->pf);
	vsi_num = ice_get_main_vsi(event_pf)->vsi_num;
	vsi_idx = ice_get_main_vsi(lag->pf)->idx;
	recp_list = &lag->pf->hw.switch_info->recp_list[ICE_SW_LKUP_VLAN];

	if (!ice_find_vsi_list_entry(recp_list, vsi_idx, &vsi_list_id)) {
		dev_warn(dev, "Could not locate prune list when unwinding LAG\n");
		return;
	}

	rule_buf_sz = (u16)ICE_SW_RULE_VSI_LIST_SIZE(s_rule, num_vsi);
	s_rule = kzalloc(rule_buf_sz, GFP_KERNEL);
	if (!s_rule)
		return;

	s_rule->hdr.type = cpu_to_le16(ICE_AQC_SW_RULES_T_PRUNE_LIST_CLEAR);
	s_rule->index = cpu_to_le16(vsi_list_id);
	s_rule->number_vsi = cpu_to_le16(num_vsi);
	s_rule->vsi[0] = cpu_to_le16(vsi_num);

	if (ice_aq_sw_rules(&event_pf->hw, s_rule, rule_buf_sz, 1,
			    ice_aqc_opc_update_sw_rules, NULL))
		dev_warn(dev, "Error clearing VSI prune list\n");

	kfree(s_rule);
}

/**
 * ice_lag_init_feature_support_flag - Check for package and NVM support for LAG
 * @pf: PF struct
 */
static void ice_lag_init_feature_support_flag(struct ice_pf *pf)
{
	struct ice_hw_common_caps *caps;
	bool lport_extract;

	lport_extract = ice_pkg_has_lport_extract(&pf->hw);

	caps = &pf->hw.dev_caps.common_cap;
	if (caps->roce_lag && lport_extract)
		ice_set_feature_support(pf, ICE_F_ROCE_LAG);
	else
		ice_clear_feature_support(pf, ICE_F_ROCE_LAG);

	if (caps->sriov_lag && lport_extract)
		ice_set_feature_support(pf, ICE_F_SRIOV_LAG);
	else
		ice_clear_feature_support(pf, ICE_F_SRIOV_LAG);

	if (caps->sriov_aa_lag && lport_extract)
		ice_set_feature_support(pf, ICE_F_SRIOV_AA_LAG);
	else
		ice_clear_feature_support(pf, ICE_F_SRIOV_AA_LAG);
}

/**
 * ice_lag_rdma_changeupper_event - handle LAG changeupper event for RDMA
 * @lag: lag info struct
 * @primary_lag: primary lag info struct
 * @netdev: net device from changeupper info
 * @linking: whether event is linking
 */
static void ice_lag_rdma_changeupper_event(struct ice_lag *lag,
					   struct ice_lag *primary_lag,
					   struct net_device *netdev,
					   bool linking)
{
	if (linking) {
		if (primary_lag) {
			lag->bond_id = primary_lag->bond_id;
			if (netif_is_same_ice(primary_lag->pf, netdev))
				if (ice_lag_rdma_create_fltr(lag))
					netdev_warn(lag->netdev, "Error creating RoCEv2 filter\n");
		} else {
			lag->bond_id = ida_alloc(&ice_lag_ida, GFP_KERNEL);
			if (lag->bond_id < 0) {
				netdev_warn(lag->netdev, "Failed to allocate bond ID for RoCEv2 LAG\n");
				lag->bond_id = -1;
				return;
			}
			if (ice_lag_rdma_create_fltr(lag))
				netdev_warn(lag->netdev, "Error creating RoCEv2 filter\n");
		}
	} else {
		if (!lag->primary)
			ice_lag_rdma_del_fltr(lag);
		else if (lag->bond_id < 0)
			netdev_warn(lag->netdev, "RoCEv2 LAG bond ID not allocated on unlink\n");
		else
			ida_free(&ice_lag_ida, lag->bond_id);

		lag->bond_id = -1;
		ice_lag_rdma_del_action(lag);
	}
}

/**
 * ice_lag_set_vf_rdma_cap - set the VF RDMA support virtchnl capability
 * @p_lag: primary lag struct
 * @enable: true to set, false to unset
 *
 * Change a flag in the primary's lag struct and issue all VF reset. As part of
 * VF reset, ice_vc_get_vf_res_msg() will check the flag in lag struct and
 * decide whether to set the VIRTCHNL_VF_OFFLOAD_RDMA capability, enabling or
 * disabling VF RDMA.
 *
 * Note: ice_reset_all_vfs() is not used, as it is designed for different use
 * cases (different locking, no LAG handling).
 */
static void ice_lag_set_vf_rdma_cap(struct ice_lag *p_lag, bool enable)
{
	struct ice_pf *pf = p_lag->pf;
	struct ice_vf *vf;
	unsigned int bkt;

	/* Nothing to change */
	if (p_lag->sriov_enabled == enable)
		return;

	p_lag->sriov_enabled = enable;

	if (!ice_has_vfs(pf))
		return;

	mutex_lock(&pf->vfs.table_lock);

	ice_for_each_vf(pf, bkt, vf) {
		ice_reset_vf(vf, ICE_VF_RESET_NOTIFY | ICE_VF_RESET_LOCK |
				 ICE_VF_RESET_NO_LAG_LOCK);
	}

	mutex_unlock(&pf->vfs.table_lock);
}

/**
 * ice_lag_sriov_changeupper_event - handle LAG changeupper event for SR-IOV
 * @lag: lag info struct
 * @primary_lag: primary lag info struct
 * @linking: whether event is linking
 */
static void ice_lag_sriov_changeupper_event(struct ice_lag *lag,
					    struct ice_lag *primary_lag,
					    bool linking)
{
	if (linking) {
		if (primary_lag) {
			if (!ice_is_switchdev_running(primary_lag->pf))
				return;

			primary_lag->bond_lport_sec =
				lag->pf->hw.port_info->lport;
		} else {
			if (!ice_is_switchdev_running(lag->pf))
				return;

			lag->bond_lport_pri = lag->pf->hw.port_info->lport;
			lag->bond_lport_sec = ICE_LAG_INVALID_PORT;
			lag->port_bitmap = 0;

			ice_lag_set_vf_rdma_cap(lag, true);
		}

		/* Add filter for primary control packets */
		ice_lag_cfg_lp_fltr(lag, true, true);
	} else {
		if (primary_lag) {
			for (int i = 0; i < ICE_MAX_SRIOV_VFS; i++) {
				if (primary_lag->sec_vf[i]) {
					ice_vsi_release(primary_lag->sec_vf[i]);
					primary_lag->sec_vf[i] = NULL;
				}
			}

			ice_lag_set_vf_rdma_cap(lag, false);
		}

		if (!lag->primary && primary_lag)
			primary_lag->bond_lport_sec = ICE_LAG_INVALID_PORT;
	}
}

/**
 * ice_lag_changeupper_event - handle LAG changeupper event
 * @lag: LAG info struct
 * @ptr: opaque pointer data
 */
static void ice_lag_changeupper_event(struct ice_lag *lag, void *ptr)
{
	struct netdev_notifier_changeupper_info *info =
ptr;
	struct ice_lag *primary_lag;
	struct net_device *netdev;

	netdev = netdev_notifier_info_to_dev(ptr);

	/* not for this netdev */
	if (netdev != lag->netdev)
		return;

	primary_lag = ice_lag_find_member(lag, true);
	if (info->linking) {
		WRITE_ONCE(lag->upper_netdev, info->upper_dev);
		/* If there is not already a primary interface in the LAG,
		 * then mark this one as primary.
		 * In the case RDMA is supported, this will be the only PCI
		 * device that will initiate communication and supply resource
		 * for the RDMA auxiliary driver
		 */
		if (primary_lag) {
			u16 swid;

			swid = primary_lag->pf->hw.port_info->sw_id;
			ice_lag_set_swid(swid, lag, true);
		} else {
			lag->primary = true;
			/* Configure primary's SWID to be shared */
			ice_lag_primary_swid(lag, true);
		}
	} else {
		if (!primary_lag && lag->primary)
			primary_lag = lag;

		if (!lag->primary)
			ice_lag_set_swid(0, lag, false);
		else if (primary_lag)
			ice_lag_primary_swid(lag, false);
	}

	if (ice_is_feature_supported(lag->pf, ICE_F_ROCE_LAG))
		ice_lag_rdma_changeupper_event(lag, primary_lag, netdev,
					       info->linking);

	if (ice_is_feature_supported(lag->pf, ICE_F_SRIOV_LAG))
		ice_lag_sriov_changeupper_event(lag, primary_lag,
						info->linking);

	ice_display_lag_info(lag);
}

/**
 * ice_lag_send_failover_event - send one failover event to the RDMA aux driver
 * @cdev: aux device struct
 * @adev: pinned aux device to notify
 * @start: true for IIDC_EVENT_FAILOVER_START, false for _FINISH
 *
 * Context: must be called without pf->lag_mutex held. The aux driver takes its
 * scheduler lock in the event handler, and calls back into ice under that same
 * lock to take pf->lag_mutex.
 */
static void ice_lag_send_failover_event(struct iidc_core_dev_info *cdev,
					struct auxiliary_device *adev,
					bool start)
{
	struct iidc_event *event;

	event = kzalloc(sizeof(*event), GFP_KERNEL);
	if (!event)
		return;

	set_bit(start ? IIDC_EVENT_FAILOVER_START : IIDC_EVENT_FAILOVER_FINISH,
		event->type);

	device_lock(&adev->dev);
	ice_send_event_to_aux_no_lock(cdev, adev, event);
	device_unlock(&adev->dev);

	kfree(event);
}

/**
 * ice_lag_notify_failover - send a failover event from lag event context
 * @lock_pf: PF whose lag_mutex the caller holds
 * @cdev: aux device struct
 * @adev: pinned aux device to notify
 * @start: true for IIDC_EVENT_FAILOVER_START, false for _FINISH
 *
 * @lock_pf is not always the PF owning the lag struct being worked on -
 * ice_lag_rdma_unlink() drives the primary's lag struct from the secondary's
 * event, holding only the secondary's lag_mutex.
 *
 * Context: lock_pf->lag_mutex held; dropped for the duration of the aux call,
 * so bond state has to be re-read by the caller afterwards. lock_pf's
 * lag->netdev_head is restored before returning.
 */
static void ice_lag_notify_failover(struct ice_pf *lock_pf,
				    struct iidc_core_dev_info *cdev,
				    struct auxiliary_device *adev, bool start)
{
	struct list_head *netdev_head;

	lockdep_assert_held(&lock_pf->lag_mutex);

	netdev_head = lock_pf->lag->netdev_head;
	mutex_unlock(&lock_pf->lag_mutex);
	ice_lag_send_failover_event(cdev, adev, start);
	mutex_lock(&lock_pf->lag_mutex);
	/* pf->lag is only freed by ice_deinit_lag() after the lag workqueue
	 * is flushed, so it can't go away under a running lag event
	 */
	if (WARN_ON_ONCE(!lock_pf->lag))
		return;
	/* lag_mutex holders in the gap may have repointed it at their own
	 * list
	 */
	lock_pf->lag->netdev_head = netdev_head;
}

/**
 * ice_lag_rdma_aa_failover - handle sched node moving for A/A RDMA bonds
 * @lag: lag struct for primary PF
 * @lock_pf: PF whose lag_mutex the caller holds; not necessarily @lag's PF
 * @cdev: auxiliary device struct
 * @dest: destination port (primary 0x01 or secondary 0x02)
 * @notify_aux: send failover start/finish events to the RDMA aux driver
 *
 * This function will determine by the state of the cdev and lag struct elements
 * whether to move all, none, or some of the sched nodes to the destination port
 *
 * @notify_aux must be false when called from an IIDC op, i.e. while the aux
 * driver is calling into ice. The aux driver holds its own scheduler lock
 * across such calls, and its event handler takes that same lock. Such callers
 * report the resulting qset placement back through the op instead.
 *
 * Context: lock_pf->lag_mutex held; it is dropped around the notifications
 * when @notify_aux is set, so cdev and lag state is re-read after each.
 */
void ice_lag_rdma_aa_failover(struct ice_lag *lag, struct ice_pf *lock_pf,
			      struct iidc_core_dev_info *cdev, u8 dest,
			      bool notify_aux)
{
	struct auxiliary_device *adev = NULL;
	u8 all = 0;
	int i;

	/* if the destination port is not up, don't move resources there */
	if (!(cdev->rdma_port_bitmap & dest))
		return;

	if (notify_aux)
		adev = ice_get_adev(cdev);

	if (adev)
		ice_lag_notify_failover(lock_pf, cdev, adev, true);

	/* if both ports not active, move all resources to new active port */
	all = cdev->rdma_port_bitmap ^ IIDC_RDMA_BOTH_PORT;

	ice_for_each_traffic_class(i) {
		struct iidc_rdma_multi_qset_params *qsets;
		u8 pri_port, sec_port;
		u32 teid;
		u16 qsh;

		pri_port = cdev->rdma_ports[ICE_LAGP_IDX];
		sec_port = cdev->rdma_ports[ICE_LAGS_IDX];

		qsets = lag->rdma_qsets;
		if (dest == IIDC_RDMA_PRIMARY_PORT) {
			if (qsets[i].teid[ICE_LAGP_IDX] &&
			    pri_port != IIDC_RDMA_INVALID_PORT &&
			    qsets[i].qset_port[ICE_LAGP_IDX] != dest) {
				qsh = qsets[i].qs_handle[ICE_LAGP_IDX];
				teid = qsets[i].teid[ICE_LAGP_IDX];
				if (!ice_lag_move_node(lag, sec_port, pri_port,
						       i, teid, qsh))
					qsets[i].qset_port[ICE_LAGP_IDX] = dest;
			}
			if (all && qsets[i].teid[ICE_LAGS_IDX] &&
			    pri_port != IIDC_RDMA_INVALID_PORT &&
			    qsets[i].qset_port[ICE_LAGS_IDX] != dest) {
				qsh = qsets[i].qs_handle[ICE_LAGS_IDX];
				teid = qsets[i].teid[ICE_LAGS_IDX];
				if (!ice_lag_move_node(lag, sec_port, pri_port,
						       i, teid, qsh))
					qsets[i].qset_port[ICE_LAGS_IDX] = dest;
			}
		} else {
			if (qsets[i].teid[ICE_LAGS_IDX] &&
			    sec_port != IIDC_RDMA_INVALID_PORT &&
			    qsets[i].qset_port[ICE_LAGS_IDX] != dest) {
				qsh = qsets[i].qs_handle[ICE_LAGS_IDX];
				teid = qsets[i].teid[ICE_LAGS_IDX];
				if (!ice_lag_move_node(lag, pri_port, sec_port,
						       i, teid, qsh))
					qsets[i].qset_port[ICE_LAGS_IDX] = dest;
			}
			if (all && qsets[i].teid[ICE_LAGP_IDX] &&
			    sec_port != IIDC_RDMA_INVALID_PORT &&
			    qsets[i].qset_port[ICE_LAGP_IDX] != dest) {
				qsh = qsets[i].qs_handle[ICE_LAGP_IDX];
				teid = qsets[i].teid[ICE_LAGP_IDX];
				if (!ice_lag_move_node(lag, pri_port, sec_port,
						       i, teid, qsh))
					qsets[i].qset_port[ICE_LAGP_IDX] = dest;
			}
		}
	}
	if (adev) {
		ice_lag_notify_failover(lock_pf, cdev, adev, false);
		ice_put_adev(adev);
	}
}

static void
ice_lag_rdma_monitor_link(struct ice_lag *lag, struct ice_hw *event_hw,
			  u8 prim_port, u8 event_port, bool linking)
{
	struct iidc_core_dev_info *cdev;
	struct ice_hw *active_hw = NULL;
	struct auxiliary_device *adev;

	/* End of linking functionality */
	if (linking || (!ice_is_aux_ena(lag->pf) || !ice_is_rdma_ena(lag->pf)))
		return;

	cdev = ICE_FIND_CDEV_INFO(lag->pf, IIDC_RDMA_ID);
	if (!cdev)
		return;

	if (cdev->bond_aa) {
		ice_lag_aa_reclaim_nodes(cdev, lag->rdma_qsets);
		return;
	}

	if ((cdev->rdma_active_port != event_port && prim_port != event_port) ||
	    (cdev->rdma_active_port == event_port && prim_port == event_port))
		return;

	/* Non-primary active port or primary non-active has left the aggregate.
	 * Need to perform early failover and move nodes back to primary port.
	 * This will allow us to either continue RDMA communication on the
	 * primary port or cease RDMA communication cleanly if the primary port
	 * has left the aggregate.
	 */
	if (event_port == prim_port) {
		struct list_head *tmp;

		list_for_each(tmp, lag->netdev_head) {
			struct ice_lag_netdev_list *entry;
			struct ice_netdev_priv *active_np;
			struct net_device *tmp_netdev;
			struct ice_vsi *active_vsi;

			entry = list_entry(tmp, struct ice_lag_netdev_list,
					   node);
			tmp_netdev = entry->netdev;
			if (!tmp_netdev)
				continue;

			active_np = netdev_priv(tmp_netdev);
			if (!active_np)
				continue;

			active_vsi = active_np->vsi;
			if (!active_vsi)
				continue;

			if (active_vsi->back->hw.port_info->lport ==
			    cdev->rdma_active_port) {
				active_hw = &active_vsi->back->hw;
				break;
			}
		}
	} else {
		active_hw = event_hw;
	}

	if (!active_hw) {
		dev_warn(ice_pf_to_dev(lag->pf), "Could not find Active Port HW struct\n");
		return;
	}

	adev = ice_get_adev(cdev);
	if (!adev)
		return;

	ice_lag_notify_failover(lag->pf, cdev, adev, true);

	dev_warn(ice_pf_to_dev(lag->pf), "Moving nodes from %d to %d\n",
		 cdev->rdma_active_port, prim_port);
	ice_lag_reclaim_nodes(lag, active_hw);

	cdev->rdma_active_port = prim_port;

	ice_lag_notify_failover(lag->pf, cdev, adev, false);
	ice_put_adev(adev);
}

/**
 * ice_lag_monitor_link - main PF detect if nodes need to move on unlink
 * @lag: lag info struct
 * @ptr: opaque data containing notifier event
 *
 * This function is for the primary interface to monitor interfaces leaving the
 * aggregate, and if they own scheduling nodes to move them back to the primary.
 * Also maintain the prune lists for interfaces entering or leaving the
 * aggregate.
 */
static void ice_lag_monitor_link(struct ice_lag *lag, void *ptr)
{
	struct ice_hw *prim_hw, *event_hw, *active_hw = NULL;
	struct netdev_notifier_changeupper_info *info =
ptr;
	struct ice_netdev_priv *event_np;
	struct net_device *event_netdev;
	u8 event_port, prim_port;
	struct ice_pf *event_pf;

	if (!lag->primary)
		return;

	event_netdev = netdev_notifier_info_to_dev(ptr);
	/* only ice interfaces should be considered for this function */
	if (!netif_is_ice(event_netdev))
		return;

	if (info->upper_dev != lag->upper_netdev)
		return;

	event_np = netdev_priv(event_netdev);
	event_pf = event_np->vsi->back;
	event_hw = &event_pf->hw;
	event_port = event_hw->port_info->lport;
	prim_hw = &lag->pf->hw;
	prim_port = prim_hw->port_info->lport;

	if (info->linking) {
		struct net_device *event_upper;

		/* If linking port is not the primary, then we need
		 * to add the primary's VSI to linking ports prune
		 * list
		 */
		rcu_read_lock();
		event_upper = netdev_master_upper_dev_get_rcu(event_netdev);
		rcu_read_unlock();
		if (prim_port != event_port && event_upper == lag->upper_netdev)
			ice_lag_add_prune_list(lag, event_pf);
	} else {
		if (prim_port != event_port) {
			/* If un-linking port is not the primary, then we need
			 * to remove its VSI from un-linking port's prune list
			 */
			ice_lag_del_prune_list(lag, event_pf);
		} else {
			struct list_head *tmp;

			/* Primary VSI leaving bond, need to remove its
			 * VSI from all remaining interfaces prune lists
			 */
			list_for_each(tmp, lag->netdev_head) {
				struct ice_lag_netdev_list *entry;
				struct net_device *nd;

				entry = list_entry(tmp,
						   struct ice_lag_netdev_list,
						   node);
				nd = entry->netdev;

				if (!netif_is_ice(nd))
					continue;

				if (nd && nd != lag->netdev) {
					struct ice_netdev_priv *np;
					struct ice_vsi *vsi;
					struct ice_pf *pf;

					np = netdev_priv(nd);
					if (!np)
						continue;
					vsi = np->vsi;
					if (!vsi)
						continue;
					pf = vsi->back;
					if (pf && pf->lag) {
						ice_lag_del_prune_list(lag, pf);
						pf->lag->bond_id = -1;
					}
				}
			}
		}

		/* Since there are only two interfaces allowed in SRIOV+LAG, if
		 * one port is leaving, then nodes need to be on primary
		 * interface.
		 */
		if (lag->bond_aa) {
			struct ice_netdev_priv *e_ndp;
			struct ice_pf *e_pf;

			e_ndp = netdev_priv(event_netdev);
			e_pf = e_ndp->vsi->back;

			if (lag->bond_lport_pri != ICE_LAG_INVALID_PORT &&
			    lag->port_bitmap & ICE_LAGS_M) {
				lag->port_bitmap &= ~ICE_LAGS_M;
				ice_lag_sriov_aa_failover(lag, ICE_LAGP_IDX,
							  e_pf);
				lag->bond_lport_sec = ICE_LAG_INVALID_PORT;
			}
		} else {
			u8 ap = lag->active_port;

			if (ap != prim_port && ap != ICE_LAG_INVALID_PORT) {
				active_hw = ice_lag_find_hw_by_lport(lag, ap);
				ice_lag_reclaim_vf_nodes(lag, active_hw);
				lag->active_port = ICE_LAG_INVALID_PORT;
			}
		}
	}

	ice_lag_rdma_monitor_link(lag, event_hw, prim_port, event_port,
				  info->linking);
}

/**
 * ice_lag_sriov_unregister - handle netdev unregister events for SR-IOV
 * @lag: LAG info struct
 */
static void
ice_lag_sriov_unregister(struct ice_lag *lag)
{
	struct ice_lag *p_lag;
	u8 p_act_port;

	p_lag = ice_lag_find_member(lag, true);

	if (p_lag) {
		p_act_port = p_lag->active_port;
		if (p_act_port != p_lag->pf->hw.port_info->lport &&
		    p_act_port != ICE_LAG_INVALID_PORT) {
			struct ice_hw *active_hw;

			active_hw = ice_lag_find_hw_by_lport(lag, p_act_port);
			if (active_hw)
				ice_lag_reclaim_vf_nodes(p_lag, active_hw);

			lag->active_port = ICE_LAG_INVALID_PORT;
		}
	}
}

/**
 * ice_lag_unregister - handle netdev unregister events
 * @lag: LAG info struct
 * @event_netdev: netdev struct for target of notifier event
 */
static void
ice_lag_unregister(struct ice_lag *lag, struct net_device *event_netdev)
{
	/* primary processing for primary */
	if (lag->primary && lag->netdev == event_netdev)
		ice_lag_primary_swid(lag, false);

	/* secondary processing for secondary */
	if (!lag->primary && lag->netdev == event_netdev)
		ice_lag_set_swid(0, lag, false);
}

/**
 * ice_lag_rdma_monitor_act_back - main PF keep track of which port is active
 * @lag: lag info struct
 * @cdev: auxiliary device struct
 * @b_info: bonding_info
 * @event_netdev: net_device struct for target netdev
 *
 * This function is for the primary PF to monitor changes in which port is
 * active in an active-backup bond, and handle changes for RDMA functionality
 */
static void ice_lag_rdma_monitor_act_back(struct ice_lag *lag,
					  struct iidc_core_dev_info *cdev,
					  struct netdev_bonding_info *b_info,
					  struct net_device *event_netdev)
{
	struct ice_netdev_priv *event_np;
	u8 prim_port, event_port;
	struct ice_pf *event_pf;

	event_np = netdev_priv(event_netdev);
	event_pf = event_np->vsi->back;
	event_port = event_pf->hw.port_info->lport;
	prim_port = lag->pf->hw.port_info->lport;

	/* first time setting active port for this aggregate */
	if (cdev->rdma_active_port == ICE_LAG_INVALID_PORT &&
	    !b_info->slave.state) {
		cdev->rdma_active_port = event_port;
		if (prim_port != event_port) {
			struct auxiliary_device *adev;

			adev = ice_get_adev(cdev);
			if (!adev)
				return;

			ice_lag_notify_failover(lag->pf, cdev, adev, true);

			dev_dbg(ice_pf_to_dev(lag->pf), "Moving nodes from %d to %d\n",
				prim_port, event_port);
			ice_lag_move_nodes(lag, prim_port, event_port);

			ice_lag_notify_failover(lag->pf, cdev, adev, false);
			ice_put_adev(adev);
		}
		return;
	}

	/* new active port */
	if (!b_info->slave.state && cdev->rdma_active_port != event_port) {
		struct auxiliary_device *adev;

		adev = ice_get_adev(cdev);
		if (!adev)
			return;

		ice_lag_notify_failover(lag->pf, cdev, adev, true);

		dev_dbg(ice_pf_to_dev(lag->pf), "Moving nodes from %d to %d\n",
			cdev->rdma_active_port, event_port);
		ice_lag_move_nodes(lag, cdev->rdma_active_port, event_port);
		cdev->rdma_active_port = event_port;

		ice_lag_notify_failover(lag->pf, cdev, adev, false);
		ice_put_adev(adev);
	}
}

/**
 * ice_lag_rdma_monitor_act_act - main PF keep track of which port is active
 * @lag: lag info struct
 * @cdev: auxiliary device struct
 * @b_info: bonding_info
 * @event_netdev: net_device struct for target netdev
 *
 * This function is for the primary PF to monitor changes in which port is
 * active in an active-backup bond, and handle changes for RDMA functionality
 */
static void ice_lag_rdma_monitor_act_act(struct ice_lag *lag,
					 struct iidc_core_dev_info *cdev,
					 struct netdev_bonding_info *b_info,
					 struct net_device *event_netdev)
{
	struct ice_netdev_priv *event_np;
	u8 prim_port, event_port;
	struct ice_pf *event_pf;

	event_np = netdev_priv(event_netdev);
	event_pf = event_np->vsi->back;
	event_port = event_pf->hw.port_info->lport;
	prim_port = lag->pf->hw.port_info->lport;

	if (b_info->slave.link == BOND_LINK_UP) {
		if (prim_port == event_port) {
			cdev->rdma_port_bitmap |= IIDC_RDMA_PRIMARY_PORT;
			if (cdev->rdma_ports[ICE_LAGP_IDX] ==
			    IIDC_RDMA_INVALID_PORT)
				cdev->rdma_ports[ICE_LAGP_IDX] = event_port;
			ice_lag_rdma_aa_failover(lag, lag->pf, cdev,
						 IIDC_RDMA_PRIMARY_PORT, true);
		} else {
			cdev->rdma_port_bitmap |= IIDC_RDMA_SECONDARY_PORT;
			if (cdev->rdma_ports[ICE_LAGS_IDX] ==
			    IIDC_RDMA_INVALID_PORT)
				cdev->rdma_ports[ICE_LAGS_IDX] = event_port;
			ice_lag_rdma_aa_failover(lag, lag->pf, cdev,
						 IIDC_RDMA_SECONDARY_PORT,
						 true);
		}
	} else {
		if (prim_port == event_port) {
			cdev->rdma_port_bitmap &= ~IIDC_RDMA_PRIMARY_PORT;
			if (cdev->rdma_ports[ICE_LAGP_IDX] ==
			    IIDC_RDMA_INVALID_PORT)
				cdev->rdma_ports[ICE_LAGP_IDX] = event_port;
			ice_lag_rdma_aa_failover(lag, lag->pf, cdev,
						 IIDC_RDMA_SECONDARY_PORT,
						 true);
		} else {
			cdev->rdma_port_bitmap &= ~IIDC_RDMA_SECONDARY_PORT;
			if (cdev->rdma_ports[ICE_LAGS_IDX] ==
			    IIDC_RDMA_INVALID_PORT)
				cdev->rdma_ports[ICE_LAGS_IDX] = event_port;
			ice_lag_rdma_aa_failover(lag, lag->pf, cdev,
						 IIDC_RDMA_PRIMARY_PORT, true);
		}
	}
}

/**
 * ice_lag_rdma_monitor_active - main PF keep track of which port is active
 * @lag: LAG info struct
 * @ptr: opaque data containing notifier event
 *
 * This function is for the primary PF to monitor changes in which port is
 * active and handle changes for SRIOV VF functionality
 */
static void ice_lag_rdma_monitor_active(struct ice_lag *lag, void *ptr)
{
	struct netdev_notifier_bonding_info *info =
ptr;
	struct net_device *event_netdev, *event_upper;
	struct netdev_bonding_info *bonding_info;
	struct iidc_core_dev_info *cdev;
	struct ice_lag *event_lag;
	struct ice_pf *pf;

	if (!lag->primary)
		return;

	pf = lag->pf;
	if (!pf)
		return;

	cdev = ICE_FIND_CDEV_INFO(pf, IIDC_RDMA_ID);
	if (!cdev)
		return;

	event_netdev = netdev_notifier_info_to_dev(ptr);
	rcu_read_lock();
	event_upper = netdev_master_upper_dev_get_rcu(event_netdev);
	rcu_read_unlock();
	if (!netif_is_ice(event_netdev) || event_upper != lag->upper_netdev)
		return;

	/* a detached member is added back when it rejoins */
	event_lag = ice_netdev_to_lag(event_netdev);
	if (!event_lag || !event_lag->bonded)
		return;

	bonding_info = &info->bonding_info;

	if (bonding_info->master.bond_mode == BOND_MODE_ACTIVEBACKUP) {
		cdev->bond_aa = 0;
		ice_lag_rdma_monitor_act_back(lag, cdev, bonding_info,
					      event_netdev);
	} else {
		cdev->bond_aa = 1;
		ice_lag_rdma_monitor_act_act(lag, cdev, bonding_info,
					     event_netdev);
	}
}

/**
 * ice_lag_sriov_monitor_act_bkup - keep track of which port is active in AB LAG
 * @lag: LAG info struct
 * @b_info: bonding info
 * @event_netdev: net_device got target netdev
 *
 * This function is for the primary PF to monitor changes in which port is
 * active and handle changes for SRIOV VF functionality
 */
static void
ice_lag_sriov_monitor_act_bkup(struct ice_lag *lag,
			       struct netdev_bonding_info *b_info,
			       struct net_device *event_netdev)
{
	struct ice_netdev_priv *event_np;
	struct ice_pf *pf, *event_pf;
	u8 prim_port, event_port;

	pf = lag->pf;
	if (!pf)
		return;

	if (!ice_is_switchdev_running(pf))
		return;

	event_np = netdev_priv(event_netdev);
	event_pf = event_np->vsi->back;
	event_port = event_pf->hw.port_info->lport;
	prim_port = pf->hw.port_info->lport;

	if (!b_info->slave.state) {
		/* if no port is currently active, then nodes and filters exist
		 * on primary port, check if we need to move them
		 */
		if (lag->active_port == ICE_LAG_INVALID_PORT) {
			if (event_port != prim_port)
				ice_lag_move_vf_nodes(lag, prim_port,
						      event_port);
			lag->active_port = event_port;
			ice_lag_config_eswitch(lag, event_netdev);
			return;
		}

		/* active port is already set and is current event port */
		if (lag->active_port == event_port)
			return;
		/* new active port */
		ice_lag_move_vf_nodes(lag, lag->active_port, event_port);
		lag->active_port = event_port;
		ice_lag_config_eswitch(lag, event_netdev);
	} else {
		/* port not set as currently active (e.g. new active port
		 * has already claimed the nodes and filters
		 */
		if (lag->active_port != event_port)
			return;
		/* This is the case when neither port is active (both link down)
		 * Link down on the bond - set active port to invalid and move
		 * nodes and filters back to primary if not already there
		 */
		if (event_port != prim_port)
			ice_lag_move_vf_nodes(lag, event_port, prim_port);
		lag->active_port = ICE_LAG_INVALID_PORT;
	}
}

/**
 * ice_lag_aa_clear_spoof - adjust the placeholder VSI spoofing for A/A LAG
 * @vsi: placeholder VSI to adjust
 */
static void ice_lag_aa_clear_spoof(struct ice_vsi *vsi)
{
	ice_vsi_update_security(vsi, ice_vsi_ctx_clear_antispoof);
}

/**
 * ice_lag_sriov_monitor_act_act - Keep track of active ports in A/A LAG
 * @lag: lag struct for primary interface
 * @b_info: bonding_info for event
 * @event_netdev: net_device for target netdev
 */
static void ice_lag_sriov_monitor_act_act(struct ice_lag *lag,
					  struct netdev_bonding_info *b_info,
					  struct net_device *event_netdev)
{
	struct ice_netdev_priv *event_np;
	u8 prim_port, event_port;
	struct ice_pf *event_pf;

	event_np = netdev_priv(event_netdev);
	event_pf = event_np->vsi->back;
	event_port = event_pf->hw.port_info->lport;
	prim_port = lag->pf->hw.port_info->lport;

	if (b_info->slave.link == BOND_LINK_UP) {
		/* Port is coming up */
		if (prim_port == event_port) {
			/* Processing event for primary interface */
			if (lag->bond_lport_pri == ICE_LAG_INVALID_PORT)
				return;

			if (!(lag->port_bitmap & ICE_LAGP_M)) {
				/* Primary port was not marked up before, move
				 * some|all VF queues to it and mark as up
				 */
				lag->port_bitmap |= ICE_LAGP_M;
				ice_lag_sriov_aa_failover(lag, ICE_LAGP_IDX,
							  event_pf);
			}
		} else {
			if (lag->bond_lport_sec == ICE_LAG_INVALID_PORT)
				return;

			/* Create placeholder VSIs on secondary PF.
			 * The placeholder is necessary so that we have
			 * an element that represents the VF on the secondary
			 * interface's scheduling tree.  This will be a tree
			 * root for scheduling nodes when they are moved to
			 * the secondary interface.
			 */
			if (!lag->sec_vf[0]) {
				struct ice_vsi_cfg_params params = {};
				struct ice_vsi *nvsi;
				struct ice_vf *vf;
				unsigned int bkt;

				params.type = ICE_VSI_VF;
				params.port_info = event_pf->hw.port_info;
				params.flags = ICE_VSI_FLAG_INIT;

				ice_for_each_vf(lag->pf, bkt, vf) {
					params.vf = vf;
					nvsi = ice_vsi_setup(event_pf,
							     &params);
					ice_lag_aa_clear_spoof(nvsi);
					lag->sec_vf[vf->vf_id] = nvsi;
				}
			}

			if (!(lag->port_bitmap & ICE_LAGS_M)) {
				/* Secondary port was not marked up before,
				 * move some|all VF queues to it and mark as up
				 */
				lag->port_bitmap |= ICE_LAGS_M;
				ice_lag_sriov_aa_failover(lag, ICE_LAGS_IDX,
							  event_pf);
			}
		}
	} else {
		/* Port is going down */
		if (prim_port == event_port) {
			lag->port_bitmap &= ~ICE_LAGP_M;
			ice_lag_sriov_aa_failover(lag, ICE_LAGS_IDX, event_pf);
		} else {
			lag->port_bitmap &= ~ICE_LAGS_M;
			ice_lag_sriov_aa_failover(lag, ICE_LAGP_IDX, event_pf);
		}
	}
}

/**
 * ice_lag_sriov_monitor_info - Calls relevant A/A or A/B monitoring function
 * @lag: LAG info struct
 * @ptr: opaque data containing notifier event
 *
 * This function is for the primary PF to monitor changes in which port is
 * active and handle changes for SRIOV VF functionality
 */
static void ice_lag_sriov_monitor_info(struct ice_lag *lag, void *ptr)
{
	struct netdev_notifier_bonding_info *info =
ptr;
	struct net_device *event_netdev, *event_upper;
	struct netdev_bonding_info *bonding_info;

	if (!lag->primary)
		return;

	event_netdev = netdev_notifier_info_to_dev(ptr);
	bonding_info = &info->bonding_info;
	rcu_read_lock();
	event_upper = netdev_master_upper_dev_get_rcu(event_netdev);
	rcu_read_unlock();
	if (!netif_is_ice(event_netdev) || event_upper != lag->upper_netdev)
		return;

	if (lag->bond_aa)
		ice_lag_sriov_monitor_act_act(lag, bonding_info, event_netdev);
	else
		ice_lag_sriov_monitor_act_bkup(lag, bonding_info, event_netdev);
}

/**
 * ice_lag_chk_sriov_comp - evaluate bonded interface for SRIOV feature support
 * @lag: lag info struct
 * @ptr: opaque data for netdev event info
 */
static bool
ice_lag_chk_sriov_comp(struct ice_lag *lag, void *ptr)
{
	struct netdev_notifier_bonding_info *info =
ptr;
	struct net_device *event_netdev, *event_upper;
	struct netdev_bonding_info *bonding_info;
	struct list_head *tmp;
	struct device *dev;
	int count = 0;

	/* All members need to know if bond A/A or A/B */
	bonding_info = &info->bonding_info;
	lag->bond_mode = bonding_info->master.bond_mode;
	if (lag->bond_mode != BOND_MODE_ACTIVEBACKUP)
		lag->bond_aa = true;
	else
		lag->bond_aa = false;

	if (!lag->primary) {
		struct ice_lag *p_lag = ice_lag_find_member(lag, true);

		/* only the primary evaluates the aggregate; follow it */
		return p_lag && ice_is_switchdev_running(p_lag->pf) &&
		       ice_is_feature_supported(p_lag->pf, ICE_F_SRIOV_LAG);
	}

	event_netdev = netdev_notifier_info_to_dev(ptr);
	rcu_read_lock();
	event_upper = netdev_master_upper_dev_get_rcu(event_netdev);
	rcu_read_unlock();
	if (event_upper != lag->upper_netdev)
		return true;

	dev = ice_pf_to_dev(lag->pf);

	/* only supporting switchdev mode for SRIOV VF LAG.
	 * primary interface has to be in switchdev mode
	 */
	if (!ice_is_switchdev_running(lag->pf)) {
		dev_info(dev, "Primary interface not in switchdev mode - VF LAG disabled\n");
		return false;
	}

	if (lag->bond_aa && !ice_is_feature_supported(lag->pf,
						      ICE_F_SRIOV_AA_LAG))
		return false;

	list_for_each(tmp, lag->netdev_head) {
		struct ice_dcbx_cfg *dcb_cfg, *peer_dcb_cfg;
		struct ice_lag_netdev_list *entry;
		struct ice_netdev_priv *peer_np;
		struct net_device *peer_netdev;
		struct ice_vsi *vsi, *peer_vsi;
		struct ice_pf *peer_pf;

		entry = list_entry(tmp, struct ice_lag_netdev_list, node);
		peer_netdev = entry->netdev;
		if (!netif_is_ice(peer_netdev)) {
			dev_info(dev, "Found %s non-ice netdev in LAG - VF LAG disabled\n",
				 netdev_name(peer_netdev));
			return false;
		}

		count++;
		if (count > 2) {
			dev_info(dev, "Found more than two netdevs in LAG - VF LAG disabled\n");
			return false;
		}

		peer_np = netdev_priv(peer_netdev);
		vsi = ice_get_main_vsi(lag->pf);
		peer_vsi = peer_np->vsi;
		if (lag->pf->pdev->bus != peer_vsi->back->pdev->bus ||
		    lag->pf->pdev->slot != peer_vsi->back->pdev->slot) {
			dev_info(dev, "Found %s on different device in LAG - VF LAG disabled\n",
				 netdev_name(peer_netdev));
			return false;
		}

		dcb_cfg = &vsi->port_info->qos_cfg.local_dcbx_cfg;
		peer_dcb_cfg = &peer_vsi->port_info->qos_cfg.local_dcbx_cfg;
		if (memcmp(dcb_cfg, peer_dcb_cfg,
			   sizeof(struct ice_dcbx_cfg))) {
			dev_info(dev, "Found %s with different DCB in LAG - VF LAG disabled\n",
				 netdev_name(peer_netdev));
			return false;
		}

		peer_pf = peer_vsi->back;
		if (test_bit(ICE_FLAG_FW_LLDP_AGENT, peer_pf->flags)) {
			dev_warn(dev, "Found %s with FW LLDP agent active - VF LAG disabled\n",
				 netdev_name(peer_netdev));
			return false;
		}
	}

	return true;
}

/**
 * ice_lag_chk_disabled_bond - monitor interfaces entering/leaving disabled bond
 * @lag: lag info struct
 * @ptr: opaque data containing event
 *
 * As interfaces enter a bond - determine if the bond is currently
 * SRIOV LAG compliant and flag if not. As interfaces leave the
 * bond, reset their compliant status.
 */
static void ice_lag_chk_disabled_bond(struct ice_lag *lag, void *ptr)
{
	struct net_device *netdev = netdev_notifier_info_to_dev(ptr);
	struct netdev_notifier_changeupper_info *info =
ptr;
	struct ice_lag *prim_lag;

	if (netdev != lag->netdev)
		return;

	if (info->linking) {
		prim_lag = ice_lag_find_member(lag, true);
		if (prim_lag &&
		    !ice_is_feature_supported(prim_lag->pf, ICE_F_SRIOV_LAG)) {
			ice_clear_feature_support(lag->pf, ICE_F_SRIOV_LAG);
			netdev_info(netdev, "Interface added to non-compliant SRIOV LAG aggregate\n");
		}
	} else {
		ice_lag_init_feature_support_flag(lag->pf);
	}
}

/**
 * ice_lag_disable_sriov_bond - set members of bond as not supporting SRIOV LAG
 * @lag: primary interfaces lag struct
 */
static void ice_lag_disable_sriov_bond(struct ice_lag *lag)
{
	struct ice_netdev_priv *np = netdev_priv(lag->netdev);
	struct ice_pf *pf = np->vsi->back;

	ice_clear_feature_support(pf, ICE_F_SRIOV_LAG);
	ice_clear_feature_support(pf, ICE_F_SRIOV_AA_LAG);
}

/**
 * ice_lag_preset_drop_fltr - preset drop filter for A/B bonds
 * @lag: local lag struct
 * @ptr: opaque data containing event
 * @sriov_compliant: whether the aggregate is currently SR-IOV LAG compliant
 *
 * Sets the initial drop filter for secondary interface in an
 * active-backup bond. This is part of the SR-IOV VF-forwarding
 * active-port tracking, so it is only relevant once the aggregate is
 * SR-IOV compliant.
 */
static void ice_lag_preset_drop_fltr(struct ice_lag *lag, void *ptr,
				     bool sriov_compliant)
{
	struct net_device *netdev = netdev_notifier_info_to_dev(ptr);

	if (netdev != lag->netdev || lag->primary || !lag->need_fltr_cfg)
		return;

	if (!ice_is_feature_supported(lag->pf, ICE_F_SRIOV_LAG) ||
	    !sriov_compliant)
		return;

	ice_lag_cfg_drop_fltr(lag, true);
	lag->need_fltr_cfg = false;
}

static void ice_lag_process_event(struct work_struct *work);

/**
 * ice_lag_alloc_work - prepare a work item for a bond event
 * @lag: lag struct of the PF that handles the event
 * @event: netdev notifier event, or a driver-internal ICE_LAG_EVENT_*
 * @netdev: netdev the event is for
 * @upper_netdev: bond netdev, or NULL
 *
 * Context: RTNL held if @upper_netdev is set, which keeps it alive.
 * Return: the work item to queue on ice_lag_wq, or NULL on failure
 */
static struct ice_lag_work *
ice_lag_alloc_work(struct ice_lag *lag, unsigned long event,
		   struct net_device *netdev, struct net_device *upper_netdev)
{
	struct ice_lag_work *lag_work;

	/* This memory will be freed at the end of ice_lag_process_event */
	lag_work = kzalloc(sizeof(*lag_work), GFP_KERNEL);
	if (!lag_work)
		return NULL;

	lag_work->event_netdev = netdev;
	lag_work->upper_netdev = upper_netdev;
	lag_work->lag = lag;
	lag_work->event = event;

	INIT_LIST_HEAD(&lag_work->netdev_list.node);
	if (upper_netdev) {
		struct ice_lag_netdev_list *nd_list;
		struct net_device *tmp_nd;

		rcu_read_lock();
		for_each_netdev_in_bond_rcu(upper_netdev, tmp_nd) {
			nd_list = kzalloc(sizeof(*nd_list), GFP_ATOMIC);
			if (!nd_list)
				break;

			nd_list->netdev = tmp_nd;
			list_add(&nd_list->node, &lag_work->netdev_list.node);
		}
		rcu_read_unlock();
	}

	INIT_WORK(&lag_work->lag_task, ice_lag_process_event);
	return lag_work;
}

/**
 * ice_lag_detach - take a bond member off the LAG offload
 * @lag: lag struct of a secondary
 * @own_rdma: give the port its own RDMA device
 *
 * The port stays enslaved and works as a plain bond member until it rejoins
 * the bond's primary, see ice_lag_rejoin().
 */
static void ice_lag_detach(struct ice_lag *lag, bool own_rdma)
{
	struct netdev_notifier_changeupper_info info = {
		.info.dev = lag->netdev,
		.upper_dev = lag->upper_netdev,
	};

	ice_lag_changeupper_event(lag, &info);
	ice_lag_unlink(lag, own_rdma);
}

/**
 * ice_lag_chk_primary_left - detach a member whose bond lost its primary
 * @lag: lag struct of a member, queued by the primary when it left the bond
 */
static void ice_lag_chk_primary_left(struct ice_lag *lag)
{
	struct ice_lag_netdev_list ndlist;

	if (!lag->bonded || lag->primary)
		return;

	ice_lag_build_netdev_list(lag, &ndlist);
	/* the primary took its SWID back, and this port's rules with it */
	if (!ice_lag_find_member(lag, true)) {
		ice_lag_detach(lag, true);
		netdev_info(lag->netdev, "Bond primary left, LAG offload stopped on this port\n");
	}
	ice_lag_destroy_netdev_list(lag, &ndlist);
}

static void
ice_lag_move_vf_nodes_sync(struct ice_lag *lag, struct ice_hw *dest_hw);

/**
 * ice_lag_rejoin - put a detached bond member back on the LAG offload
 * @lag: lag struct of a member that is enslaved but not bonded
 */
static void ice_lag_rejoin(struct ice_lag *lag)
{
	struct netdev_notifier_changeupper_info info = {
		.info.dev = lag->netdev,
		.upper_dev = lag->upper_netdev,
		.linking = true,
	};
	struct ice_lag_netdev_list ndlist;
	struct ice_lag *p_lag;

	if (lag->bonded || !lag->upper_netdev)
		return;

	/* empty if the bond is gone by now */
	ice_lag_build_netdev_list(lag, &ndlist);
	p_lag = ice_lag_find_member(lag, true);
	if (!p_lag)
		goto out;

	/* the later of the two reset completions queues this again */
	if (ice_is_reset_in_progress(lag->pf->state) ||
	    ice_is_reset_in_progress(p_lag->pf->state))
		goto out;

	ice_lag_changeupper_event(lag, &info);
	ice_lag_link_unlink(lag, &info);
	ice_lag_add_prune_list(p_lag, lag->pf);
	if (p_lag->active_port == lag->pf->hw.port_info->lport)
		ice_lag_move_vf_nodes_sync(p_lag, &lag->pf->hw);
	ice_lag_cfg_mode_fltrs(lag, p_lag);
	ice_lag_rdma_rejoin(lag, p_lag);
	netdev_info(lag->netdev, "LAG offload resumed\n");
out:
	ice_lag_destroy_netdev_list(lag, &ndlist);
}

/**
 * ice_lag_queue_members - let the members of a bond follow its primary
 * @lag: lag struct of a member of the bond, with its netdev list set
 * @event: ICE_LAG_EVENT_REJOIN for detached members, ICE_LAG_EVENT_DETACH for
 *	   linked ones
 * @upper: the bond
 *
 * @lag itself is included, a secondary whose reset completes last rejoins by
 * itself.
 */
static void ice_lag_queue_members(struct ice_lag *lag, unsigned long event,
				  struct net_device *upper)
{
	struct ice_lag_netdev_list *entry;

	list_for_each_entry(entry, lag->netdev_head, node) {
		struct ice_lag *m_lag = ice_netdev_to_lag(entry->netdev);
		struct ice_lag_work *lag_work;

		/* rechecked under the member's own lock by the handler */
		if (!m_lag ||
		    m_lag->bonded != (event == ICE_LAG_EVENT_DETACH) ||
		    READ_ONCE(m_lag->upper_netdev) != upper)
			continue;

		lag_work = ice_lag_alloc_work(m_lag, event, lag->netdev, NULL);
		if (lag_work)
			queue_work(ice_lag_wq, &lag_work->lag_task);
	}
}

/**
 * ice_lag_process_event - process a task assigned to the lag_wq
 * @work: pointer to work_struct
 */
static void ice_lag_process_event(struct work_struct *work)
{
	struct netdev_notifier_changeupper_info *info;
	struct netdev_notifier_bonding_info *bi;
	struct ice_lag_work *lag_work;
	struct net_device *netdev;
	struct list_head *tmp, *n;
	bool is_sriov_compliant;
	bool unregister_sriov;
	bool unregister_roce;
	bool own, was_primary;
	struct ice_pf *pf;

	lag_work = container_of(work, struct ice_lag_work, lag_task);
	if (!lag_work->lag || !lag_work->lag->pf)
		goto err_no_lag;

	pf = lag_work->lag->pf;

	mutex_lock(&pf->lag_mutex);
	lag_work->lag->netdev_head = &lag_work->netdev_list.node;

	bi = &lag_work->info.bonding_info;

	if (lag_work->event == ICE_LAG_EVENT_REJOIN) {
		ice_lag_rejoin(lag_work->lag);
		goto lag_work_cleanup;
	}

	if (lag_work->event == ICE_LAG_EVENT_DETACH) {
		ice_lag_chk_primary_left(lag_work->lag);
		goto lag_work_cleanup;
	}

	/* a non-ice port joined or left: only RDMA eligibility changes */
	if (!netif_is_ice(lag_work->event_netdev)) {
		if (ice_is_feature_supported(pf, ICE_F_ROCE_LAG) &&
		    lag_work->lag->primary && lag_work->lag->bonded &&
		    lag_work->upper_netdev == lag_work->lag->upper_netdev)
			ice_lag_eval_rdma(lag_work->lag);
		goto lag_work_cleanup;
	}

	switch (lag_work->event) {
	case NETDEV_CHANGEUPPER:
		info = &lag_work->info.changeupper_info;
		ice_lag_chk_disabled_bond(lag_work->lag, info);
		if (ice_is_feature_supported(pf, ICE_F_ROCE_LAG) ||
		    ice_is_feature_supported(pf, ICE_F_SRIOV_LAG))
			ice_lag_monitor_link(lag_work->lag, info);

		own = netdev_notifier_info_to_dev(&info->info) ==
		      lag_work->lag->netdev;
		was_primary = own && lag_work->lag->primary;
		ice_lag_changeupper_event(lag_work->lag, info);
		ice_lag_link_unlink(lag_work->lag, info);
		/* only now: a leaving primary has reclaimed its RDMA nodes */
		if (info->linking && own && lag_work->lag->primary)
			ice_lag_queue_members(lag_work->lag,
					      ICE_LAG_EVENT_REJOIN,
					      info->upper_dev);
		else if (!info->linking && was_primary)
			ice_lag_queue_members(lag_work->lag,
					      ICE_LAG_EVENT_DETACH,
					      info->upper_dev);
		break;
	case NETDEV_BONDING_INFO:
		netdev = bi->info.dev;

		unregister_sriov = false;
		unregister_roce = false;

		/* ice_lag_chk_sriov_comp() needs to run before
		 * ice_lag_cfg_pf_fltrs()/ice_lag_preset_drop_fltr(), as it
		 * updates lag->bond_mode and lag->bond_aa which the functions
		 * use.
		 */
		is_sriov_compliant = ice_lag_chk_sriov_comp(lag_work->lag, bi);

		/* ice_lag_cfg_pf_fltrs() always installs the active-active
		 * aggregate lport filter, needed for LACP negotiation
		 * regardless of SR-IOV compliance. Its active-backup path,
		 * along with ice_lag_preset_drop_fltr(), only manages
		 * per-port VF-forwarding filters, so those only run once the
		 * aggregate is confirmed SR-IOV compliant.
		 */
		ice_lag_cfg_pf_fltrs(lag_work->lag, bi, is_sriov_compliant);
		ice_lag_preset_drop_fltr(lag_work->lag, bi, is_sriov_compliant);

		if (ice_is_feature_supported(pf, ICE_F_SRIOV_LAG)) {
			if (is_sriov_compliant) {
				ice_lag_sriov_monitor_info(lag_work->lag, bi);
			} else {
				ice_lag_disable_sriov_bond(lag_work->lag);
				ice_lag_sriov_unregister(lag_work->lag);
				unregister_sriov = true;
			}
		}

		if (ice_is_feature_supported(pf, ICE_F_ROCE_LAG)) {
			ice_lag_rdma_monitor_active(lag_work->lag, bi);
			if (!ice_lag_chk_rdma(lag_work->lag, bi))
				unregister_roce = true;
		}

		if (unregister_sriov && unregister_roce)
			ice_lag_unregister(lag_work->lag, netdev);

		ice_lag_info_event(lag_work->lag, bi);
		break;
	case NETDEV_UNREGISTER:
		netdev = bi->info.dev;
		if (netdev == lag_work->lag->netdev && lag_work->lag->bonded)
			ice_lag_sriov_ab_unlink(lag_work->lag);

		if (ice_is_feature_supported(pf, ICE_F_SRIOV_LAG) &&
		    (netdev == lag_work->lag->netdev ||
		     lag_work->lag->primary) &&
		    lag_work->lag->bonded) {
			ice_lag_sriov_unregister(lag_work->lag);
		}

		ice_lag_unregister(lag_work->lag, netdev);
		break;
	default:
		break;
	}

lag_work_cleanup:
	/* cleanup resources allocated for this work item */
	list_for_each_safe(tmp, n, &lag_work->netdev_list.node) {
		struct ice_lag_netdev_list *entry;

		entry = list_entry(tmp, struct ice_lag_netdev_list, node);
		list_del(&entry->node);
		kfree(entry);
	}
	lag_work->lag->netdev_head = NULL;

	mutex_unlock(&pf->lag_mutex);

err_no_lag:
	kfree(lag_work);
}

/**
 * ice_lag_event_handler - handle LAG events from netdev
 * @notif_blk: notifier block registered by this netdev
 * @event: event type
 * @ptr: opaque data containing notifier event
 */
static int
ice_lag_event_handler(struct notifier_block *notif_blk, unsigned long event,
		      void *ptr)
{
	struct net_device *netdev = netdev_notifier_info_to_dev(ptr);
	struct net_device *upper_netdev;
	struct ice_lag_work *lag_work;
	struct ice_lag *lag;

	if (event != NETDEV_CHANGEUPPER && event != NETDEV_BONDING_INFO &&
	    event != NETDEV_UNREGISTER)
		return NOTIFY_DONE;

	if (!(netdev->priv_flags & IFF_BONDING))
		return NOTIFY_DONE;

	lag = container_of(notif_blk, struct ice_lag, notif_block);
	if (!lag->netdev)
		return NOTIFY_DONE;

	if (event == NETDEV_CHANGEUPPER) {
		struct netdev_notifier_changeupper_info *info = ptr;

		upper_netdev = info->upper_dev;
	} else {
		upper_netdev = netdev_master_upper_dev_get(netdev);
	}

	/* foreign ports matter only while in our bond and it is alive */
	if (!netif_is_ice(netdev) &&
	    (event == NETDEV_UNREGISTER || !upper_netdev ||
	     upper_netdev != READ_ONCE(lag->upper_netdev) ||
	     upper_netdev->reg_state != NETREG_REGISTERED))
		return NOTIFY_DONE;

	/* Check that the netdev is in the working namespace */
	if (!net_eq(dev_net(netdev), &init_net))
		return NOTIFY_DONE;

	lag_work = ice_lag_alloc_work(lag, event, netdev, upper_netdev);
	if (!lag_work)
		return -ENOMEM;

	switch (event) {
	case NETDEV_CHANGEUPPER:
		lag_work->info.changeupper_info =
			*((struct netdev_notifier_changeupper_info *)ptr);
		break;
	case NETDEV_BONDING_INFO:
		lag_work->info.bonding_info =
			*((struct netdev_notifier_bonding_info *)ptr);
		break;
	default:
		lag_work->info.notifier_info =
			*((struct netdev_notifier_info *)ptr);
		break;
	}

	queue_work(ice_lag_wq, &lag_work->lag_task);
	return NOTIFY_DONE;
}

/**
 * ice_register_lag_handler - register LAG handler on netdev
 * @lag: LAG struct
 */
static int ice_register_lag_handler(struct ice_lag *lag)
{
	struct notifier_block *notif_blk = &lag->notif_block;
	struct device *dev = ice_pf_to_dev(lag->pf);

	if (!notif_blk->notifier_call) {
		notif_blk->notifier_call = ice_lag_event_handler;
		if (register_netdevice_notifier(notif_blk)) {
			notif_blk->notifier_call = NULL;
			dev_err(dev, "FAIL register LAG event handler!\n");
			return -EINVAL;
		}
		dev_dbg(dev, "LAG event handler registered\n");
	}
	return 0;
}

/**
 * ice_unregister_lag_handler - unregister LAG handler on netdev
 * @lag: LAG struct
 */
static void ice_unregister_lag_handler(struct ice_lag *lag)
{
	struct notifier_block *notif_blk = &lag->notif_block;
	struct device *dev = ice_pf_to_dev(lag->pf);

	if (notif_blk->notifier_call) {
		unregister_netdevice_notifier(notif_blk);
		dev_dbg(dev, "LAG event handler unregistered\n");
	}
}

/**
 * ice_lag_map_recipe - associate a LAG recipe with this PF's default profiles
 * @hw: HW struct of the PF that will use the recipe
 * @rid: recipe ID
 *
 * Recipe-to-profile association is per function, so a recipe shared across
 * PFs has to be mapped by each PF that installs rules with it.
 */
static void ice_lag_map_recipe(struct ice_hw *hw, u16 rid)
{
	DECLARE_BITMAP(recipe_bits, ICE_MAX_NUM_RECIPES);
	int n;

	for (n = 0; n < ICE_MAX_NUM_PROFILES; n++) {
		if (ice_aq_get_recipe_to_profile(hw, n, (u8 *)recipe_bits,
						 NULL))
			continue;

		if (test_bit(ICE_SW_LKUP_DFLT, recipe_bits) &&
		    !test_bit(rid, recipe_bits)) {
			set_bit(rid, recipe_bits);
			ice_aq_map_recipe_to_profile(hw, n, (u8 *)recipe_bits,
						     NULL);
		}
	}
}

/**
 * ice_create_lag_recipe
 * @hw: pointer to HW struct
 * @rid: pointer to u16 to pass back recipe index
 * @base_recipe: recipe to base the new recipe on
 * @prio: priority for new recipe
 *
 * function returns 0 or error
 */
static int ice_create_lag_recipe(struct ice_hw *hw, u16 *rid,
				 const u8 *base_recipe, u8 prio)
{
	struct ice_aqc_recipe_data_elem *new_rcp;
	int err;

	err = ice_alloc_recipe(hw, rid);
	if (err)
		return err;

	new_rcp = kzalloc(sizeof(*new_rcp), GFP_KERNEL);
	if (!new_rcp) {
		err = -ENOMEM;
		goto free_rid;
	}

	memcpy(new_rcp, base_recipe, ICE_RECIPE_LEN);
	new_rcp->content.act_ctrl_fwd_priority = prio;
	new_rcp->content.rid = *rid | ICE_AQ_RECIPE_ID_IS_ROOT;
	new_rcp->recipe_indx = *rid;
	bitmap_zero((unsigned long *)new_rcp->recipe_bitmap,
		    ICE_MAX_NUM_RECIPES);

	ice_set_recipe_index(*rid, new_rcp->recipe_bitmap);

	err = ice_aq_add_recipe(hw, new_rcp, 1, NULL);
	kfree(new_rcp);
	if (err)
		goto free_rid;

	ice_lag_map_recipe(hw, *rid);
	return 0;

free_rid:
	ice_free_hw_res(hw, ICE_AQC_RES_TYPE_RECIPE, 1, rid);
	return err;
}

/**
 * ice_lag_get_recipes - acquire the adapter-wide LAG switch recipes
 * @pf: PF struct that is initializing LAG support
 *
 * The four LAG recipes are fixed, PF-independent templates, but the switch
 * recipe table (ICE_MAX_NUM_RECIPES entries) is a single resource shared by
 * every PF of the adapter. Only the first PF to call this actually creates
 * the recipes; every other PF just takes a reference on the ones already
 * created. Without this sharing, a multi-port breakout adapter (e.g. an
 * 8x25G card presenting 8 PFs) would consume 4 recipes per PF for what are
 * functionally identical recipes, and can exhaust the shared table before
 * every PF finishes initializing LAG.
 */
static int ice_lag_get_recipes(struct ice_pf *pf)
{
	struct ice_adapter *adapter = pf->adapter;
	u16 *rid = adapter->lag_recipes;
	struct ice_hw *hw = &pf->hw;
	int i, err = 0;

	scoped_guard(whole_device, pf) {
		if (adapter->lag_recipe_refcnt) {
			adapter->lag_recipe_refcnt++;
			for (i = 0; i < ICE_LAG_NUM_RECIPES; i++)
				ice_lag_map_recipe(hw, rid[i]);
			return 0;
		}

		for (i = 0; i < ICE_LAG_NUM_RECIPES; i++) {
			err = ice_create_lag_recipe(hw, &rid[i],
						    ice_lag_rcp_tmpl[i].base,
						    ice_lag_rcp_tmpl[i].prio);
			if (err)
				break;
		}

		if (err) {
			while (i--)
				ice_free_hw_res(hw, ICE_AQC_RES_TYPE_RECIPE, 1,
						&rid[i]);
			return err;
		}

		adapter->lag_recipe_refcnt = 1;
	}

	return 0;
}

/**
 * ice_lag_recipe_lost - check whether firmware still holds a recipe
 * @hw: pointer to HW struct
 * @rid: recipe ID
 */
static bool ice_lag_recipe_lost(struct ice_hw *hw, u16 rid)
{
	struct ice_aqc_recipe_data_elem *buf;
	u16 num = ICE_MAX_NUM_RECIPES;
	bool lost;

	buf = kcalloc(num, sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return false;

	lost = ice_aq_get_recipe(hw, buf, &num, rid, NULL) || !num;
	kfree(buf);
	return lost;
}

/**
 * ice_lag_rebuild_recipes - restore the adapter-wide LAG recipes
 * @pf: PF rebuilt after a reset deeper than PFR
 *
 * Such a reset frees the driver-created recipes in firmware. Every PF of the
 * adapter gets here from its own rebuild: the first one re-creates the lost
 * recipes, the others find them in firmware and map them.
 */
void ice_lag_rebuild_recipes(struct ice_pf *pf)
{
	struct ice_adapter *adapter = pf->adapter;
	u16 *rid = adapter->lag_recipes;
	struct ice_hw *hw = &pf->hw;

	mutex_lock(&adapter->whole_dev_lock);

	if (!adapter->lag_recipe_refcnt)
		goto out;

	for (int i = 0; i < ICE_LAG_NUM_RECIPES; i++) {
		if (!ice_lag_recipe_lost(hw, rid[i]))
			ice_lag_map_recipe(hw, rid[i]);
		else if (ice_create_lag_recipe(hw, &rid[i],
					       ice_lag_rcp_tmpl[i].base,
					       ice_lag_rcp_tmpl[i].prio))
			dev_err(ice_pf_to_dev(pf), "Failed to restore LAG recipe %d after reset\n",
				i);
	}

	/* the next bond that needs it creates it again */
	if (adapter->lag_rdma_recipe_created &&
	    ice_lag_recipe_lost(hw, adapter->lag_rdma_recipe_id))
		adapter->lag_rdma_recipe_created = false;

out:
	mutex_unlock(&adapter->whole_dev_lock);
}

/**
 * ice_lag_put_recipes - release this PF's reference on the adapter-wide
 *			 LAG switch recipes
 * @pf: PF struct that is tearing down LAG support
 *
 * Frees the LAG recipes once the last PF sharing them releases its
 * reference.
 */
static void ice_lag_put_recipes(struct ice_pf *pf)
{
	struct ice_adapter *adapter = pf->adapter;
	struct ice_hw *hw = &pf->hw;

	mutex_lock(&adapter->whole_dev_lock);

	if (WARN_ON(!adapter->lag_recipe_refcnt))
		goto out;

	if (--adapter->lag_recipe_refcnt)
		goto out;

	for (int i = 0; i < ICE_LAG_NUM_RECIPES; i++)
		ice_free_hw_res(hw, ICE_AQC_RES_TYPE_RECIPE, 1,
				&adapter->lag_recipes[i]);
	if (adapter->lag_rdma_recipe_created) {
		ice_release_single_recipe(hw, adapter->lag_rdma_recipe_id);
		adapter->lag_rdma_recipe_created = false;
	}

out:
	mutex_unlock(&adapter->whole_dev_lock);
}

/**
 * ice_lag_move_vf_nodes_tc_sync - move a VF's nodes for a tc during reset
 * @lag: primary interfaces lag struct
 * @dest_hw: HW struct for destination's interface
 * @vsi_num: VSI index in PF space
 * @tc: traffic class to move
 */
static void
ice_lag_move_vf_nodes_tc_sync(struct ice_lag *lag, struct ice_hw *dest_hw,
			      u16 vsi_num, u8 tc)
{
	DEFINE_RAW_FLEX(struct ice_aqc_move_elem, buf, teid, 1);
	struct device *dev = ice_pf_to_dev(lag->pf);
	u16 numq, valq, num_moved, qbuf_size;
	u16 buf_size = __struct_size(buf);
	struct ice_aqc_cfg_txqs_buf *qbuf;
	struct ice_hw *hw = &lag->pf->hw;
	struct ice_sched_node *n_prt;
	__le32 teid, parent_teid;
	struct ice_vsi_ctx *ctx;
	u32 tmp_teid;

	ctx = ice_get_vsi_ctx(hw, vsi_num);
	if (!ctx) {
		dev_warn(dev, "LAG rebuild failed after reset due to VSI Context failure\n");
		return;
	}

	if (!ctx->sched.vsi_node[tc])
		return;

	numq = ctx->num_lan_q_entries[tc];
	teid = ctx->sched.vsi_node[tc]->info.node_teid;
	tmp_teid = le32_to_cpu(teid);
	parent_teid = ctx->sched.vsi_node[tc]->info.parent_teid;

	if (!tmp_teid || !numq)
		return;

	if (ice_sched_suspend_resume_elems(hw, 1, &tmp_teid, true))
		dev_dbg(dev, "Problem suspending traffic during reset rebuild\n");

	/* reconfig queues for new port */
	qbuf_size = struct_size(qbuf, queue_info, numq);
	qbuf = kzalloc(qbuf_size, GFP_KERNEL);
	if (!qbuf) {
		dev_warn(dev, "Failure allocating VF queue recfg buffer for reset rebuild\n");
		goto resume_sync;
	}

	/* add the per queue info for the reconfigure command buffer */
	valq = ice_lag_qbuf_recfg(hw, qbuf, vsi_num, numq, tc);
	if (!valq) {
		dev_warn(dev, "Failure to reconfig queues for LAG reset rebuild\n");
		goto sync_none;
	}

	if (ice_aq_cfg_lan_txq(hw, qbuf, qbuf_size, numq, hw->port_info->lport,
			       dest_hw->port_info->lport,
			       ICE_AQC_Q_CFG_TC_CHNG, NULL)) {
		dev_warn(dev, "Failure to configure queues for LAG reset rebuild\n");
		goto sync_qerr;
	}

sync_none:
	kfree(qbuf);

	/* find parent in destination tree */
	n_prt = ice_lag_get_sched_parent(dest_hw, tc);
	if (!n_prt)
		goto resume_sync;

	/* Move node to new parent */
	buf->hdr.src_parent_teid = parent_teid;
	buf->hdr.dest_parent_teid = n_prt->info.node_teid;
	buf->hdr.num_elems = cpu_to_le16(1);
	buf->hdr.mode = ICE_AQC_MOVE_ELEM_MODE_KEEP_OWN;
	buf->teid[0] = teid;

	if (ice_aq_move_sched_elems(&lag->pf->hw, 1, buf, buf_size, &num_moved,
				    NULL))
		dev_warn(dev, "Failure to move VF nodes for LAG reset rebuild\n");
	else
		ice_sched_update_parent(n_prt, ctx->sched.vsi_node[tc]);

	goto resume_sync;

sync_qerr:
	kfree(qbuf);

resume_sync:
	if (ice_sched_suspend_resume_elems(hw, 1, &tmp_teid, false))
		dev_warn(dev, "Problem restarting traffic for LAG node reset rebuild\n");
}

/**
 * ice_lag_move_vf_nodes_sync - move vf nodes to active interface
 * @lag: primary interfaces lag struct
 * @dest_hw: lport value for currently active port
 *
 * This function is used in a reset context, outside of event handling,
 * to move the VF nodes to the secondary interface when that interface
 * is the active interface during a reset rebuild
 */
static void
ice_lag_move_vf_nodes_sync(struct ice_lag *lag, struct ice_hw *dest_hw)
{
	struct ice_pf *pf;
	int i, tc;

	if (!lag->primary || !dest_hw)
		return;

	pf = lag->pf;
	ice_for_each_vsi(pf, i)
		if (pf->vsi[i] && pf->vsi[i]->type == ICE_VSI_VF)
			ice_for_each_traffic_class(tc)
				ice_lag_move_vf_nodes_tc_sync(lag, dest_hw, i,
							      tc);
}

/**
 * ice_init_lag - initialize support for LAG
 * @pf: PF struct
 *
 * Alloc memory for LAG structs and initialize the elements.
 * Memory will be freed in ice_deinit_lag
 */
int ice_init_lag(struct ice_pf *pf)
{
	struct device *dev = ice_pf_to_dev(pf);
	struct ice_lag *lag;
	struct ice_vsi *vsi;
	int err;
	u8 i;

	ice_lag_init_feature_support_flag(pf);
	if (!ice_is_feature_supported(pf, ICE_F_ROCE_LAG) &&
	    !ice_is_feature_supported(pf, ICE_F_SRIOV_LAG))
		return 0;

	pf->lag = kzalloc(sizeof(*lag), GFP_KERNEL);
	if (!pf->lag)
		return -ENOMEM;
	lag = pf->lag;

	vsi = ice_get_main_vsi(pf);
	if (!vsi) {
		dev_err(dev, "couldn't get main vsi, link aggregation init fail\n");
		err = -EIO;
		goto lag_error;
	}

	lag->pf = pf;
	lag->netdev = vsi->netdev;
	lag->active_port = ICE_LAG_INVALID_PORT;
	lag->port_bitmap = 0x0;
	lag->bonded = false;
	lag->bond_aa = false;
	lag->need_fltr_cfg = false;
	lag->bond_id = -1;
	lag->upper_netdev = NULL;
	lag->notif_block.notifier_call = NULL;
	memset(lag->sec_vf, 0, sizeof(lag->sec_vf));
	lag->netdev_head = NULL;
	ice_for_each_traffic_class(i)
		memset(&pf->lag->rdma_qset[i], 0,
		       sizeof(struct iidc_rdma_qset_params));

	err = ice_register_lag_handler(lag);
	if (err) {
		dev_warn(dev, "INIT LAG: Failed to register event handler\n");
		goto lag_error;
	}

	err = ice_lag_get_recipes(pf);
	if (err)
		goto lag_unregister_handler;

	ice_display_lag_info(lag);

	dev_dbg(dev, "INIT LAG complete\n");
	return 0;

lag_unregister_handler:
	ice_unregister_lag_handler(lag);
lag_error:
	kfree(lag);
	pf->lag = NULL;
	return err;
}

/**
 * ice_deinit_lag - Clean up LAG
 * @pf: PF struct
 *
 * Clean up kernel LAG info and free memory
 * This function is meant to only be called on driver remove/shutdown
 */
void ice_deinit_lag(struct ice_pf *pf)
{
	struct ice_lag *lag = pf->lag;

	if (!lag)
		return;

	if (lag->pf)
		ice_unregister_lag_handler(lag);

	/* lag events (some of which drop lag_mutex while notifying the aux
	 * driver) run from this workqueue and rely on pf->lag staying valid,
	 * so it has to be flushed before lag is freed
	 */
	flush_workqueue(ice_lag_wq);

	/* avoid orphaning the RDMA filter/rule/recipe if unloaded while
	 * still bonded - mirrors the bond-unlink cleanup path
	 */
	if (lag->pf && lag->bonded) {
		if (!lag->primary)
			ice_lag_rdma_del_fltr(lag);
		else if (lag->bond_id >= 0)
			ida_free(&ice_lag_ida, lag->bond_id);

		ice_lag_rdma_del_action(lag);
	}

	ice_lag_put_recipes(pf);

	kfree(lag);

	pf->lag = NULL;
}

/**
 * ice_lag_forget_hw - drop the handles of a PF's freed LAG resources
 * @lag: lag struct of a PF whose rebuild freed all it owned in firmware
 */
static void ice_lag_forget_hw(struct ice_lag *lag)
{
	lag->swid_linked = false;
	lag->swid_shared = false;
	lag->pfmac_unicst_idx = 0;
	lag->pfmac_bdcst_idx = 0;
	lag->pfmac_lacp_idx = 0;
	lag->cp_rule_idx = 0;
	lag->act_act_rule_idx = 0;
	lag->pf_rx_rule_id = 0;
	lag->pf_tx_rule_id = 0;
	lag->lport_rule_idx = 0;
	memset(&lag->fltr, 0, sizeof(lag->fltr));
	lag->action_valid = false;
	memset(lag->rdma_qset, 0, sizeof(lag->rdma_qset));
	memset(lag->rdma_qsets, 0, sizeof(lag->rdma_qsets));
}

/**
 * ice_lag_rebuild - restore the LAG state of a PF after its rebuild
 * @pf: PF that was rebuilt
 *
 * The rebuild freed everything the PF owned in firmware. A primary sets its
 * part of the bond up again right away. A secondary may be rebuilt before its
 * primary, so it is detached and joins the primary again once neither of them
 * is in reset, see ice_lag_reset_done().
 */
void ice_lag_rebuild(struct ice_pf *pf)
{
	struct ice_lag_netdev_list ndlist;
	struct iidc_core_dev_info *cdev;
	struct ice_lag *lag = pf->lag;

	if (!lag)
		return;

	INIT_LIST_HEAD(&ndlist.node);

	mutex_lock(&pf->lag_mutex);
	/* also when the bond was deleted while this PF was in reset */
	ice_lag_forget_hw(lag);
	if (!lag->bonded)
		goto unlock;

	ice_lag_build_netdev_list(lag, &ndlist);
	if (!lag->primary) {
		lag->bonded = false;
		lag->need_fltr_cfg = false;
		ice_clear_rdma_cap(pf);
		goto out;
	}

	ice_lag_primary_swid(lag, true);
	ice_lag_cfg_pfmac_fltrs(lag, true);
	ice_lag_cfg_mode_fltrs(lag, lag);
	cdev = ICE_FIND_CDEV_INFO(pf, IIDC_RDMA_ID);
	if (cdev && cdev->bond_aa) {
		/* the secondary rejoins after its own rebuild */
		cdev->rdma_port_bitmap &= ~IIDC_RDMA_SECONDARY_PORT;
		cdev->rdma_ports[ICE_LAGS_IDX] = IIDC_RDMA_INVALID_PORT;
	}

	if (ice_is_feature_supported(pf, ICE_F_ROCE_LAG) &&
	    ice_lag_rdma_create_fltr(lag))
		netdev_warn(lag->netdev, "Error creating RoCEv2 filter\n");

	/* the service task plugs the bond's RDMA device after the rebuild */
	if (ice_is_feature_supported(pf, ICE_F_ROCE_LAG) &&
	    ice_is_bond_rdma_cap(lag))
		ice_set_rdma_cap(pf);
	else
		ice_clear_rdma_cap(pf);

out:
	ice_lag_destroy_netdev_list(lag, &ndlist);
unlock:
	mutex_unlock(&pf->lag_mutex);
}

/**
 * ice_lag_prepare_reset - detach the bond members a PF's own reset affects
 * @pf: PF about to go through a function level reset
 *
 * The reset frees the PF's switch and scheduler resources while the rest of
 * the adapter keeps running. A primary's reset takes its SWID from all bond
 * members, a secondary's only its own rules. Detach the affected members while
 * the HW is still alive, and stop sharing a primary's SWID. They rejoin once
 * the PF has been rebuilt, see ice_lag_reset_done(), so they don't get an RDMA
 * device of their own.
 */
void ice_lag_prepare_reset(struct ice_pf *pf)
{
	struct ice_lag_netdev_list ndlist, *entry, *n;
	struct ice_lag *lag = pf->lag;
	bool primary = false;

	if (!lag)
		return;

	INIT_LIST_HEAD(&ndlist.node);

	mutex_lock(&pf->lag_mutex);
	if (lag->bonded) {
		ice_lag_build_netdev_list(lag, &ndlist);
		list_for_each_entry(entry, &ndlist.node, node)
			dev_hold(entry->netdev);
		lag->netdev_head = NULL;
		primary = lag->primary;
	}
	mutex_unlock(&pf->lag_mutex);

	list_for_each_entry_safe(entry, n, &ndlist.node, node) {
		struct ice_lag *m_lag = ice_netdev_to_lag(entry->netdev);

		if (m_lag && (primary ? m_lag != lag : m_lag == lag)) {
			struct ice_lag_netdev_list m_list;

			mutex_lock(&m_lag->pf->lag_mutex);
			if (m_lag->bonded && !m_lag->primary) {
				ice_lag_build_netdev_list(m_lag, &m_list);
				ice_lag_detach(m_lag, false);
				ice_lag_destroy_netdev_list(m_lag, &m_list);
				netdev_info(m_lag->netdev, "LAG offload paused for a function reset\n");
			}
			mutex_unlock(&m_lag->pf->lag_mutex);
		}

		dev_put(entry->netdev);
		list_del(&entry->node);
		kfree(entry);
	}

	if (!primary)
		return;

	/* the function reset leaves the SWID marked shared */
	mutex_lock(&pf->lag_mutex);
	if (lag->bonded) {
		ice_lag_build_netdev_list(lag, &ndlist);
		ice_lag_primary_swid(lag, false);
		ice_lag_destroy_netdev_list(lag, &ndlist);
	}
	mutex_unlock(&pf->lag_mutex);
}

/**
 * ice_lag_reset_done - continue a bond's LAG offload after a PF reset
 * @pf: PF whose reset completed
 *
 * Both ends of a bond may be reset, e.g. by a CORER, and their rebuilds
 * complete in any order. Each PF lets the detached members of its bond rejoin
 * when its own reset completes, so the last one to complete finds both ends
 * ready.
 */
void ice_lag_reset_done(struct ice_pf *pf)
{
	struct ice_lag_netdev_list ndlist;
	struct ice_lag *lag = pf->lag;

	if (!lag)
		return;

	INIT_LIST_HEAD(&ndlist.node);

	mutex_lock(&pf->lag_mutex);
	if (lag->upper_netdev) {
		ice_lag_build_netdev_list(lag, &ndlist);
		ice_lag_queue_members(lag, ICE_LAG_EVENT_REJOIN,
				      lag->upper_netdev);
		ice_lag_destroy_netdev_list(lag, &ndlist);
	}
	mutex_unlock(&pf->lag_mutex);
}

/**
 * ice_lag_is_switchdev_running
 * @pf: pointer to PF structure
 *
 * Check if switchdev is running on any of the interfaces connected to lag.
 */
bool ice_lag_is_switchdev_running(struct ice_pf *pf)
{
	struct net_device *upper, *tmp_nd;
	struct ice_lag *lag = pf->lag;

	if (!ice_is_feature_supported(pf, ICE_F_SRIOV_LAG) || !lag)
		return false;

	rcu_read_lock();
	upper = ice_lag_upper_rcu(lag);
	if (!upper) {
		rcu_read_unlock();
		return false;
	}

	for_each_netdev_in_bond_rcu(upper, tmp_nd) {
		struct ice_netdev_priv *priv = netdev_priv(tmp_nd);

		if (!netif_is_ice(tmp_nd) || !priv || !priv->vsi ||
		    !priv->vsi->back)
			continue;

		if (ice_is_switchdev_running(priv->vsi->back)) {
			rcu_read_unlock();
			return true;
		}
	}
	rcu_read_unlock();

	return false;
}
#endif /* HAVE_NETDEV_UPPER_INFO */
