/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (C) 2018-2026 Intel Corporation */

#ifndef _ICE_ADAPTER_H_
#define _ICE_ADAPTER_H_

#include <linux/types.h>
#include <linux/spinlock_types.h>
#ifdef HAVE_XARRAY_API
#include <linux/xarray.h>
#endif /* HAVE_XARRAY_API */
#include "kcompat.h"

struct pci_dev;
struct ice_pf;

enum ice_lag_recipe {
	ICE_LAG_RCP_DFLT_VSI,
	ICE_LAG_RCP_LPORT,
	ICE_LAG_RCP_ACT_ACT,
	ICE_LAG_RCP_PFMAC,
	ICE_LAG_NUM_RECIPES
};

/**
 * struct ice_adapter - PCI adapter resources shared across PFs
 * @ptp_gltsyn_time_lock: Spinlock protecting access to the GLTSYN_TIME
 *                        register of the PTP clock.
 * @refcount: Reference count. struct ice_pf objects hold the references.
 * @ctrl_pf: Control PF of the adapter
 * @ptp_ports: PTP ports array
 * @whole_dev_lock: the lock that should be used to serialize FW/HW
 *                  re/configuration, or any other operation that requires
 *                  to be serialized over whole device (all PFs on given card)
 * @global_cfg_lock_sw: software mutex mirroring the firmware Global Config
 *                      Lock. Held while a DDP package download owns the
 *                      firmware lock so unrelated AQ commands from the PFs of
 *                      this device block. Scoped per device so AQ traffic on
 *                      other devices is not serialized against this one.
 * @lag_recipes: shared LAG switch recipe IDs, indexed by enum ice_lag_recipe
 * @lag_recipe_refcnt: number of PFs currently sharing the LAG recipes above,
 *                     protected by @whole_dev_lock. The switch recipe table
 *                     is a single, finite resource shared by every PF on the
 *                     card, so the recipes are created once, by the first PF
 *                     to call ice_init_lag(), and freed once, by the last PF
 *                     to call ice_deinit_lag(), instead of every PF creating
 *                     its own duplicate set.
 * @lag_rdma_recipe_id: shared RDMA/RoCEv2 LAG large-action advanced recipe ID
 * @lag_rdma_recipe_created: @lag_rdma_recipe_id is valid, protected by
 *                          @whole_dev_lock. Every bond's secondary interface
 *                          wants the same match template, so the recipe is
 *                          created on first use and kept until the last PF
 *                          releases the LAG recipes. It must not be freed
 *                          when a bond goes away: the PF that created it
 *                          keeps it in its software recipe list, so a free
 *                          done by another PF leaves that list stale and
 *                          the next bond's rule is rejected by firmware.
 */
struct ice_adapter {
	refcount_t refcount;
	/* For access to the GLTSYN_TIME register */
	spinlock_t ptp_gltsyn_time_lock;

	struct ice_pf *ctrl_pf;
	struct xarray ptp_ports;

	struct mutex whole_dev_lock;
	struct mutex global_cfg_lock_sw; /* mirrors FW Global Config Lock */

	u16 lag_recipes[ICE_LAG_NUM_RECIPES];
	unsigned int lag_recipe_refcnt;
	u16 lag_rdma_recipe_id;
	bool lag_rdma_recipe_created;
};

struct ice_adapter *ice_adapter_get(const struct pci_dev *pdev);
void ice_adapter_put(const struct pci_dev *pdev);

#endif /* _ICE_ADAPTER_H */
