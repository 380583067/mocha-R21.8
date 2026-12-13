/*
 * drivers/video/tegra/dc/ext/util.c
 *
 * Copyright (c) 2011-2014, NVIDIA CORPORATION, All rights reserved.
 *
 * Author: Robert Morell <rmorell@nvidia.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 */

#include <linux/err.h>
#include <linux/types.h>

#include <mach/dc.h>
#include <linux/dma-buf.h>

#include "tegra_dc_ext_priv.h"


int tegra_dc_ext_pin_window(struct tegra_dc_ext_user *user, u32 fd,
			    struct tegra_dc_dmabuf **dc_buf,
			    dma_addr_t *phys_addr)
{
	struct tegra_dc_ext *ext = user->ext;
	struct tegra_dc_dmabuf *dc_dmabuf;
	dma_addr_t dma_addr;

	*dc_buf = NULL;
	*phys_addr = -1;
	if (!fd)
		return 0;

	dc_dmabuf = kzalloc(sizeof(*dc_dmabuf), GFP_KERNEL);
	if (!dc_dmabuf)
		return -ENOMEM;

	dc_dmabuf->buf = dma_buf_get(fd);
	if (IS_ERR_OR_NULL(dc_dmabuf->buf))
		goto buf_fail;

	/* [mocha 2026-12-13] Back to the parent.
	 *
	 * Attaching to ext->dev instead - on the theory that the display itself is
	 * the device with an address space - does not boot. The tablet comes up in
	 * recovery, so whatever dma_map_sg_attrs() does against that device takes the
	 * display down before anything can be measured. Reverted; the parent stands.
	 */
	dc_dmabuf->attach = dma_buf_attach(dc_dmabuf->buf, ext->dev->parent);
	if (IS_ERR_OR_NULL(dc_dmabuf->attach))
		goto attach_fail;

	dc_dmabuf->sgt = dma_buf_map_attachment(dc_dmabuf->attach,
						DMA_TO_DEVICE);
	if (IS_ERR_OR_NULL(dc_dmabuf->sgt))
		goto sgt_fail;

	/* [mocha 2026-12-13] What the controller is about to be handed, and for
	 * which device it was translated.
	 *
	 * The composer composites correctly and the panel stays black, and the
	 * only thing that differs from the reference kernel is this address: if the
	 * attachment happened against a device that has an SMMU domain, sg_dma_address
	 * is an IOVA and the controller reads the whole surface; if not, it is the
	 * physical address of the first chunk of a surface nvmap took from iovmm,
	 * literally contiguous but physically scattered. The dmabuf is attached to
	 * ext->dev->parent rather than ext->dev, so the parent is what decides it.
	 *
	 * One line per pin, first ten only: this runs per window per frame. */
	{
		static int noted;
		if (noted < 10) {
			struct scatterlist *sg;
			unsigned int nseg = 0, i;
			unsigned long total = 0;
			struct device *par;
			u64 swgids = 0;
			for_each_sg(dc_dmabuf->sgt->sgl, sg, dc_dmabuf->sgt->nents, i) {
				nseg++;
				total += sg->length;
				/* Is the IOVA space the controller will read
				 * actually one contiguous run? It reads from the
				 * first address linearly for the whole surface, so a
				 * hole between segments is a hole it reads into. */
				if (noted < 2)
					pr_info("mocha seg %u: dma=0x%llx len=%u\n",
						i,
						(unsigned long long)sg_dma_address(sg),
						sg->length);
			}
			noted++;
			par = ext->dev->parent;
			/*
			 * Read the property here rather than through the SMMU
			 * driver's helper - that one is not exported. This is the
			 * same property, read the same way.
			 */
			swgids = 0;
			if (par != NULL && par->of_node != NULL) {
				const __be32 *prop;
				int bytes = 0;
				int k;
				prop = of_get_property(par->of_node,
						"nvidia,memory-clients", &bytes);
				for (k = 0; prop != NULL &&
						k < bytes / (int)sizeof(*prop); k++) {
					swgids |= 1ULL << be32_to_cpup(prop + k);
				}
			}
			pr_info("mocha pin: dev=%s parent=%s iommu=%d nents=%u "
				"segs=%u total=%lu first=0x%llx par_node=%s swgids=0x%llx "
				"dev_iommu=%d\n",
				dev_name(ext->dev),
				par ? dev_name(par) : "(none)",
				par && par->archdata.iommu ? 1 : 0,
				dc_dmabuf->sgt->nents, nseg, total,
				(unsigned long long)sg_dma_address(dc_dmabuf->sgt->sgl),
				par && par->of_node ? par->of_node->full_name : "(no of_node)",
				(unsigned long long)swgids,
				ext->dev->archdata.iommu ? 1 : 0);
		}
	}

	dma_addr = sg_dma_address(dc_dmabuf->sgt->sgl);
	if (dma_addr)
		*phys_addr = dma_addr;
	else
		*phys_addr = sg_phys(dc_dmabuf->sgt->sgl);

	*dc_buf = dc_dmabuf;

	return 0;
sgt_fail:
	dma_buf_detach(dc_dmabuf->buf, dc_dmabuf->attach);
attach_fail:
	dma_buf_put(dc_dmabuf->buf);
buf_fail:
	kfree(dc_dmabuf);
	return -ENOMEM;
}
