// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */

#include <drm/panfrost_drm.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-fence-chain.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/interval_tree.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sched.h>
#include <linux/shmem_fs.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>

#include "panfrost_device.h"
#include "panfrost_mmu.h"
#include "panfrost_gem.h"
#include "panfrost_features.h"
#include "panfrost_regs.h"

#define mmu_write(dev, reg, data) writel(data, dev->iomem + reg)
#define mmu_read(dev, reg) readl(dev->iomem + reg)

static u64 mair_to_memattr(u64 mair, bool coherent)
{
	u64 memattr = 0;
	u32 i;

	for (i = 0; i < 8; i++) {
		u8 in_attr = mair >> (8 * i), out_attr;
		u8 outer = in_attr >> 4, inner = in_attr & 0xf;

		/* For caching to be enabled, inner and outer caching policy
		 * have to be both write-back, if one of them is write-through
		 * or non-cacheable, we just choose non-cacheable. Device
		 * memory is also translated to non-cacheable.
		 */
		if (!(outer & 3) || !(outer & 4) || !(inner & 4)) {
			out_attr = AS_MEMATTR_AARCH64_INNER_OUTER_NC |
				   AS_MEMATTR_AARCH64_SH_MIDGARD_INNER |
				   AS_MEMATTR_AARCH64_INNER_ALLOC_EXPL(false, false);
		} else {
			out_attr = AS_MEMATTR_AARCH64_INNER_OUTER_WB |
				   AS_MEMATTR_AARCH64_INNER_ALLOC_EXPL(inner & 1, inner & 2);
			/* Use SH_MIDGARD_INNER mode when device isn't coherent,
			 * so SH_IS, which is used when IOMMU_CACHE is set, maps
			 * to Mali's internal-shareable mode. As per the Mali
			 * Spec, inner and outer-shareable modes aren't allowed
			 * for WB memory when coherency is disabled.
			 * Use SH_CPU_INNER mode when coherency is enabled, so
			 * that SH_IS actually maps to the standard definition of
			 * inner-shareable.
			 */
			if (!coherent)
				out_attr |= AS_MEMATTR_AARCH64_SH_MIDGARD_INNER;
			else
				out_attr |= AS_MEMATTR_AARCH64_SH_CPU_INNER;
		}

		memattr |= (u64)out_attr << (8 * i);
	}

	return memattr;
}

static int wait_ready(struct panfrost_device *pfdev, u32 as_nr)
{
	int ret;
	u32 val;

	/* Wait for the MMU status to indicate there is no active command, in
	 * case one is pending. */
	ret = readl_relaxed_poll_timeout_atomic(pfdev->iomem + AS_STATUS(as_nr),
		val, !(val & AS_STATUS_AS_ACTIVE), 10, 100000);

	if (ret) {
		/* The GPU hung, let's trigger a reset */
		panfrost_device_schedule_reset(pfdev);
		dev_err(pfdev->base.dev, "AS_ACTIVE bit stuck\n");
	}

	return ret;
}

static int write_cmd(struct panfrost_device *pfdev, u32 as_nr, u32 cmd)
{
	int status;

	/* write AS_COMMAND when MMU is ready to accept another command */
	status = wait_ready(pfdev, as_nr);
	if (!status)
		mmu_write(pfdev, AS_COMMAND(as_nr), cmd);

	return status;
}

static void lock_region(struct panfrost_device *pfdev, u32 as_nr,
			u64 region_start, u64 size)
{
	u8 region_width;
	u64 region;
	u64 region_end = region_start + size;

	if (!size)
		return;

	/*
	 * The locked region is a naturally aligned power of 2 block encoded as
	 * log2 minus(1).
	 * Calculate the desired start/end and look for the highest bit which
	 * differs. The smallest naturally aligned block must include this bit
	 * change, the desired region starts with this bit (and subsequent bits)
	 * zeroed and ends with the bit (and subsequent bits) set to one.
	 */
	region_width = max(fls64(region_start ^ (region_end - 1)),
			   const_ilog2(AS_LOCK_REGION_MIN_SIZE)) - 1;

	/*
	 * Mask off the low bits of region_start (which would be ignored by
	 * the hardware anyway)
	 */
	region_start &= GENMASK_ULL(63, region_width);

	region = region_width | region_start;

	/* Lock the region that needs to be updated */
	mmu_write(pfdev, AS_LOCKADDR_LO(as_nr), lower_32_bits(region));
	mmu_write(pfdev, AS_LOCKADDR_HI(as_nr), upper_32_bits(region));
	write_cmd(pfdev, as_nr, AS_COMMAND_LOCK);
}


static int mmu_hw_do_operation_locked(struct panfrost_device *pfdev, int as_nr,
				      u64 iova, u64 size, u32 op)
{
	if (as_nr < 0)
		return 0;

	if (op != AS_COMMAND_UNLOCK)
		lock_region(pfdev, as_nr, iova, size);

	/* Run the MMU operation */
	write_cmd(pfdev, as_nr, op);

	/* Wait for the flush to complete */
	return wait_ready(pfdev, as_nr);
}

static int mmu_hw_do_operation(struct panfrost_device *pfdev,
			       struct panfrost_mmu *mmu,
			       u64 iova, u64 size, u32 op)
{
	int ret;

	spin_lock(&pfdev->as_lock);
	ret = mmu_hw_do_operation_locked(pfdev, mmu->as, iova, size, op);
	spin_unlock(&pfdev->as_lock);
	return ret;
}

static void panfrost_mmu_enable(struct panfrost_device *pfdev, struct panfrost_mmu *mmu)
{
	int as_nr = mmu->as;
	u64 transtab = mmu->cfg.transtab;
	u64 memattr = mmu->cfg.memattr;
	u64 transcfg = mmu->cfg.transcfg;

	mmu_hw_do_operation_locked(pfdev, as_nr, 0, ~0ULL, AS_COMMAND_FLUSH_MEM);

	mmu_write(pfdev, AS_TRANSTAB_LO(as_nr), lower_32_bits(transtab));
	mmu_write(pfdev, AS_TRANSTAB_HI(as_nr), upper_32_bits(transtab));

	/* Need to revisit mem attrs.
	 * NC is the default, Mali driver is inner WT.
	 */
	mmu_write(pfdev, AS_MEMATTR_LO(as_nr), lower_32_bits(memattr));
	mmu_write(pfdev, AS_MEMATTR_HI(as_nr), upper_32_bits(memattr));

	mmu_write(pfdev, AS_TRANSCFG_LO(as_nr), lower_32_bits(transcfg));
	mmu_write(pfdev, AS_TRANSCFG_HI(as_nr), upper_32_bits(transcfg));

	write_cmd(pfdev, as_nr, AS_COMMAND_UPDATE);
}

static void panfrost_mmu_disable(struct panfrost_device *pfdev, u32 as_nr)
{
	mmu_hw_do_operation_locked(pfdev, as_nr, 0, ~0ULL, AS_COMMAND_FLUSH_MEM);

	mmu_write(pfdev, AS_TRANSTAB_LO(as_nr), 0);
	mmu_write(pfdev, AS_TRANSTAB_HI(as_nr), 0);

	mmu_write(pfdev, AS_MEMATTR_LO(as_nr), 0);
	mmu_write(pfdev, AS_MEMATTR_HI(as_nr), 0);

	mmu_write(pfdev, AS_TRANSCFG_LO(as_nr), AS_TRANSCFG_ADRMODE_UNMAPPED);
	mmu_write(pfdev, AS_TRANSCFG_HI(as_nr), 0);

	write_cmd(pfdev, as_nr, AS_COMMAND_UPDATE);
}

static int mmu_cfg_init_mali_lpae(struct panfrost_mmu *mmu)
{
	struct io_pgtable_cfg *pgtbl_cfg = &mmu->pgtbl_cfg;

	/* TODO: The following fields are duplicated between the MMU and Page
	 * Table config structs. Ideally, should be kept in one place.
	 */
	mmu->cfg.transtab = pgtbl_cfg->arm_mali_lpae_cfg.transtab;
	mmu->cfg.memattr = pgtbl_cfg->arm_mali_lpae_cfg.memattr;
	mmu->cfg.transcfg = AS_TRANSCFG_ADRMODE_LEGACY;

	return 0;
}

static int mmu_cfg_init_aarch64_4k(struct panfrost_mmu *mmu)
{
	struct io_pgtable_cfg *pgtbl_cfg = &mmu->pgtbl_cfg;
	struct panfrost_device *pfdev = mmu->pfdev;

	if (drm_WARN_ON(&pfdev->base, pgtbl_cfg->arm_lpae_s1_cfg.ttbr &
				     ~AS_TRANSTAB_AARCH64_4K_ADDR_MASK))
		return -EINVAL;

	mmu->cfg.transtab = pgtbl_cfg->arm_lpae_s1_cfg.ttbr;

	mmu->cfg.memattr = mair_to_memattr(pgtbl_cfg->arm_lpae_s1_cfg.mair,
					   pgtbl_cfg->coherent_walk);

	mmu->cfg.transcfg = AS_TRANSCFG_PTW_MEMATTR_WB |
			    AS_TRANSCFG_PTW_RA |
			    AS_TRANSCFG_ADRMODE_AARCH64_4K |
			    AS_TRANSCFG_INA_BITS(55 - pgtbl_cfg->ias);
	if (pgtbl_cfg->coherent_walk)
		mmu->cfg.transcfg |= AS_TRANSCFG_PTW_SH_OS;

	return 0;
}

static int panfrost_mmu_cfg_init(struct panfrost_mmu *mmu,
				 enum io_pgtable_fmt fmt)
{
	struct panfrost_device *pfdev = mmu->pfdev;

	switch (fmt) {
	case ARM_64_LPAE_S1:
		return mmu_cfg_init_aarch64_4k(mmu);
	case ARM_MALI_LPAE:
		return mmu_cfg_init_mali_lpae(mmu);
	default:
		/* This should never happen */
		drm_WARN(&pfdev->base, 1, "Invalid pgtable format");
		return -EINVAL;
	}
}

int panfrost_mmu_as_get(struct panfrost_device *pfdev, struct panfrost_mmu *mmu)
{
	int as;

	spin_lock(&pfdev->as_lock);

	as = mmu->as;
	if (as >= 0) {
		int en = atomic_inc_return(&mmu->as_count);
		u32 mask = BIT(as) | BIT(16 + as);

		/*
		 * AS can be retained by active jobs or a perfcnt context,
		 * hence the '+ 1' here.
		 */
		WARN_ON(en >= (NUM_JOB_SLOTS + 1));

		list_move(&mmu->list, &pfdev->as_lru_list);

		if (pfdev->as_faulty_mask & mask) {
			/* Unhandled pagefault on this AS, the MMU was
			 * disabled. We need to re-enable the MMU after
			 * clearing+unmasking the AS interrupts.
			 */
			mmu_write(pfdev, MMU_INT_CLEAR, mask);
			mmu_write(pfdev, MMU_INT_MASK, ~pfdev->as_faulty_mask);
			pfdev->as_faulty_mask &= ~mask;
			panfrost_mmu_enable(pfdev, mmu);
		}

		goto out;
	}

	/* Check for a free AS */
	as = ffz(pfdev->as_alloc_mask);
	if (!(BIT(as) & pfdev->features.as_present)) {
		struct panfrost_mmu *lru_mmu;

		list_for_each_entry_reverse(lru_mmu, &pfdev->as_lru_list, list) {
			if (!atomic_read(&lru_mmu->as_count))
				break;
		}
		if (WARN_ON(&lru_mmu->list == &pfdev->as_lru_list)) {
			as = -EBUSY;
			goto out;
		}

		list_del_init(&lru_mmu->list);
		as = lru_mmu->as;

		WARN_ON(as < 0);
		lru_mmu->as = -1;
	}

	/* Assign the free or reclaimed AS to the FD */
	mmu->as = as;
	set_bit(as, &pfdev->as_alloc_mask);
	atomic_set(&mmu->as_count, 1);
	list_add(&mmu->list, &pfdev->as_lru_list);

	dev_dbg(pfdev->base.dev,
		"Assigned AS%d to mmu %p, alloc_mask=%lx",
		as, mmu, pfdev->as_alloc_mask);

	panfrost_mmu_enable(pfdev, mmu);

out:
	spin_unlock(&pfdev->as_lock);
	return as;
}

void panfrost_mmu_as_put(struct panfrost_device *pfdev, struct panfrost_mmu *mmu)
{
	atomic_dec(&mmu->as_count);
	WARN_ON(atomic_read(&mmu->as_count) < 0);
}

static void panfrost_mmu_enable_interrupts(struct panfrost_device *pfdev)
{
	mmu_write(pfdev, MMU_INT_CLEAR, ~0);
	mmu_write(pfdev, MMU_INT_MASK, ~0);
}

void panfrost_mmu_reset(struct panfrost_device *pfdev)
{
	struct panfrost_mmu *mmu, *mmu_tmp;

	clear_bit(PANFROST_COMP_BIT_MMU, pfdev->is_suspended);

	spin_lock(&pfdev->as_lock);

	pfdev->as_alloc_mask = 0;
	pfdev->as_faulty_mask = 0;

	list_for_each_entry_safe(mmu, mmu_tmp, &pfdev->as_lru_list, list) {
		mmu->as = -1;
		atomic_set(&mmu->as_count, 0);
		list_del_init(&mmu->list);
	}

	spin_unlock(&pfdev->as_lock);

	panfrost_mmu_enable_interrupts(pfdev);
}

static size_t get_pgsize(u64 addr, size_t size, size_t *count)
{
	/*
	 * io-pgtable only operates on multiple pages within a single table
	 * entry, so we need to split at boundaries of the table size, i.e.
	 * the next block size up. The distance from address A to the next
	 * boundary of block size B is logically B - A % B, but in unsigned
	 * two's complement where B is a power of two we get the equivalence
	 * B - A % B == (B - A) % B == (n * B - A) % B, and choose n = 0 :)
	 */
	size_t blk_offset = -addr % SZ_2M;

	if (blk_offset || size < SZ_2M) {
		*count = min_not_zero(blk_offset, size) / SZ_4K;
		return SZ_4K;
	}
	blk_offset = -addr % SZ_1G ?: SZ_1G;
	*count = min(blk_offset, size) / SZ_2M;
	return SZ_2M;
}

static void panfrost_mmu_flush_range(struct panfrost_device *pfdev,
				     struct panfrost_mmu *mmu,
				     u64 iova, u64 size)
{
	if (mmu->as < 0)
		return;

	pm_runtime_get_noresume(pfdev->base.dev);

	/* Flush the PTs only if we're already awake */
	if (pm_runtime_active(pfdev->base.dev))
		mmu_hw_do_operation(pfdev, mmu, iova, size, AS_COMMAND_FLUSH_PT);

	pm_runtime_put_autosuspend(pfdev->base.dev);
}

static void mmu_unmap_range(struct panfrost_mmu *mmu, u64 iova, size_t len)
{
	struct io_pgtable_ops *ops = mmu->pgtbl_ops;
	size_t pgsize, unmapped_len = 0;
	size_t unmapped_page, pgcount;

	while (unmapped_len < len) {
		pgsize = get_pgsize(iova, len - unmapped_len, &pgcount);

		unmapped_page = ops->unmap_pages(ops, iova, pgsize, pgcount, NULL);
		WARN_ON(unmapped_page != pgsize * pgcount);

		iova += pgsize * pgcount;
		unmapped_len += pgsize * pgcount;
	}
}

static int mmu_map_sg(struct panfrost_device *pfdev, struct panfrost_mmu *mmu,
		      u64 iova, int prot, struct sg_table *sgt)
{
	unsigned int count;
	struct scatterlist *sgl;
	struct io_pgtable_ops *ops = mmu->pgtbl_ops;
	size_t total_mapped = 0;
	u64 start_iova = iova;
	int ret;

	for_each_sgtable_dma_sg(sgt, sgl, count) {
		unsigned long paddr = sg_dma_address(sgl);
		size_t len = sg_dma_len(sgl);

		dev_dbg(pfdev->base.dev,
			"map: as=%d, iova=%llx, paddr=%lx, len=%zx",
			mmu->as, iova, paddr, len);

		while (len) {
			size_t pgcount, mapped = 0;
			size_t pgsize = get_pgsize(iova | paddr, len, &pgcount);

			ret = ops->map_pages(ops, iova, paddr, pgsize, pgcount, prot,
				       GFP_KERNEL, &mapped);
			if (ret)
				goto err_unmap_pages;

			/* Don't get stuck if things have gone wrong */
			mapped = max(mapped, pgsize);
			total_mapped += mapped;
			iova += mapped;
			paddr += mapped;
			len -= mapped;
		}
	}

	panfrost_mmu_flush_range(pfdev, mmu, start_iova, iova - start_iova);

	return 0;

err_unmap_pages:
	mmu_unmap_range(mmu, start_iova, total_mapped);
	return ret;
}

int panfrost_mmu_map(struct panfrost_gem_mapping *mapping)
{
	struct panfrost_gem_object *bo = mapping->obj;
	struct drm_gem_shmem_object *shmem = &bo->base;
	struct drm_gem_object *obj = &shmem->base;
	struct panfrost_device *pfdev = to_panfrost_device(obj->dev);
	struct sg_table *sgt;
	int prot = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
	int ret;

	if (WARN_ON(mapping->active))
		return 0;

	if (bo->noexec)
		prot |= IOMMU_NOEXEC;

	sgt = drm_gem_shmem_get_pages_sgt(shmem);
	if (WARN_ON(IS_ERR(sgt)))
		return PTR_ERR(sgt);

	ret = mmu_map_sg(pfdev, mapping->mmu, mapping->mmnode.start << PAGE_SHIFT,
			 prot, sgt);
	if (ret)
		goto err_put_pages;

	mapping->active = true;

	return 0;

err_put_pages:
	drm_gem_shmem_put_pages_locked(shmem);
	return ret;
}

void panfrost_mmu_unmap(struct panfrost_gem_mapping *mapping)
{
	struct panfrost_gem_object *bo = mapping->obj;
	struct drm_gem_object *obj = &bo->base.base;
	struct panfrost_device *pfdev = to_panfrost_device(obj->dev);
	struct io_pgtable_ops *ops = mapping->mmu->pgtbl_ops;
	u64 iova = mapping->mmnode.start << PAGE_SHIFT;
	size_t len = mapping->mmnode.size << PAGE_SHIFT;
	size_t unmapped_len = 0;

	if (WARN_ON(!mapping->active))
		return;

	dev_dbg(pfdev->base.dev, "unmap: as=%d, iova=%llx, len=%zx",
		mapping->mmu->as, iova, len);

	while (unmapped_len < len) {
		size_t unmapped_page, pgcount;
		size_t pgsize = get_pgsize(iova, len - unmapped_len, &pgcount);

		if (bo->is_heap)
			pgcount = 1;
		if (!bo->is_heap || ops->iova_to_phys(ops, iova)) {
			unmapped_page = ops->unmap_pages(ops, iova, pgsize, pgcount, NULL);
			WARN_ON(unmapped_page != pgsize * pgcount);
		}
		iova += pgsize * pgcount;
		unmapped_len += pgsize * pgcount;
	}

	panfrost_mmu_flush_range(pfdev, mapping->mmu,
				 mapping->mmnode.start << PAGE_SHIFT, len);
	mapping->active = false;
}

static void mmu_tlb_inv_context_s1(void *cookie)
{}

static void mmu_tlb_sync_context(void *cookie)
{
	//struct panfrost_mmu *mmu = cookie;
	// TODO: Wait 1000 GPU cycles for HW_ISSUE_6367/T60X
}

static void mmu_tlb_flush_walk(unsigned long iova, size_t size, size_t granule,
			       void *cookie)
{
	mmu_tlb_sync_context(cookie);
}

static const struct iommu_flush_ops mmu_tlb_ops = {
	.tlb_flush_all	= mmu_tlb_inv_context_s1,
	.tlb_flush_walk = mmu_tlb_flush_walk,
};

static struct panfrost_mmu *
addr_to_mmu(struct panfrost_device *pfdev, int as)
{
	struct panfrost_mmu *mmu, *found = NULL;

	spin_lock(&pfdev->as_lock);
	list_for_each_entry(mmu, &pfdev->as_lru_list, list) {
		if (as == mmu->as) {
			found = panfrost_mmu_ctx_get(mmu);
			break;
		}
	}
	spin_unlock(&pfdev->as_lock);

	return found;
}

struct panfrost_vma {
	struct interval_tree_node it;
	struct panfrost_gem_object *bo;
	u64 bo_offset;
	int prot;
	bool is_sparse;
	bool is_heap;
};

static int mmu_map_sg_range(struct panfrost_device *pfdev,
			    struct panfrost_mmu *mmu, u64 iova, int prot,
			    struct sg_table *sgt, u64 bo_offset, u64 size)
{
	struct io_pgtable_ops *ops = mmu->pgtbl_ops;
	struct scatterlist *sgl;
	unsigned int count;
	u64 start_iova = iova;
	u64 skip = bo_offset;
	u64 rem = size;
	size_t total_mapped = 0;
	int ret;

	for_each_sgtable_dma_sg(sgt, sgl, count) {
		unsigned long paddr = sg_dma_address(sgl);
		size_t len = sg_dma_len(sgl);
		size_t seg_len;

		if (skip >= len) {
			skip -= len;
			continue;
		}

		paddr += skip;
		len -= skip;
		skip = 0;
		seg_len = min_t(u64, len, rem);

		while (seg_len) {
			/* Always use 4 KiB PTEs in VM_BIND mode so arbitrary
			 * 4 KiB/64 KiB partial unmaps or overwrites never hit
			 * io-pgtable-arm's disallow-partial-large-IOPTE check.
			 */
			size_t blk_rem = -iova % SZ_2M;
			size_t chunk = min_not_zero(blk_rem, seg_len);
			size_t pgcount = chunk / PAGE_SIZE;
			size_t mapped = 0;

			ret = ops->map_pages(ops, iova, paddr, PAGE_SIZE, pgcount,
					     prot, GFP_KERNEL, &mapped);
			if (ret)
				goto err_unmap_pages;

			mapped = max_t(size_t, mapped, PAGE_SIZE);
			total_mapped += mapped;
			iova += mapped;
			paddr += mapped;
			seg_len -= mapped;
			rem -= mapped;
		}

		if (!rem)
			break;
	}

	if (WARN_ON(rem)) {
		ret = -EINVAL;
		goto err_unmap_pages;
	}

	return 0;

err_unmap_pages:
	if (total_mapped)
		mmu_unmap_range(mmu, start_iova, total_mapped);
	return ret;
}

static int mmu_ensure_sparse_zero_page(struct panfrost_mmu *mmu)
{
	struct panfrost_device *pfdev = mmu->pfdev;
	struct page *page;
	dma_addr_t dma;

	if (mmu->sparse_zero_page)
		return 0;

	page = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!page)
		return -ENOMEM;

	dma = dma_map_page(pfdev->base.dev, page, 0, PAGE_SIZE,
			   DMA_BIDIRECTIONAL);
	if (dma_mapping_error(pfdev->base.dev, dma)) {
		__free_page(page);
		return -ENOMEM;
	}

	mmu->sparse_zero_page = page;
	mmu->sparse_zero_dma = dma;
	return 0;
}

static int mmu_map_sparse_range(struct panfrost_mmu *mmu, u64 iova, int prot,
				u64 size)
{
	struct io_pgtable_ops *ops = mmu->pgtbl_ops;
	u64 off = 0;
	u32 iter = 0;
	int ret;

	ret = mmu_ensure_sparse_zero_page(mmu);
	if (ret)
		return ret;

	while (off < size) {
		size_t mapped = 0;

		ret = ops->map_pages(ops, iova + off, mmu->sparse_zero_dma,
				     PAGE_SIZE, 1, prot, GFP_KERNEL, &mapped);
		if (ret) {
			if (off)
				mmu_unmap_range(mmu, iova, off);
			return ret;
		}

		off += PAGE_SIZE;
		if ((++iter & 1023) == 0)
			cond_resched();
	}

	return 0;
}

static void mmu_unmap_vma_range(struct panfrost_mmu *mmu,
				const struct panfrost_vma *vma,
				u64 start, u64 end)
{
	struct io_pgtable_ops *ops = mmu->pgtbl_ops;
	size_t len = end - start;

	if (!len)
		return;

	if (!vma->is_heap) {
		mmu_unmap_range(mmu, start, len);
		return;
	}

	u64 iova = start;
	size_t unmapped_len = 0;
	while (unmapped_len < len) {
		size_t pgcount, unmapped_page;
		size_t pgsize = get_pgsize(iova, len - unmapped_len, &pgcount);

		pgcount = 1;
		if (ops->iova_to_phys(ops, iova)) {
			unmapped_page = ops->unmap_pages(ops, iova, pgsize, 1, NULL);
			WARN_ON(unmapped_page != pgsize);
		}
		iova += pgsize;
		unmapped_len += pgsize;
	}
}

static int mmu_vm_unmap_locked(struct panfrost_mmu *mmu, u64 va, u64 size,
			       bool flush_tlb)
{
	struct interval_tree_node *it;
	struct panfrost_vma *spare;
	u64 start = va;
	u64 end = va + size;
	u64 last = end - 1;
	bool unmapped_any = false;

	spare = kzalloc_obj(*spare);
	if (!spare)
		return -ENOMEM;

	while ((it = interval_tree_iter_first(&mmu->vma_tree, start, last)) != NULL) {
		struct panfrost_vma *vma = container_of(it, struct panfrost_vma, it);
		u64 vma_start = vma->it.start;
		u64 vma_end = vma->it.last + 1;
		u64 cut_start = max(start, vma_start);
		u64 cut_end = min(end, vma_end);

		interval_tree_remove(&vma->it, &mmu->vma_tree);
		mmu_unmap_vma_range(mmu, vma, cut_start, cut_end);
		unmapped_any = true;

		if (vma_start < cut_start && cut_end < vma_end) {
			/* Split into left [vma_start, cut_start) and right [cut_end, vma_end) */
			struct panfrost_vma *right = spare;
			spare = NULL;

			vma->it.last = cut_start - 1;
			interval_tree_insert(&vma->it, &mmu->vma_tree);

			right->it.start = cut_end;
			right->it.last = vma_end - 1;
			right->bo = vma->bo;
			if (right->bo)
				drm_gem_object_get(&right->bo->base.base);
			right->bo_offset = vma->is_sparse
				? 0 : vma->bo_offset + (cut_end - vma_start);
			right->prot = vma->prot;
			right->is_sparse = vma->is_sparse;
			right->is_heap = vma->is_heap;
			interval_tree_insert(&right->it, &mmu->vma_tree);
		} else if (vma_start < cut_start) {
			/* Keep left portion [vma_start, cut_start) */
			vma->it.last = cut_start - 1;
			interval_tree_insert(&vma->it, &mmu->vma_tree);
		} else if (cut_end < vma_end) {
			/* Keep right portion [cut_end, vma_end) */
			vma->it.start = cut_end;
			if (!vma->is_sparse)
				vma->bo_offset += cut_end - vma_start;
			interval_tree_insert(&vma->it, &mmu->vma_tree);
		} else {
			/* Entire VMA removed */
			if (vma->bo)
				drm_gem_object_put(&vma->bo->base.base);
			kfree(vma);
		}
	}

	kfree(spare);

	if (flush_tlb && unmapped_any)
		panfrost_mmu_flush_range(mmu->pfdev, mmu, va, size);

	return 0;
}

static int mmu_vm_map_locked(struct panfrost_mmu *mmu, u64 va, u64 size,
			     struct panfrost_gem_object *bo, u64 bo_offset,
			     int prot, bool is_sparse)
{
	struct panfrost_device *pfdev = mmu->pfdev;
	struct panfrost_vma *vma;
	struct sg_table *sgt = NULL;
	int ret;

	if (!is_sparse && !bo->is_heap) {
		sgt = drm_gem_shmem_get_pages_sgt(&bo->base);
		if (IS_ERR(sgt))
			return PTR_ERR(sgt);
	}

	vma = kzalloc_obj(*vma);
	if (!vma)
		return -ENOMEM;

	ret = mmu_vm_unmap_locked(mmu, va, size, false);
	if (ret) {
		kfree(vma);
		return ret;
	}

	if (is_sparse) {
		ret = mmu_map_sparse_range(mmu, va, prot, size);
	} else if (!bo->is_heap) {
		ret = mmu_map_sg_range(pfdev, mmu, va, prot, sgt, bo_offset, size);
	}

	if (ret) {
		kfree(vma);
		panfrost_mmu_flush_range(pfdev, mmu, va, size);
		return ret;
	}

	vma->it.start = va;
	vma->it.last = va + size - 1;
	vma->bo = bo;
	if (bo)
		drm_gem_object_get(&bo->base.base);
	vma->bo_offset = is_sparse ? 0 : bo_offset;
	vma->prot = prot;
	vma->is_sparse = is_sparse;
	vma->is_heap = bo ? bo->is_heap : false;
	interval_tree_insert(&vma->it, &mmu->vma_tree);

	panfrost_mmu_flush_range(pfdev, mmu, va, size);
	return 0;
}

#define NUM_FAULT_PAGES (SZ_2M / PAGE_SIZE)

static int panfrost_mmu_map_fault_bo(struct panfrost_device *pfdev,
				     struct panfrost_mmu *mmu,
				     struct panfrost_gem_object *bo,
				     int as, u64 addr, pgoff_t page_offset)
{
	struct address_space *mapping;
	struct drm_gem_object *obj = &bo->base.base;
	pgoff_t nr_pages = obj->size >> PAGE_SHIFT;
	struct sg_table *sgt;
	struct page **pages;
	int ret = 0;

	if (page_offset + NUM_FAULT_PAGES > nr_pages)
		return -EINVAL;

	dma_resv_lock(obj->resv, NULL);

	if (!bo->base.pages) {
		bo->sgts = kvmalloc_objs(struct sg_table,
					 obj->size / SZ_2M,
					 GFP_KERNEL | __GFP_ZERO);
		if (!bo->sgts) {
			ret = -ENOMEM;
			goto err_unlock;
		}

		pages = kvmalloc_objs(struct page *, nr_pages,
				      GFP_KERNEL | __GFP_ZERO);
		if (!pages) {
			kvfree(bo->sgts);
			bo->sgts = NULL;
			ret = -ENOMEM;
			goto err_unlock;
		}
		bo->base.pages = pages;
		refcount_set(&bo->base.pages_use_count, 1);
	} else {
		pages = bo->base.pages;
	}

	sgt = &bo->sgts[page_offset / (SZ_2M / PAGE_SIZE)];
	if (sgt->sgl)
		goto out;

	mapping = obj->filp->f_mapping;
	mapping_set_unevictable(mapping);

	for (pgoff_t pg = page_offset; pg < page_offset + NUM_FAULT_PAGES;) {
		bool already_owned = false;
		struct folio *folio;

		folio = shmem_read_folio(mapping, pg);
		if (IS_ERR(folio)) {
			ret = PTR_ERR(folio);
			goto err_unlock;
		}

		pg &= ~(folio_nr_pages(folio) - 1);
		for (u32 i = 0; i < folio_nr_pages(folio) && pg < nr_pages; i++) {
			if (pages[pg])
				already_owned = true;

			pages[pg++] = folio_page(folio, i);
		}

		if (drm_WARN_ON(&pfdev->base, already_owned))
			folio_put(folio);
	}

	ret = sg_alloc_table_from_pages(sgt, pages + page_offset,
					NUM_FAULT_PAGES, 0, SZ_2M, GFP_KERNEL);
	if (ret)
		goto err_unlock;

	ret = dma_map_sgtable(pfdev->base.dev, sgt, DMA_BIDIRECTIONAL, 0);
	if (ret)
		goto err_map;

	ret = mmu_map_sg(pfdev, mmu, addr,
			 IOMMU_WRITE | IOMMU_READ | IOMMU_CACHE | IOMMU_NOEXEC, sgt);
	if (ret)
		goto err_mmu_map_sg;

	bo->heap_rss_size += SZ_2M;
	dev_dbg(pfdev->base.dev, "mapped vm_bind heap page fault @ AS%d %llx", as, addr);

out:
	dma_resv_unlock(obj->resv);
	return 0;

err_mmu_map_sg:
	dma_unmap_sgtable(pfdev->base.dev, sgt, DMA_BIDIRECTIONAL, 0);
err_map:
	sg_free_table(sgt);
err_unlock:
	dma_resv_unlock(obj->resv);
	return ret;
}

static struct panfrost_gem_mapping *
addr_to_mapping(struct panfrost_device *pfdev, int as, u64 addr)
{
	struct panfrost_gem_mapping *mapping = NULL;
	struct drm_mm_node *node;
	u64 offset = addr >> PAGE_SHIFT;
	struct panfrost_mmu *mmu;

	spin_lock(&pfdev->as_lock);
	list_for_each_entry(mmu, &pfdev->as_lru_list, list) {
		if (as == mmu->as)
			goto found_mmu;
	}
	goto out;

found_mmu:

	spin_lock(&mmu->mm_lock);

	drm_mm_for_each_node(node, &mmu->mm) {
		if (offset >= node->start &&
		    offset < (node->start + node->size)) {
			mapping = drm_mm_node_to_panfrost_mapping(node);

			kref_get(&mapping->refcount);
			break;
		}
	}

	spin_unlock(&mmu->mm_lock);
out:
	spin_unlock(&pfdev->as_lock);
	return mapping;
}

static int panfrost_mmu_map_fault_addr(struct panfrost_device *pfdev, int as,
				       u64 addr)
{
	int ret;
	struct panfrost_mmu *mmu;
	struct panfrost_gem_mapping *bomapping;
	struct panfrost_gem_object *bo;
	struct address_space *mapping;
	struct drm_gem_object *obj;
	pgoff_t page_offset, nr_pages;
	struct sg_table *sgt;
	struct page **pages;

	mmu = addr_to_mmu(pfdev, as);
	if (mmu && mmu->vm_bind_mode) {
		struct interval_tree_node *it;
		struct panfrost_vma *vma;
		u64 aligned_addr = addr & ~((u64)SZ_2M - 1);

		mutex_lock(&mmu->vm_lock);
		it = interval_tree_iter_first(&mmu->vma_tree, addr, addr);
		if (!it) {
			ret = -ENOENT;
		} else {
			vma = container_of(it, struct panfrost_vma, it);
			if (!vma->is_heap || !vma->bo ||
			    aligned_addr < vma->it.start ||
			    aligned_addr + SZ_2M > vma->it.last + 1) {
				ret = -EINVAL;
			} else {
				page_offset = (aligned_addr - vma->it.start +
					       vma->bo_offset) >> PAGE_SHIFT;
				ret = panfrost_mmu_map_fault_bo(pfdev, mmu, vma->bo,
								as, aligned_addr,
								page_offset);
			}
		}
		mutex_unlock(&mmu->vm_lock);
		panfrost_mmu_ctx_put(mmu);
		return ret;
	}
	if (mmu)
		panfrost_mmu_ctx_put(mmu);

	bomapping = addr_to_mapping(pfdev, as, addr);
	if (!bomapping)
		return -ENOENT;

	bo = bomapping->obj;
	if (!bo->is_heap) {
		dev_WARN(pfdev->base.dev, "matching BO is not heap type (GPU VA = %llx)",
			 bomapping->mmnode.start << PAGE_SHIFT);
		ret = -EINVAL;
		goto err_bo;
	}
	WARN_ON(bomapping->mmu->as != as);

	/* Assume 2MB alignment and size multiple */
	addr &= ~((u64)SZ_2M - 1);
	page_offset = addr >> PAGE_SHIFT;
	page_offset -= bomapping->mmnode.start;
	nr_pages = bo->base.base.size >> PAGE_SHIFT;

	obj = &bo->base.base;

	dma_resv_lock(obj->resv, NULL);

	if (!bo->base.pages) {
		bo->sgts = kvmalloc_objs(struct sg_table,
					 bo->base.base.size / SZ_2M,
					 GFP_KERNEL | __GFP_ZERO);
		if (!bo->sgts) {
			ret = -ENOMEM;
			goto err_unlock;
		}

		pages = kvmalloc_objs(struct page *, nr_pages,
				      GFP_KERNEL | __GFP_ZERO);
		if (!pages) {
			kvfree(bo->sgts);
			bo->sgts = NULL;
			ret = -ENOMEM;
			goto err_unlock;
		}
		bo->base.pages = pages;
		refcount_set(&bo->base.pages_use_count, 1);
	} else {
		pages = bo->base.pages;
	}

	sgt = &bo->sgts[page_offset / (SZ_2M / PAGE_SIZE)];
	if (sgt->sgl) {
		/* Pages are already mapped, bail out. */
		goto out;
	}

	mapping = bo->base.base.filp->f_mapping;
	mapping_set_unevictable(mapping);

	for (pgoff_t pg = page_offset; pg < page_offset + NUM_FAULT_PAGES;) {
		bool already_owned = false;
		struct folio *folio;

		folio = shmem_read_folio(mapping, pg);
		if (IS_ERR(folio)) {
			ret = PTR_ERR(folio);
			goto err_unlock;
		}

		pg &= ~(folio_nr_pages(folio) - 1);
		for (u32 i = 0; i < folio_nr_pages(folio) && pg < nr_pages; i++) {
			if (pages[pg])
				already_owned = true;

			pages[pg++] = folio_page(folio, i);
		}

		/* We always fill the page array at a folio granularity so
		 * there's no valid reason for a folio range to be partially
		 * populated.
		 */
		if (drm_WARN_ON(&pfdev->base, already_owned))
			folio_put(folio);
	}

	ret = sg_alloc_table_from_pages(sgt, pages + page_offset,
					NUM_FAULT_PAGES, 0, SZ_2M, GFP_KERNEL);
	if (ret)
		goto err_unlock;

	ret = dma_map_sgtable(pfdev->base.dev, sgt, DMA_BIDIRECTIONAL, 0);
	if (ret)
		goto err_map;

	ret = mmu_map_sg(pfdev, bomapping->mmu, addr,
			 IOMMU_WRITE | IOMMU_READ | IOMMU_CACHE | IOMMU_NOEXEC, sgt);
	if (ret)
		goto err_mmu_map_sg;

	bomapping->active = true;
	bo->heap_rss_size += SZ_2M;

	dev_dbg(pfdev->base.dev, "mapped page fault @ AS%d %llx", as, addr);

out:
	dma_resv_unlock(obj->resv);

	panfrost_gem_mapping_put(bomapping);

	return 0;

err_mmu_map_sg:
	dma_unmap_sgtable(pfdev->base.dev, sgt, DMA_BIDIRECTIONAL, 0);
err_map:
	sg_free_table(sgt);
err_unlock:
	dma_resv_unlock(obj->resv);
err_bo:
	panfrost_gem_mapping_put(bomapping);
	return ret;
}

static void panfrost_mmu_teardown_vm_bind(struct panfrost_mmu *mmu)
{
	struct interval_tree_node *it;

	if (!mmu->vm_bind_mode)
		return;

	mutex_lock(&mmu->vm_lock);
	while ((it = interval_tree_iter_first(&mmu->vma_tree, 0, U64_MAX)) != NULL) {
		struct panfrost_vma *vma = container_of(it, struct panfrost_vma, it);

		interval_tree_remove(&vma->it, &mmu->vma_tree);
		mmu_unmap_vma_range(mmu, vma, vma->it.start, vma->it.last + 1);
		if (vma->bo)
			drm_gem_object_put(&vma->bo->base.base);
		kfree(vma);
	}
	mutex_unlock(&mmu->vm_lock);
}

static const char *panfrost_vm_bind_fence_get_driver_name(struct dma_fence *fence)
{
	return "panfrost";
}

static const char *panfrost_vm_bind_fence_get_timeline_name(struct dma_fence *fence)
{
	return "panfrost-vm-bind";
}

static const struct dma_fence_ops panfrost_vm_bind_fence_ops = {
	.get_driver_name = panfrost_vm_bind_fence_get_driver_name,
	.get_timeline_name = panfrost_vm_bind_fence_get_timeline_name,
};

struct panfrost_vm_bind_op_exec {
	u32 type;
	int prot;
	u64 va;
	u64 size;
	u64 bo_offset;
	struct panfrost_gem_object *bo;

	struct dma_fence **wait_fences;
	u32 wait_count;

	struct dma_fence **signal_fences;
	struct drm_syncobj **signal_syncobjs;
	struct dma_fence_chain **signal_chains;
	u64 *signal_points;
	u32 signal_count;
};

struct panfrost_vm_bind_work {
	struct work_struct work;
	struct panfrost_mmu *mmu;
	struct panfrost_vm_bind_op_exec *ops;
	u32 op_count;
};

static void panfrost_vm_bind_op_exec_free(struct panfrost_vm_bind_op_exec *op,
					  bool signal_error)
{
	u32 i;

	if (op->bo)
		drm_gem_object_put(&op->bo->base.base);

	for (i = 0; i < op->wait_count; i++)
		dma_fence_put(op->wait_fences[i]);
	kvfree(op->wait_fences);

	for (i = 0; i < op->signal_count; i++) {
		if (op->signal_fences && op->signal_fences[i]) {
			if (signal_error && !dma_fence_is_signaled(op->signal_fences[i])) {
				dma_fence_set_error(op->signal_fences[i], -ECANCELED);
				dma_fence_signal(op->signal_fences[i]);
			}
			dma_fence_put(op->signal_fences[i]);
		}
		if (op->signal_syncobjs && op->signal_syncobjs[i])
			drm_syncobj_put(op->signal_syncobjs[i]);
		if (op->signal_chains && op->signal_chains[i])
			dma_fence_chain_free(op->signal_chains[i]);
	}
	kvfree(op->signal_fences);
	kvfree(op->signal_syncobjs);
	kvfree(op->signal_chains);
	kvfree(op->signal_points);
}

static int panfrost_vm_bind_run_ops(struct panfrost_mmu *mmu,
				    struct panfrost_vm_bind_op_exec *ops,
				    u32 op_count)
{
	int first_err = 0;
	u32 i, j;

	for (i = 0; i < op_count; i++) {
		struct panfrost_vm_bind_op_exec *op = &ops[i];
		int ret = 0;

		for (j = 0; j < op->wait_count; j++) {
			if (op->wait_fences[j])
				dma_fence_wait(op->wait_fences[j], false);
		}

		if (op->type != DRM_PANFROST_VM_BIND_OP_TYPE_SYNC_ONLY) {
			mutex_lock(&mmu->vm_lock);
			switch (op->type) {
			case DRM_PANFROST_VM_BIND_OP_TYPE_MAP:
				ret = mmu_vm_map_locked(mmu, op->va, op->size,
							op->bo, op->bo_offset,
							op->prot, false);
				break;
			case DRM_PANFROST_VM_BIND_OP_TYPE_MAP_SPARSE:
				ret = mmu_vm_map_locked(mmu, op->va, op->size,
							NULL, 0, op->prot, true);
				break;
			case DRM_PANFROST_VM_BIND_OP_TYPE_UNMAP:
				ret = mmu_vm_unmap_locked(mmu, op->va, op->size, true);
				break;
			default:
				ret = -EINVAL;
				break;
			}
			mutex_unlock(&mmu->vm_lock);
		}

		if (ret && !first_err)
			first_err = ret;

		for (j = 0; j < op->signal_count; j++) {
			if (ret)
				dma_fence_set_error(op->signal_fences[j], ret);
			dma_fence_signal(op->signal_fences[j]);
		}
	}

	return first_err;
}

static void panfrost_vm_bind_worker(struct work_struct *work)
{
	struct panfrost_vm_bind_work *bw =
		container_of(work, struct panfrost_vm_bind_work, work);
	u32 i;

	panfrost_vm_bind_run_ops(bw->mmu, bw->ops, bw->op_count);

	for (i = 0; i < bw->op_count; i++)
		panfrost_vm_bind_op_exec_free(&bw->ops[i], false);
	kvfree(bw->ops);
	panfrost_mmu_ctx_put(bw->mmu);
	kfree(bw);
}

int panfrost_mmu_enable_vm_bind(struct panfrost_mmu *mmu, u64 *user_va_range)
{
	u64 hw_va_limit;
	u64 req_limit = *user_va_range;
	int ret = 0;

	if (mmu->pgtbl_cfg.ias >= 64)
		return -EINVAL;

	hw_va_limit = BIT_ULL(mmu->pgtbl_cfg.ias);

	mutex_lock(&mmu->vm_lock);
	if (mmu->vm_bind_mode) {
		ret = -EBUSY;
		goto out_unlock;
	}

	spin_lock(&mmu->mm_lock);
	if (!drm_mm_clean(&mmu->mm))
		ret = -EBUSY;
	spin_unlock(&mmu->mm_lock);
	if (ret)
		goto out_unlock;

	if (!req_limit || req_limit > hw_va_limit)
		req_limit = hw_va_limit;
	else if (req_limit < SZ_64M || !IS_ALIGNED(req_limit, PAGE_SIZE)) {
		ret = -EINVAL;
		goto out_unlock;
	}

	mmu->bind_wq = alloc_ordered_workqueue("panfrost-vm-bind", 0);
	if (!mmu->bind_wq) {
		ret = -ENOMEM;
		goto out_unlock;
	}

	mmu->user_va_limit = req_limit;
	mmu->vm_bind_mode = true;
	*user_va_range = req_limit;

out_unlock:
	mutex_unlock(&mmu->vm_lock);
	return ret;
}

void panfrost_mmu_vm_flush_work(struct panfrost_mmu *mmu)
{
	if (mmu->bind_wq)
		flush_workqueue(mmu->bind_wq);
}

#define PANFROST_VM_BIND_MAX_OPS	65536
#define PANFROST_VM_BIND_MAX_SYNCS	1024
#define PANFROST_VM_BIND_MAP_FLAGS \
	(DRM_PANFROST_VM_BIND_OP_MAP_READONLY | \
	 DRM_PANFROST_VM_BIND_OP_MAP_NOEXEC | \
	 DRM_PANFROST_VM_BIND_OP_MAP_UNCACHED)

int panfrost_mmu_vm_bind(struct drm_file *file, struct panfrost_mmu *mmu,
			 struct drm_panfrost_vm_bind *args)
{
	struct drm_panfrost_vm_bind_op *uops = NULL;
	struct panfrost_vm_bind_op_exec *kops = NULL;
	struct panfrost_vm_bind_work *bw = NULL;
	bool async;
	u32 i, j;
	int ret = 0;

	if (!mmu->vm_bind_mode)
		return -EINVAL;

	if (args->flags & ~DRM_PANFROST_VM_BIND_ASYNC)
		return -EINVAL;

	if (!args->op_count)
		return 0;

	if (args->op_count > PANFROST_VM_BIND_MAX_OPS)
		return -EINVAL;

	async = !!(args->flags & DRM_PANFROST_VM_BIND_ASYNC);

	uops = kvmalloc_objs(*uops, args->op_count);
	if (!uops)
		return -ENOMEM;

	if (copy_from_user(uops, u64_to_user_ptr(args->ops),
			   args->op_count * sizeof(*uops))) {
		ret = -EFAULT;
		goto err_free_uops;
	}

	kops = kvmalloc_objs(*kops, args->op_count, GFP_KERNEL | __GFP_ZERO);
	if (!kops) {
		ret = -ENOMEM;
		goto err_free_uops;
	}

	if (async) {
		bw = kzalloc_obj(*bw);
		if (!bw) {
			ret = -ENOMEM;
			goto err_free_kops;
		}
	}

	for (i = 0; i < args->op_count; i++) {
		const struct drm_panfrost_vm_bind_op *uop = &uops[i];
		struct panfrost_vm_bind_op_exec *kop = &kops[i];
		u32 op_type = uop->flags & DRM_PANFROST_VM_BIND_OP_TYPE_MASK;
		u32 op_flags = uop->flags & ~DRM_PANFROST_VM_BIND_OP_TYPE_MASK;

		if (uop->pad) {
			ret = -EINVAL;
			goto err_cleanup_kops;
		}

		kop->type = op_type;
		kop->va = uop->va;
		kop->size = uop->size;
		kop->bo_offset = uop->bo_offset;

		switch (op_type) {
		case DRM_PANFROST_VM_BIND_OP_TYPE_MAP: {
			struct drm_gem_object *gem;
			int prot = IOMMU_READ;

			if (op_flags & ~PANFROST_VM_BIND_MAP_FLAGS) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}
			if (!uop->size ||
			    !IS_ALIGNED(uop->va | uop->size | uop->bo_offset, PAGE_SIZE) ||
			    uop->va < PAGE_SIZE ||
			    uop->va + uop->size < uop->va ||
			    uop->va + uop->size > mmu->user_va_limit) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}

			gem = drm_gem_object_lookup(file, uop->bo_handle);
			if (!gem) {
				ret = -ENOENT;
				goto err_cleanup_kops;
			}
			kop->bo = to_panfrost_bo(gem);

			if (uop->size > gem->size ||
			    uop->bo_offset > gem->size - uop->size) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}

			if (!(op_flags & DRM_PANFROST_VM_BIND_OP_MAP_READONLY))
				prot |= IOMMU_WRITE;
			if (!(op_flags & DRM_PANFROST_VM_BIND_OP_MAP_UNCACHED))
				prot |= IOMMU_CACHE;
			if ((op_flags & DRM_PANFROST_VM_BIND_OP_MAP_NOEXEC) ||
			    kop->bo->noexec)
				prot |= IOMMU_NOEXEC;
			kop->prot = prot;
			break;
		}
		case DRM_PANFROST_VM_BIND_OP_TYPE_MAP_SPARSE:
			if (op_flags & ~PANFROST_VM_BIND_MAP_FLAGS) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}
			if (uop->bo_handle || uop->bo_offset || !uop->size ||
			    !IS_ALIGNED(uop->va | uop->size, PAGE_SIZE) ||
			    uop->va < PAGE_SIZE ||
			    uop->va + uop->size < uop->va ||
			    uop->va + uop->size > mmu->user_va_limit) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}
			kop->prot = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE | IOMMU_NOEXEC;
			break;

		case DRM_PANFROST_VM_BIND_OP_TYPE_UNMAP:
			if (op_flags || uop->bo_handle || uop->bo_offset || !uop->size ||
			    !IS_ALIGNED(uop->va | uop->size, PAGE_SIZE) ||
			    uop->va < PAGE_SIZE ||
			    uop->va + uop->size < uop->va ||
			    uop->va + uop->size > mmu->user_va_limit) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}
			break;

		case DRM_PANFROST_VM_BIND_OP_TYPE_SYNC_ONLY:
			if (op_flags || uop->bo_handle || uop->bo_offset ||
			    uop->va || uop->size) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}
			break;

		default:
			ret = -EINVAL;
			goto err_cleanup_kops;
		}

		if (uop->sync_count) {
			struct drm_panfrost_sync_op *usyncs;
			u32 nwaits = 0, nsignals = 0, wi = 0, si = 0;

			if (uop->sync_count > PANFROST_VM_BIND_MAX_SYNCS) {
				ret = -EINVAL;
				goto err_cleanup_kops;
			}

			usyncs = kvmalloc_objs(*usyncs, uop->sync_count);
			if (!usyncs) {
				ret = -ENOMEM;
				goto err_cleanup_kops;
			}

			if (copy_from_user(usyncs, u64_to_user_ptr(uop->syncs),
					   uop->sync_count * sizeof(*usyncs))) {
				kvfree(usyncs);
				ret = -EFAULT;
				goto err_cleanup_kops;
			}

			for (j = 0; j < uop->sync_count; j++) {
				u32 htype = usyncs[j].flags &
					    DRM_PANFROST_SYNC_OP_HANDLE_TYPE_MASK;
				u32 rest = usyncs[j].flags &
					   ~(DRM_PANFROST_SYNC_OP_HANDLE_TYPE_MASK |
					     DRM_PANFROST_SYNC_OP_SIGNAL);

				if (rest ||
				    (htype != DRM_PANFROST_SYNC_OP_HANDLE_TYPE_SYNCOBJ &&
				     htype != DRM_PANFROST_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ)) {
					kvfree(usyncs);
					ret = -EINVAL;
					goto err_cleanup_kops;
				}
				if (usyncs[j].flags & DRM_PANFROST_SYNC_OP_SIGNAL)
					nsignals++;
				else
					nwaits++;
			}

			if (nwaits) {
				kop->wait_fences = kvmalloc_objs(struct dma_fence *,
								 nwaits, GFP_KERNEL | __GFP_ZERO);
				if (!kop->wait_fences) {
					kvfree(usyncs);
					ret = -ENOMEM;
					goto err_cleanup_kops;
				}
				kop->wait_count = nwaits;
			}

			if (nsignals) {
				kop->signal_fences = kvmalloc_objs(struct dma_fence *,
								   nsignals, GFP_KERNEL | __GFP_ZERO);
				kop->signal_syncobjs = kvmalloc_objs(struct drm_syncobj *,
								     nsignals, GFP_KERNEL | __GFP_ZERO);
				kop->signal_chains = kvmalloc_objs(struct dma_fence_chain *,
								   nsignals, GFP_KERNEL | __GFP_ZERO);
				kop->signal_points = kvmalloc_objs(u64, nsignals,
								   GFP_KERNEL | __GFP_ZERO);
				if (!kop->signal_fences || !kop->signal_syncobjs ||
				    !kop->signal_chains || !kop->signal_points) {
					kvfree(usyncs);
					ret = -ENOMEM;
					goto err_cleanup_kops;
				}
				kop->signal_count = nsignals;
			}

			for (j = 0; j < uop->sync_count; j++) {
				u32 htype = usyncs[j].flags &
					    DRM_PANFROST_SYNC_OP_HANDLE_TYPE_MASK;
				bool is_timeline =
					htype == DRM_PANFROST_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ;

				if (usyncs[j].flags & DRM_PANFROST_SYNC_OP_SIGNAL) {
					struct drm_syncobj *so;
					struct dma_fence *f;

					so = drm_syncobj_find(file, usyncs[j].handle);
					if (!so) {
						kvfree(usyncs);
						ret = -ENOENT;
						goto err_cleanup_kops;
					}
					kop->signal_syncobjs[si] = so;
					kop->signal_points[si] =
						is_timeline ? usyncs[j].timeline_value : 0;

					f = kzalloc_obj(*f);
					if (!f) {
						kvfree(usyncs);
						ret = -ENOMEM;
						goto err_cleanup_kops;
					}
					dma_fence_init(f, &panfrost_vm_bind_fence_ops,
						       &mmu->bind_fence_lock,
						       mmu->bind_fence_context,
						       atomic64_inc_return(&mmu->bind_fence_seqno));
					kop->signal_fences[si] = f;

					if (is_timeline && usyncs[j].timeline_value) {
						kop->signal_chains[si] = dma_fence_chain_alloc();
						if (!kop->signal_chains[si]) {
							kvfree(usyncs);
							ret = -ENOMEM;
							goto err_cleanup_kops;
						}
					}
					si++;
				} else {
					struct dma_fence *f = NULL;

					ret = drm_syncobj_find_fence(
						file, usyncs[j].handle,
						is_timeline ? usyncs[j].timeline_value : 0,
						0, &f);
					if (ret) {
						kvfree(usyncs);
						goto err_cleanup_kops;
					}
					kop->wait_fences[wi++] = f;
				}
			}

			kvfree(usyncs);
		}
	}

	/* Point of no return: install signal fences into all output syncobjs before returning
	 * so subsequent submissions can immediately wait on them. */
	for (i = 0; i < args->op_count; i++) {
		struct panfrost_vm_bind_op_exec *kop = &kops[i];

		for (j = 0; j < kop->signal_count; j++) {
			if (kop->signal_chains[j]) {
				drm_syncobj_add_point(kop->signal_syncobjs[j],
						      kop->signal_chains[j],
						      kop->signal_fences[j],
						      kop->signal_points[j]);
				kop->signal_chains[j] = NULL;
			} else {
				drm_syncobj_replace_fence(kop->signal_syncobjs[j],
							  kop->signal_fences[j]);
			}
			drm_syncobj_put(kop->signal_syncobjs[j]);
			kop->signal_syncobjs[j] = NULL;
		}
	}

	kvfree(uops);

	if (async) {
		INIT_WORK(&bw->work, panfrost_vm_bind_worker);
		bw->mmu = panfrost_mmu_ctx_get(mmu);
		bw->ops = kops;
		bw->op_count = args->op_count;
		queue_work(mmu->bind_wq, &bw->work);
		return 0;
	}

	/* Synchronous bind: flush any pending async binds first to preserve strict order. */
	panfrost_mmu_vm_flush_work(mmu);
	ret = panfrost_vm_bind_run_ops(mmu, kops, args->op_count);

	for (i = 0; i < args->op_count; i++)
		panfrost_vm_bind_op_exec_free(&kops[i], false);
	kvfree(kops);
	return ret;

err_cleanup_kops:
	for (i = 0; i < args->op_count; i++)
		panfrost_vm_bind_op_exec_free(&kops[i], false);
	kfree(bw);
err_free_kops:
	kvfree(kops);
err_free_uops:
	kvfree(uops);
	return ret;
}

static void panfrost_mmu_release_ctx(struct kref *kref)
{
	struct panfrost_mmu *mmu = container_of(kref, struct panfrost_mmu,
						refcount);
	struct panfrost_device *pfdev = mmu->pfdev;

	if (mmu->bind_wq) {
		destroy_workqueue(mmu->bind_wq);
		mmu->bind_wq = NULL;
	}

	spin_lock(&pfdev->as_lock);
	if (mmu->as >= 0) {
		pm_runtime_get_noresume(pfdev->base.dev);
		if (pm_runtime_active(pfdev->base.dev))
			panfrost_mmu_disable(pfdev, mmu->as);
		pm_runtime_put_autosuspend(pfdev->base.dev);

		clear_bit(mmu->as, &pfdev->as_alloc_mask);
		list_del(&mmu->list);
	}
	spin_unlock(&pfdev->as_lock);

	panfrost_mmu_teardown_vm_bind(mmu);

	if (mmu->sparse_zero_page) {
		dma_unmap_page(pfdev->base.dev, mmu->sparse_zero_dma, PAGE_SIZE,
			       DMA_BIDIRECTIONAL);
		__free_page(mmu->sparse_zero_page);
		mmu->sparse_zero_page = NULL;
	}

	free_io_pgtable_ops(mmu->pgtbl_ops);
	drm_mm_takedown(&mmu->mm);
	mutex_destroy(&mmu->vm_lock);
	kfree(mmu);
}

void panfrost_mmu_ctx_put(struct panfrost_mmu *mmu)
{
	kref_put(&mmu->refcount, panfrost_mmu_release_ctx);
}

struct panfrost_mmu *panfrost_mmu_ctx_get(struct panfrost_mmu *mmu)
{
	kref_get(&mmu->refcount);

	return mmu;
}

#define PFN_4G		(SZ_4G >> PAGE_SHIFT)
#define PFN_4G_MASK	(PFN_4G - 1)
#define PFN_16M		(SZ_16M >> PAGE_SHIFT)

static void panfrost_drm_mm_color_adjust(const struct drm_mm_node *node,
					 unsigned long color,
					 u64 *start, u64 *end)
{
	/* Executable buffers can't start or end on a 4GB boundary */
	if (!(color & PANFROST_BO_NOEXEC)) {
		u64 next_seg;

		if ((*start & PFN_4G_MASK) == 0)
			(*start)++;

		if ((*end & PFN_4G_MASK) == 0)
			(*end)--;

		next_seg = ALIGN(*start, PFN_4G);
		if (next_seg - *start <= PFN_16M)
			*start = next_seg + 1;

		*end = min(*end, ALIGN(*start, PFN_4G) - 1);
	}
}

struct panfrost_mmu *panfrost_mmu_ctx_create(struct panfrost_device *pfdev)
{
	u32 va_bits = GPU_MMU_FEATURES_VA_BITS(pfdev->features.mmu_features);
	u32 pa_bits = GPU_MMU_FEATURES_PA_BITS(pfdev->features.mmu_features);
	struct panfrost_mmu *mmu;
	enum io_pgtable_fmt fmt;
	int ret;

	if (pfdev->comp->gpu_quirks & BIT(GPU_QUIRK_FORCE_AARCH64_PGTABLE)) {
		if (!panfrost_has_hw_feature(pfdev, HW_FEATURE_AARCH64_MMU)) {
			dev_err_once(pfdev->base.dev,
				     "AARCH64_4K page table not supported\n");
			return ERR_PTR(-EINVAL);
		}
		fmt = ARM_64_LPAE_S1;
	} else {
		fmt = ARM_MALI_LPAE;
	}

	mmu = kzalloc_obj(*mmu);
	if (!mmu)
		return ERR_PTR(-ENOMEM);

	mmu->pfdev = pfdev;
	spin_lock_init(&mmu->mm_lock);
	mutex_init(&mmu->vm_lock);
	mmu->vma_tree = RB_ROOT_CACHED;
	spin_lock_init(&mmu->bind_fence_lock);
	mmu->bind_fence_context = dma_fence_context_alloc(1);
	atomic64_set(&mmu->bind_fence_seqno, 0);

	/* 4G enough for now. can be 48-bit */
	drm_mm_init(&mmu->mm, SZ_32M >> PAGE_SHIFT, (SZ_4G - SZ_32M) >> PAGE_SHIFT);
	mmu->mm.color_adjust = panfrost_drm_mm_color_adjust;

	INIT_LIST_HEAD(&mmu->list);
	mmu->as = -1;

	mmu->pgtbl_cfg = (struct io_pgtable_cfg) {
		.pgsize_bitmap	= SZ_4K | SZ_2M,
		.ias		= va_bits,
		.oas		= pa_bits,
		.coherent_walk	= pfdev->coherent,
		.tlb		= &mmu_tlb_ops,
		.iommu_dev	= pfdev->base.dev,
	};

	mmu->pgtbl_ops = alloc_io_pgtable_ops(fmt, &mmu->pgtbl_cfg, mmu);
	if (!mmu->pgtbl_ops) {
		ret = -EINVAL;
		goto err_free_mmu;
	}

	ret = panfrost_mmu_cfg_init(mmu, fmt);
	if (ret)
		goto err_free_io_pgtable;

	kref_init(&mmu->refcount);

	return mmu;

err_free_io_pgtable:
	free_io_pgtable_ops(mmu->pgtbl_ops);

err_free_mmu:
	kfree(mmu);
	return ERR_PTR(ret);
}

static const char *access_type_name(struct panfrost_device *pfdev,
		u32 fault_status)
{
	switch (fault_status & AS_FAULTSTATUS_ACCESS_TYPE_MASK) {
	case AS_FAULTSTATUS_ACCESS_TYPE_ATOMIC:
		if (panfrost_has_hw_feature(pfdev, HW_FEATURE_AARCH64_MMU))
			return "ATOMIC";
		else
			return "UNKNOWN";
	case AS_FAULTSTATUS_ACCESS_TYPE_READ:
		return "READ";
	case AS_FAULTSTATUS_ACCESS_TYPE_WRITE:
		return "WRITE";
	case AS_FAULTSTATUS_ACCESS_TYPE_EX:
		return "EXECUTE";
	default:
		WARN_ON(1);
		return NULL;
	}
}

static irqreturn_t panfrost_mmu_irq_handler(int irq, void *data)
{
	struct panfrost_device *pfdev = data;

	if (test_bit(PANFROST_COMP_BIT_MMU, pfdev->is_suspended))
		return IRQ_NONE;

	if (!mmu_read(pfdev, MMU_INT_STAT))
		return IRQ_NONE;

	mmu_write(pfdev, MMU_INT_MASK, 0);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t panfrost_mmu_irq_handler_thread(int irq, void *data)
{
	struct panfrost_device *pfdev = data;
	u32 status = mmu_read(pfdev, MMU_INT_RAWSTAT);
	int ret;

	while (status) {
		u32 as = ffs(status | (status >> 16)) - 1;
		u32 mask = BIT(as) | BIT(as + 16);
		u64 addr;
		u32 fault_status;
		u32 exception_type;
		u32 access_type;
		u32 source_id;

		fault_status = mmu_read(pfdev, AS_FAULTSTATUS(as));
		addr = mmu_read(pfdev, AS_FAULTADDRESS_LO(as));
		addr |= (u64)mmu_read(pfdev, AS_FAULTADDRESS_HI(as)) << 32;

		/* decode the fault status */
		exception_type = fault_status & 0xFF;
		access_type = (fault_status >> 8) & 0x3;
		source_id = (fault_status >> 16);

		mmu_write(pfdev, MMU_INT_CLEAR, mask);

		/* Page fault only */
		ret = -1;
		if ((status & mask) == BIT(as) && (exception_type & 0xF8) == 0xC0)
			ret = panfrost_mmu_map_fault_addr(pfdev, as, addr);

		if (ret) {
			/* terminal fault, print info about the fault */
			dev_err(pfdev->base.dev,
				"Unhandled Page fault in AS%d at VA 0x%016llX\n"
				"Reason: %s\n"
				"raw fault status: 0x%X\n"
				"decoded fault status: %s\n"
				"exception type 0x%X: %s\n"
				"access type 0x%X: %s\n"
				"source id 0x%X\n",
				as, addr,
				"TODO",
				fault_status,
				(fault_status & (1 << 10) ? "DECODER FAULT" : "SLAVE FAULT"),
				exception_type, panfrost_exception_name(exception_type),
				access_type, access_type_name(pfdev, fault_status),
				source_id);

			spin_lock(&pfdev->as_lock);
			/* Ignore MMU interrupts on this AS until it's been
			 * re-enabled.
			 */
			pfdev->as_faulty_mask |= mask;

			/* Disable the MMU to kill jobs on this AS. */
			panfrost_mmu_disable(pfdev, as);
			spin_unlock(&pfdev->as_lock);
		}

		status &= ~mask;

		/* If we received new MMU interrupts, process them before returning. */
		if (!status)
			status = mmu_read(pfdev, MMU_INT_RAWSTAT) & ~pfdev->as_faulty_mask;
	}

	/* Enable interrupts only if we're not about to get suspended */
	if (!test_bit(PANFROST_COMP_BIT_MMU, pfdev->is_suspended)) {
		spin_lock(&pfdev->as_lock);
		mmu_write(pfdev, MMU_INT_MASK, ~pfdev->as_faulty_mask);
		spin_unlock(&pfdev->as_lock);
	}

	return IRQ_HANDLED;
};

int panfrost_mmu_init(struct panfrost_device *pfdev)
{
	int err;

	INIT_LIST_HEAD(&pfdev->as_lru_list);
	spin_lock_init(&pfdev->as_lock);

	pfdev->mmu_irq = platform_get_irq_byname(to_platform_device(pfdev->base.dev), "mmu");
	if (pfdev->mmu_irq < 0)
		return pfdev->mmu_irq;

	err = devm_request_threaded_irq(pfdev->base.dev, pfdev->mmu_irq,
					panfrost_mmu_irq_handler,
					panfrost_mmu_irq_handler_thread,
					IRQF_SHARED, KBUILD_MODNAME "-mmu",
					pfdev);

	if (err) {
		dev_err(pfdev->base.dev, "failed to request mmu irq");
		return err;
	}

	panfrost_mmu_enable_interrupts(pfdev);

	return 0;
}

void panfrost_mmu_fini(struct panfrost_device *pfdev)
{
	mmu_write(pfdev, MMU_INT_MASK, 0);
}

void panfrost_mmu_suspend_irq(struct panfrost_device *pfdev)
{
	set_bit(PANFROST_COMP_BIT_MMU, pfdev->is_suspended);

	mmu_write(pfdev, MMU_INT_MASK, 0);
	synchronize_irq(pfdev->mmu_irq);
}
