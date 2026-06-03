// SPDX-License-Identifier: GPL-2.0
/* sunxi_rproc - Allwinner T113 second-core remoteproc (CPU1 -> NuttX) */
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqdomain.h>
#include <linux/memremap.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>

#include <asm/barrier.h>
#include <asm/cacheflush.h>
#include <asm/outercache.h>

#include "remoteproc_internal.h"

/* CPUCFG (verified from NuttX t113_cpucfg.h) */
#define T113_CPUXCFG_BASE   0x09010000
#define C0_RST_CTRL         0x0000
#define C0_CTRL_REG0        0x0010
#define C0_CPU_STATUS       0x0080
#define T113_CPUSCFG_BASE   0x07000400
#define CPU_SOFT_ENT(n)     (0x01c4 + (n) * 4)   /* offset within CPUSCFG */

/* GIC-400 distributor (arm,gic-400 @ 0x03021000, from sun8i-t113s.dtsi).
 * SGI doorbell convention shared with the NuttX slave:
 *   CPU0 -> CPU1 : SGI15  (we raise via GICD_SGIR)
 *   CPU1 -> CPU0 : SGI14  (we receive as a per-CPU IRQ)
 * Linux arm32 only claims SGI0-7 for IPIs (set_smp_ipi_range, irq-gic.c), so
 * SGI14/15 are free.
 */
#define T113_GICD_BASE      0x03021000
#define GICD_SGIR           0xf00
#define DOORBELL_TX_SGI     15           /* CPU0 -> CPU1 */
#define DOORBELL_RX_SGI     14           /* CPU1 -> CPU0 */
#define CPU1_GIC_TARGET     (1u << 1)    /* GICD_SGIR TargetList bit for CPU1 */

/* Shared vring/buffer window inside the carveout, matching the NuttX slave's
 * static resource_table (t113_cpu1_rptun.c).  These MUST agree on both sides.
 */
#define SHMEM_VRING0_DA     0x47E00000
#define SHMEM_VRING1_DA     0x47E02000
#define SHMEM_BUFPOOL_DA    0x47E04000
#define SHMEM_VRING_LEN     0x2000       /* page-aligned vring_size(256,128) */
#define SHMEM_BUFPOOL_LEN   0xfc000
#define SHMEM_IMAGE_DA      0x46B00000   /* core1 image (separate cacheable region) */

struct sunxi_rproc {
	struct rproc *rproc;
	void __iomem *cpuxcfg;   /* 0x09010000 */
	void __iomem *cpuscfg;   /* 0x07000400 */
	void __iomem *gicd;      /* 0x03021000, for SGI doorbell */
	int cpu;                 /* 1 */
	phys_addr_t fw_pa;       /* firmware-image region physical base */
	size_t fw_len;           /* firmware-image region size */
	void *fw_va;             /* firmware-image cacheable (WB) va, for flush */
	int rx_virq;             /* inbound SGI14 per-CPU virq */
};

/* Per-CPU cookie for request_percpu_irq on the inbound doorbell SGI. */
static DEFINE_PER_CPU(struct sunxi_rproc *, sunxi_rproc_sgi_dev);

/*
 * Map the firmware-image region as cacheable write-back. The ELF loader
 * memcpy's the firmware through this normal (cacheable) mapping, so the data
 * lands in CPU0's D-cache and is flushed to the point of coherency in .start
 * before the cache-cold CPU1 fetches it from DRAM. A write-combine
 * (ioremap_wc) mapping cannot be reliably drained on this SoC.
 *
 * The region is a no-map reserved range, so it is not in the kernel linear
 * map and region_intersects() does not see it as System RAM; memremap(WB)
 * therefore builds a fresh Normal-WB mapping rather than a direct-map pointer.
 */
static int sunxi_rproc_fw_alloc(struct rproc *rproc,
				struct rproc_mem_entry *mem)
{
	struct sunxi_rproc *p = rproc->priv;
	void *va;

	va = memremap(mem->dma, mem->len, MEMREMAP_WB);
	if (!va) {
		dev_err(&rproc->dev, "unable to map fw region %pad+0x%zx\n",
			&mem->dma, mem->len);
		return -ENOMEM;
	}

	mem->va = va;
	p->fw_va = va;   /* base to flush to PoC after the ELF load */
	return 0;
}

/*
 * Map a shared vring/buffer region.  These are hammered by both cores, neither
 * of which enables ACTLR.SMP/SCU, so cache-to-DRAM visibility is not
 * guaranteed across the link.  The NuttX slave maps the same window
 * Normal-Non-Cacheable; the bench cache-coherency gate decides whether Linux
 * must match (switch the flag below from WB) -- see the Phase-2 plan.  WB is
 * the starting point because it matches the proven fw-load path; Device/WC is
 * not an option (ARMv7 aborts on the unaligned accesses OpenAMP does on rpmsg
 * payloads).
 */
static int sunxi_rproc_shmem_alloc(struct rproc *rproc,
				   struct rproc_mem_entry *mem)
{
	void *va = memremap(mem->dma, mem->len, MEMREMAP_WB);

	if (!va) {
		dev_err(&rproc->dev, "unable to map shmem %pad+0x%zx\n",
			&mem->dma, mem->len);
		return -ENOMEM;
	}

	mem->va = va;
	return 0;
}

static int sunxi_rproc_mem_release(struct rproc *rproc,
				   struct rproc_mem_entry *mem)
{
	memunmap(mem->va);
	return 0;
}

static int sunxi_rproc_add_named(struct rproc *rproc, phys_addr_t pa,
				 size_t len,
				 int (*alloc)(struct rproc *,
					      struct rproc_mem_entry *),
				 const char *name)
{
	struct device *dev = rproc->dev.parent;
	struct rproc_mem_entry *mem;

	mem = rproc_mem_entry_init(dev, NULL, (dma_addr_t)pa, len, pa,
				   alloc, sunxi_rproc_mem_release, "%s", name);
	if (!mem)
		return -ENOMEM;

	rproc_add_carveout(rproc, mem);
	return 0;
}

/*
 * Register carveouts at the fixed addresses the NuttX slave's resource_table
 * declares, all mapped da == pa (the slave links its image at the physical
 * base, and the vrings/buffer have pinned device-addresses):
 *
 *   vdev0vring0  0x47000000  RX vring   (named so rproc_alloc_vring finds it
 *   vdev0vring1  0x47002000  TX vring    by name and validates the fixed da
 *   vdev0buffer  0x47004000  rpmsg pool  instead of dma_alloc_coherent)
 *   carveout     0x47100000  fw image   (WB, flushed to PoC in .start)
 *
 * Pre-registering the two vring carveouts is what keeps Linux from allocating
 * its vrings outside the carveout where the slave cannot see them.
 */
static int sunxi_rproc_prepare(struct rproc *rproc)
{
	struct sunxi_rproc *p = rproc->priv;
	struct device *dev = rproc->dev.parent;
	struct device_node *np = dev->of_node;
	struct resource res;
	phys_addr_t fw_pa;
	size_t fw_len;
	int ret;

	ret = of_reserved_mem_region_to_resource(np, 0, &res);
	if (ret) {
		dev_err(dev, "failed to get reserved memory region: %d\n", ret);
		return ret;
	}

	/* The vring/buffer carveout (reserved region 0) and the firmware-image
	 * region (reserved region 1) are now separate.  Fetch the image region
	 * from the second reserved-memory entry.
	 */
	{
		struct resource img;

		ret = of_reserved_mem_region_to_resource(np, 1, &img);
		if (ret) {
			dev_err(dev, "failed to get image reserved region: %d\n", ret);
			return ret;
		}
		fw_pa = img.start;
		fw_len = resource_size(&img);
	}
	p->fw_pa = fw_pa;
	p->fw_len = fw_len;

	ret = sunxi_rproc_add_named(rproc, SHMEM_VRING0_DA, SHMEM_VRING_LEN,
				    sunxi_rproc_shmem_alloc, "vdev0vring0");
	if (ret)
		return ret;
	ret = sunxi_rproc_add_named(rproc, SHMEM_VRING1_DA, SHMEM_VRING_LEN,
				    sunxi_rproc_shmem_alloc, "vdev0vring1");
	if (ret)
		return ret;
	ret = sunxi_rproc_add_named(rproc, SHMEM_BUFPOOL_DA, SHMEM_BUFPOOL_LEN,
				    sunxi_rproc_shmem_alloc, "vdev0buffer");
	if (ret)
		return ret;
	ret = sunxi_rproc_add_named(rproc, fw_pa, fw_len,
				    sunxi_rproc_fw_alloc, "carveout");
	if (ret)
		return ret;

	dev_info(dev, "carveout %pa+0x%zx (vrings+pool); fw image %pa+0x%zx\n",
		 &res.start, (size_t)resource_size(&res), &p->fw_pa, p->fw_len);
	return 0;
}

static int sunxi_rproc_start(struct rproc *rproc)
{
	struct sunxi_rproc *p = rproc->priv;
	int cpu = p->cpu;
	u32 entry = (u32)rproc->bootaddr;   /* firmware entry phys addr */
	u32 v;

	/*
	 * The ELF loader copied the firmware through the carveout's cacheable
	 * (MEMREMAP_WB / Normal write-back) mapping, so it currently lives in
	 * CPU0's L1 D-cache and the L2C-310. CPU1 comes out of reset with
	 * caches cold and fetches straight from physical DRAM, so push the
	 * loaded firmware all the way to the point of coherency before
	 * releasing it -- L1 first, then the outer L2, then a barrier. This is
	 * the same clean-to-PoC sequence the sunxi MCPM mc_smp.c code uses to
	 * hand data to a cache-cold secondary core.
	 */
	if (p->fw_va) {
		__cpuc_flush_dcache_area(p->fw_va, p->fw_len);   /* L1 -> PoU/PoC */
		outer_clean_range(p->fw_pa, p->fw_pa + p->fw_len); /* L2 -> PoC */
		dsb(sy);
	}

	/* 1. soft-entry: CPU1 out of reset fetches from this address */
	writel(entry, p->cpuscfg + CPU_SOFT_ENT(cpu));
	udelay(100);
	dsb(sy);

	/* 2. assert core reset */
	v = readl(p->cpuxcfg + C0_RST_CTRL);
	v &= ~(1 << cpu);
	writel(v, p->cpuxcfg + C0_RST_CTRL);
	udelay(100);

	/* 3. L1RSTDISABLE hold low */
	v = readl(p->cpuxcfg + C0_CTRL_REG0);
	v &= ~(1 << cpu);
	writel(v, p->cpuxcfg + C0_CTRL_REG0);
	udelay(200);

	/* 4. deassert core reset -> CPU1 runs from entry */
	v = readl(p->cpuxcfg + C0_RST_CTRL);
	v |= (1 << cpu);
	writel(v, p->cpuxcfg + C0_RST_CTRL);
	udelay(100);
	dsb(sy);

	dev_info(&rproc->dev, "CPU%d released to 0x%08x\n", cpu, entry);
	return 0;
}

static int sunxi_rproc_stop(struct rproc *rproc)
{
	struct sunxi_rproc *p = rproc->priv;
	u32 v = readl(p->cpuxcfg + C0_RST_CTRL);

	writel(v & ~(1 << p->cpu), p->cpuxcfg + C0_RST_CTRL);  /* assert reset */
	return 0;
}

static int sunxi_rproc_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	int ret = rproc_elf_load_rsc_table(rproc, fw);

	if (ret)
		dev_warn(&rproc->dev, "no resource table in firmware\n");
	return 0;
}

/* Doorbell out: raise SGI15 at CPU1 by writing the GIC distributor SGIR.
 * SGI carries no payload, so the slave scans both vqs on any kick; vqid is
 * unused here.
 */
static void sunxi_rproc_kick(struct rproc *rproc, int vqid)
{
	struct sunxi_rproc *p = rproc->priv;
	u32 sgir = (CPU1_GIC_TARGET << 16) | DOORBELL_TX_SGI;

	dsb(sy);
	writel(sgir, p->gicd + GICD_SGIR);
}

/* Doorbell in: CPU1 raised SGI14.  The SGI carries no payload, so poke both
 * vqs.  notifyid here is Linux's idr index (rproc_alloc_vring allocates from
 * 0), so the first vdev's two vrings are notifyid 0 and 1 -- NOT the slave's
 * internal resource-table notifyids (1 and 2).
 */
static irqreturn_t sunxi_rproc_sgi_isr(int irq, void *data)
{
	struct sunxi_rproc *p = *(struct sunxi_rproc **)data;

	if (p) {
		rproc_vq_interrupt(p->rproc, 0);
		rproc_vq_interrupt(p->rproc, 1);
	}

	return IRQ_HANDLED;
}

static const struct rproc_ops sunxi_rproc_ops = {
	.prepare        = sunxi_rproc_prepare,
	.start          = sunxi_rproc_start,
	.stop           = sunxi_rproc_stop,
	.kick           = sunxi_rproc_kick,
	.load           = rproc_elf_load_segments,
	.parse_fw       = sunxi_rproc_parse_fw,
	.find_loaded_rsc_table = rproc_elf_find_loaded_rsc_table,
	.sanity_check   = rproc_elf_sanity_check,
	.get_boot_addr  = rproc_elf_get_boot_addr,
};

/* The inbound SGI is delivered to CPU0 (the master), so the per-CPU cookie
 * and the per-CPU enable/disable must be done ON CPU0, not on whatever CPU
 * probe/remove happens to run on.  These run via smp_call_function_single(0).
 */
struct sunxi_doorbell_arg {
	struct sunxi_rproc *p;
	int virq;
};

static void sunxi_rproc_enable_on_cpu0(void *info)
{
	struct sunxi_doorbell_arg *a = info;

	*this_cpu_ptr(&sunxi_rproc_sgi_dev) = a->p;
	enable_percpu_irq(a->virq, IRQ_TYPE_NONE);
}

static void sunxi_rproc_disable_on_cpu0(void *info)
{
	struct sunxi_doorbell_arg *a = info;

	disable_percpu_irq(a->virq);
	*this_cpu_ptr(&sunxi_rproc_sgi_dev) = NULL;
}

/* Map and request the inbound doorbell SGI (SGI14) as a per-CPU IRQ on the
 * GIC OF irqdomain.  Linux arm32 only claims SGI0-7 for IPIs, so SGI14 is free
 * but not in the irqdomain by default; create the mapping explicitly.  If this
 * fails on the bench (e.g. secure firmware reserved SGI14), the fallback is a
 * polling kthread -- see the Phase-2 plan.
 */
static int sunxi_rproc_request_doorbell(struct sunxi_rproc *p,
					struct device *dev)
{
	struct device_node *gic;
	struct irq_fwspec fwspec;
	struct sunxi_doorbell_arg arg;
	int virq, ret;

	gic = of_find_compatible_node(NULL, NULL, "arm,gic-400");
	if (!gic) {
		dev_err(dev, "GIC node not found for inbound doorbell\n");
		return -ENODEV;
	}

	fwspec.fwnode = of_fwnode_handle(gic);
	fwspec.param_count = 1;
	fwspec.param[0] = DOORBELL_RX_SGI;       /* SGI hwirq, < 16 */
	virq = irq_create_fwspec_mapping(&fwspec);
	of_node_put(gic);
	if (!virq) {
		dev_err(dev, "failed to map inbound doorbell SGI%d\n",
			DOORBELL_RX_SGI);
		return -EINVAL;
	}

	ret = request_percpu_irq(virq, sunxi_rproc_sgi_isr, "rproc-doorbell",
				 &sunxi_rproc_sgi_dev);
	if (ret) {
		dev_err(dev, "request_percpu_irq(SGI%d) failed: %d\n",
			DOORBELL_RX_SGI, ret);
		irq_dispose_mapping(virq);
		return ret;
	}

	/* Pin the cookie + enable to CPU0, where the SGI is delivered. */
	arg.p = p;
	arg.virq = virq;
	smp_call_function_single(0, sunxi_rproc_enable_on_cpu0, &arg, true);

	p->rx_virq = virq;
	return 0;
}

static void sunxi_rproc_free_doorbell(struct sunxi_rproc *p)
{
	struct sunxi_doorbell_arg arg = { .p = p, .virq = p->rx_virq };

	smp_call_function_single(0, sunxi_rproc_disable_on_cpu0, &arg, true);
	free_percpu_irq(p->rx_virq, &sunxi_rproc_sgi_dev);
	irq_dispose_mapping(p->rx_virq);
}

static int sunxi_rproc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rproc *rproc;
	struct sunxi_rproc *p;
	int ret;

	rproc = devm_rproc_alloc(dev, "t113-cpu1", &sunxi_rproc_ops,
				 NULL, sizeof(*p));
	if (!rproc)
		return -ENOMEM;

	p = rproc->priv;
	p->rproc = rproc;
	p->cpu = 1;
	rproc->auto_boot = false;

	p->cpuxcfg = devm_ioremap(dev, T113_CPUXCFG_BASE, 0x100);
	p->cpuscfg = devm_ioremap(dev, T113_CPUSCFG_BASE, 0x200);
	p->gicd    = devm_ioremap(dev, T113_GICD_BASE, 0x1000);
	if (!p->cpuxcfg || !p->cpuscfg || !p->gicd)
		return -ENOMEM;

	ret = sunxi_rproc_request_doorbell(p, dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, rproc);

	ret = rproc_add(rproc);
	if (ret)
		goto err_irq;

	dev_info(dev, "sunxi_rproc probed, CPU%d\n", p->cpu);
	return 0;

err_irq:
	sunxi_rproc_free_doorbell(p);
	return ret;
}

static void sunxi_rproc_remove(struct platform_device *pdev)
{
	struct rproc *rproc = platform_get_drvdata(pdev);
	struct sunxi_rproc *p = rproc->priv;

	rproc_del(rproc);
	sunxi_rproc_free_doorbell(p);
}

static const struct of_device_id sunxi_rproc_match[] = {
	{ .compatible = "allwinner,sun8i-t113-rproc" },
	{}
};
MODULE_DEVICE_TABLE(of, sunxi_rproc_match);

static struct platform_driver sunxi_rproc_driver = {
	.probe  = sunxi_rproc_probe,
	.remove = sunxi_rproc_remove,
	.driver = {
		.name = "sunxi-rproc",
		.of_match_table = sunxi_rproc_match,
	},
};
module_platform_driver(sunxi_rproc_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Allwinner T113 remoteproc driver");
