// SPDX-License-Identifier: GPL-2.0

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/remoteproc.h>
#include <linux/reset.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/pm_runtime.h>
#include <linux/platform_device.h>

#include <linux/cleanup.h>
#include <linux/mutex.h>

#include "remoteproc_internal.h"

#define CM33_SRAM_START	(0x00000000)
#define CM33_SRAM_END		(0x3FFFFFFF)
#define CM33_DDR_START		(0x80000000)
#define CM33_DDR_END		(0x9FFFFFFF)
#define CA55_SRAM_START	(0x00000000)
#define CA55_DDR_START		(0x40000000)
#define CA55_DDR_CM33_START	(0x40010000)
#define CA55_DDR_CM33_END	(0x43EFFFFF)
#define CM33_TO_CA55_MASK	(0x0FFFFFFF)
#define CPG_CLKON_1_CLK2_ON_MASK	(0x00040000)

#define CPG_CLKON_1		(0x604)
#define CPG_LP_CM33_CTL1	(0xC1C)
#define CPG_CM33_CTL		(0xC0C)
#define CPG_RST_1		(0x904)
#define CPG_RSTMON_0		(0xA00)
#define CPG_CLKMON_0		(0x800)
#define SYS_MCPU_CFG2		(0x80C)
#define SYS_MCPU_CFG3		(0x810)

#define RSC_TBL_SIZE		(0x1000)

/* ---- CR8 (Cortex-R8) support ------------------------------------------ */
#define CPG_BUS_10_MSTOP	(0xD24)
#define CPG_CLKON_0		(0x600)
#define CPG_RST_2		(0x908)
#define CPG_RSTMON_1		(0xA04)
#define CPG_LP_CR8_CTL3		(0xC44)
#define CPG_LP_CR8_CTL4		(0xC48)
#define CPG_CR8_CONFIG1		(0xC14)
#define CR8_CORE0_ITCM_AXI_START	(0x12040000)
#define CR8_CORE1_ITCM_AXI_START	(0x12080000)
#define CR8_CORE_TCM_MAP_SIZE	(0x00040000)
#define RESET_CTRL_READY	BIT(4)
#define RESET_RELEASEREQ	BIT(3)

#define CM33_CORE_NUMBER	0x0
#define CR8_CORE0_NUMBER	0x1
#define CR8_CORE1_NUMBER	0x2

struct rz_rproc_pdata {
	struct reset_control *cm33reset2;
	struct reset_control *cm33reset0;
	struct reset_control *cm33reset1;
	struct regmap *cpg_regmap;
	struct regmap *sysc_regmap;
	u32 bootaddr[2];
	u32 core;
};

/* CR8 reset/clock are cluster-level: only the last core tears them down. */
static DEFINE_MUTEX(cr8_cluster_lock);
static unsigned int cr8_cluster_refcnt;

static int rz_rproc_mem_alloc(struct rproc *rproc,
				 struct rproc_mem_entry *mem)
{
	struct device *dev = rproc->dev.parent;
	void __iomem *va;
	dev_dbg(dev, "map memory: %pa+%zx\n", &mem->dma, mem->len);
	va = devm_ioremap_wc(dev, mem->dma, mem->len);

	if (!va) {
		dev_err(dev, "unable to map memory region: %pa+%zx\n",
			&mem->dma, mem->len);
		return -ENOMEM;
	}

	/* Update memory entry va */
	mem->va = va;

	return 0;
}

static int rz_rproc_mem_release(struct rproc *rproc,
				   struct rproc_mem_entry *mem)
{
	struct device *dev = rproc->dev.parent;

	dev_dbg(dev, "unmap memory: %pa\n", &mem->dma);
	devm_iounmap(dev, mem->va);

	return 0;
}

/*
 * Bring up the CR8 cluster (clock + reset) with both cores held in halt.
 * Called from prepare(), i.e. BEFORE the framework loads ELF segments:
 * the TCM/SRAM windows are only bus-accessible while the domain is clocked,
 * so loading with clocks gated wedges the AXI interconnect. This mirrors the
 * U-Boot invocation order documented in R01QS0077 4.4.2.
 */
static int rzv2h_cr8_cluster_up(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	u32 val;

	guard(mutex)(&cr8_cluster_lock);

	/* Cluster already brought up by the other core */
	if (cr8_cluster_refcnt++)
		return 0;

	regmap_write(pdata->cpg_regmap, CPG_BUS_10_MSTOP, 0x04000000);

	regmap_write(pdata->cpg_regmap, CPG_CLKON_0, 0xE000E000);
	regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00030003);
	do {
		regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &val);
	} while ((val & 0x0003E000) == 0);

	regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x1FFF0000);
	do {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);
	} while ((val & 0xFFF00000) != 0xFFF00000);
	do {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_1, &val);
	} while ((val & 0x1) != 0x1);

	regmap_write(pdata->cpg_regmap, CPG_LP_CR8_CTL3, 0x003F0000);

	/* nCPUHALT = 00b: hold both CR8 CPUs at cluster bring-up */
	regmap_write(pdata->cpg_regmap, CPG_CR8_CONFIG1, 0x00000000);

	regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x10001000);
	do {
		regmap_read(pdata->cpg_regmap, CPG_LP_CR8_CTL4, &val);
	} while (!(val & RESET_CTRL_READY));

	regmap_write(pdata->cpg_regmap, CPG_LP_CR8_CTL4, 0x00000020);
	do {
		regmap_read(pdata->cpg_regmap, CPG_LP_CR8_CTL4, &val);
	} while (!(val & RESET_RELEASEREQ));

	regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x1FFF1FFF);
	regmap_write(pdata->cpg_regmap, CPG_LP_CR8_CTL4, 0x00000000);

	return 0;
}

static void rzv2h_cr8_cluster_down(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;

	guard(mutex)(&cr8_cluster_lock);

	if (WARN_ON(cr8_cluster_refcnt == 0))
		return;
	if (--cr8_cluster_refcnt)
		return;

	regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x1FFF0000);
	regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00030000);
	regmap_write(pdata->cpg_regmap, CPG_CLKON_0, 0xE0000000);
}

/* Firmware is in memory by now: release this core's nCPUHALT. */
static int rzv2h_cr8_start(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	u32 val;

	regmap_read(pdata->cpg_regmap, CPG_CR8_CONFIG1, &val);
	if (pdata->core == CR8_CORE0_NUMBER)
		val |= BIT(0);
	else
		val |= BIT(1);
	regmap_write(pdata->cpg_regmap, CPG_CR8_CONFIG1, val);

	return 0;
}

/*
 * Per-core control is limited to nCPUHALT: the CR8 has no per-core reset or
 * clock gating, so halt only this core and leave the shared cluster running
 * if the other core is up. Cluster teardown happens in unprepare().
 */
static int rzv2h_cr8_stop(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct rproc_mem_entry *carveout;

	regmap_update_bits(pdata->cpg_regmap, CPG_CR8_CONFIG1,
			   pdata->core == CR8_CORE0_NUMBER ? BIT(0) : BIT(1), 0);

	/* Clear this core's carveouts, but keep TCM regions intact */
	list_for_each_entry(carveout, &rproc->carveouts, node) {
		if (!carveout->va)
			continue;
		if (strstr(carveout->name, "tcm"))
			continue;
		memset(carveout->va, 0, carveout->len);
	}

	return 0;
}

static int rz_rproc_prepare(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct device *dev = rproc->dev.parent;
	struct platform_device *pdev = to_platform_device(dev);
	struct device_node *np = dev->of_node;
	struct of_phandle_iterator it;
	struct rproc_mem_entry *mem;
	struct reserved_mem *rmem;
	struct resource *res;
	int index = 0;
	int i;
	u32 da;

	/* Register resources */
	for (i = 0; i < pdev->num_resources; i++) {
		res = pdev->resource + i;

		/* No need to translate pa to da, RZ/G3S use same map */
		da = res->start;

		mem = rproc_mem_entry_init(dev, NULL,
					   res->start,
					   resource_size(res), da,
					   rz_rproc_mem_alloc,
					   rz_rproc_mem_release,
					   res->name);
		if (!mem)
			return -ENOMEM;

		rproc_add_carveout(rproc, mem);
	}

	/* Register associated reserved memory regions */
	of_phandle_iterator_init(&it, np, "memory-region", NULL, 0);
	while (of_phandle_iterator_next(&it) == 0) {
		rmem = of_reserved_mem_lookup(it.node);
		if (!rmem) {
			dev_err(dev, "unable to acquire memory-region\n");
			return -EINVAL;
		}

		if (rmem->base > U32_MAX)
			return -EINVAL;

		/* No need to translate pa to da, RZ/G3S use same map */
		da = rmem->base;

		/*  No need to map vdev buffer */
		if (strcmp(it.node->name, "vdev0buffer")) {
			mem = rproc_mem_entry_init(dev, NULL,
						   rmem->base,
						   rmem->size, da,
						   rz_rproc_mem_alloc,
						   rz_rproc_mem_release,
						   it.node->name);
		} else {
			mem = rproc_of_resm_mem_entry_init(dev, index,
							   rmem->size,
							   rmem->base,
							   it.node->name);
		}

		if (!mem)
			return -ENOMEM;

		rproc_add_carveout(rproc, mem);
		index++;
	}

	if (pdata->core != CM33_CORE_NUMBER)
		return rzv2h_cr8_cluster_up(rproc);

	return 0;
}

static int rz_rproc_unprepare(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;

	if (pdata->core != CM33_CORE_NUMBER)
		rzv2h_cr8_cluster_down(rproc);

	return 0;
}

static int rzv2h_cm33_start(struct rproc *rproc)
{
	struct device *dev = rproc->dev.parent;
	struct rz_rproc_pdata *pdata = rproc->priv;
	uint32_t cpg_clkmon_0_val;
	uint32_t cpg_rstmon_0_val;

	/* Check CM33 clock status*/
	regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &cpg_clkmon_0_val);
	if ((cpg_clkmon_0_val & CPG_CLKON_1_CLK2_ON_MASK) != 0) {
		dev_warn(dev, "CM33 remoteproc is NOT supported because CM33 clock is already ON\n");
		return 0;
	}

	/* Be sure that CM33 is now in the reset state */
	regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380000);

	do
	{
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &cpg_rstmon_0_val);
	} while ((cpg_rstmon_0_val & 0x000E0000) != 0x000E0000);

	/* Set CM33 secure and non-secure vector address */
	regmap_write(pdata->sysc_regmap, SYS_MCPU_CFG2, pdata->bootaddr[0]);
	regmap_write(pdata->sysc_regmap, SYS_MCPU_CFG3, pdata->bootaddr[1]);

	/* Set CM33 Clock to ON */
	regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00040004);

	do
	{
		regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &cpg_clkmon_0_val);
	} while ((cpg_clkmon_0_val & CPG_CLKON_1_CLK2_ON_MASK) == 0);

	/* Set QREQn signal to the CM33 debug domain and set CM33_LP_QCH12 to 1 */
	regmap_write(pdata->cpg_regmap, CPG_LP_CM33_CTL1, 0x00003100);

	/* Fetch disable when releasing the CM33 cold reset */
	regmap_write(pdata->cpg_regmap, CPG_CM33_CTL, 0x00000001);

	/* Releasing from the reset state */
	regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380008);

	do
	{
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &cpg_rstmon_0_val);
	} while ((cpg_rstmon_0_val & 0x000E0000) != 0x000C0000);

	regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380038);

	do
	{
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &cpg_rstmon_0_val);
	} while ((cpg_rstmon_0_val & 0x000E0000) != 0);

	/* Fetch enable when releasing the CM33 cold reset */
	regmap_write(pdata->cpg_regmap, CPG_CM33_CTL, 0x00000000);

	return 0;
}

static int rzv2h_cm33_stop(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct rproc_mem_entry *carveout;
	uint32_t cpg_rstmon_0_val;
	uint32_t cpg_clkmon_0_val;

	/* Set CM33 Clock to OFF */
	regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00040000);

	do
	{
		regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &cpg_clkmon_0_val);
	} while ((cpg_clkmon_0_val & CPG_CLKON_1_CLK2_ON_MASK) != 0);

	/* Clear registered carveouts */
	list_for_each_entry(carveout, &rproc->carveouts, node) {
		if (!carveout->va)
			continue;

		memset(carveout->va, 0, carveout->len);
	}

	/* CM33 is now accessing the reset state */
	regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380000);

	do
	{
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &cpg_rstmon_0_val);
	} while ((cpg_rstmon_0_val & 0x000E0000) != 0x000E0000);

	return 0;
}

static int rz_rproc_start(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;

	if (pdata->core != CM33_CORE_NUMBER)
		return rzv2h_cr8_start(rproc);

	return rzv2h_cm33_start(rproc);
}

static int rz_rproc_stop(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;

	if (pdata->core != CM33_CORE_NUMBER)
		return rzv2h_cr8_stop(rproc);

	return rzv2h_cm33_stop(rproc);
}

static int rz_rproc_attach(struct rproc *rproc)
{
	/* Do nothing */
	return 0;
}

static void rz_rproc_kick(struct rproc *rproc, int vqid)
{
	/* Not supported Linux RPMsg yet */
}

static int cm33_to_ca55(u64 *da)
{
	if ((CM33_SRAM_END >= *da) && (*da >= CM33_SRAM_START)) {
		*da = CA55_SRAM_START + (*da & CM33_TO_CA55_MASK);
		return 0;
	}
	else if ((CM33_DDR_END >= *da) && (*da >= CM33_DDR_START)) {
		*da = CA55_DDR_START + (*da & CM33_TO_CA55_MASK);
		return 0;
	}
	else
		return -EINVAL;
}

static void *rz_rproc_da_to_va(struct rproc *rproc, u64 da, size_t len, bool *is_iomem)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct device *dev = rproc->dev.parent;
	struct rproc_mem_entry *carveout;
	void *ptr = NULL;
	int ret;

	/*
	 * CR8 cores use a flat address map: the ELF paddr equals the physical
	 * (AXI) address, except for the low TCM window aliased at 0x0..0x3FFFF
	 * which must be remapped to this core's ITCM AXI base. Everything else
	 * is used as-is and must NOT go through the CM33 translation below.
	 */
	if (pdata->core != CM33_CORE_NUMBER) {
		if (da < CR8_CORE_TCM_MAP_SIZE)
			da += (pdata->core == CR8_CORE0_NUMBER) ?
			      CR8_CORE0_ITCM_AXI_START :
			      CR8_CORE1_ITCM_AXI_START;
		goto lookup;
	}

	/* rproc_da_to_va() is called in many places. @da value can either be
	 * the address of segments in .elf file which is in CM33 address space
	 * or the address of .resource_table's trace buffer which is in CA55
	 * address space. Trace buffer is expected to be in the dedicated memory
	 * region for CM33 in DDR. Here, we first check if @da is address of
	 * trace buffer or segments then have corresponding action.
	 */
	if ((CA55_DDR_CM33_END >= da) && (da >= CA55_DDR_CM33_START)) {
		/* @da is address of trace buffer. Do nothing. */
	} else {
		/* @da is address of segment. Translate @da to CA55 space. */
		ret = cm33_to_ca55(&da);
		if (ret) {
			dev_err(dev, "invalid address\n");
			return ptr;
		}
	}

lookup:
	list_for_each_entry(carveout, &rproc->carveouts, node) {
		int offset = da - carveout->da;

		/* Verify that carveout is allocated */
		if (!carveout->va)
			continue;

		/* try next carveout if da is too small */
		if (offset < 0)
			continue;

		/* try next carveout if da is too large */
		if (offset + len > carveout->len)
			continue;

		ptr = carveout->va + offset;

		break;
	}

	return ptr;
}

static int rz_rproc_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	int ret;

	ret = rproc_elf_load_rsc_table(rproc, fw);
	if (ret)
		dev_warn(&rproc->dev, "no resource table found for this firmware\n");

	return 0;
}

static const struct rproc_ops rz_rproc_ops = {
	.prepare		= rz_rproc_prepare,
	.unprepare		= rz_rproc_unprepare,
	.start			= rz_rproc_start,
	.stop			= rz_rproc_stop,
	.attach			= rz_rproc_attach,
	.kick			= rz_rproc_kick,
	.da_to_va		= rz_rproc_da_to_va,
	.parse_fw		= rz_rproc_parse_fw,
	.find_loaded_rsc_table	= rproc_elf_find_loaded_rsc_table,
	.load			= rproc_elf_load_segments,
	.sanity_check		= rproc_elf_sanity_check,
	.get_boot_addr		= rproc_elf_get_boot_addr,
};

static int rz_rproc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct rz_rproc_pdata *pdata;
	struct rproc *rproc;
	uint32_t val;
	int ret;
	int i;

	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	rproc = devm_rproc_alloc(dev, np->name, &rz_rproc_ops, NULL,
				 sizeof(*pdata));
	if (!rproc)
		return -ENOMEM;

	/* Get remgap of cpg and sysc */
	pdata->cpg_regmap = syscon_regmap_lookup_by_phandle(np, "renesas,rz-cpg");
	if (IS_ERR(pdata->cpg_regmap)) {
		ret = PTR_ERR(pdata->cpg_regmap);
		dev_err(dev, "failed to lookup cpg regmap\n");
		return ret;
	}

	pdata->sysc_regmap = syscon_regmap_lookup_by_phandle(np, "renesas,rz-sysc");
	if (IS_ERR(pdata->sysc_regmap)) {
		ret = PTR_ERR(pdata->sysc_regmap);
		dev_err(dev, "failed to lookup sysc regmap\n");
		return ret;
	}

	/* Obtain reference to reset controllers */
	of_property_read_u32(np, "renesas,rz-core", &pdata->core);

	/* CR8 has no per-core reset lines; only CM33 needs these. */
	if (pdata->core == CM33_CORE_NUMBER) {
	pdata->cm33reset2 = devm_reset_control_get_exclusive(dev, "cm33reset2");
	if (IS_ERR(pdata->cm33reset2)) {
		ret = PTR_ERR(pdata->cm33reset2);
		dev_err(dev, "failed to acquire cm33reset2\n");
		return ret;
	}

	pdata->cm33reset0 = devm_reset_control_get_exclusive(dev, "cm33reset0");
	if (IS_ERR(pdata->cm33reset0)) {
		ret = PTR_ERR(pdata->cm33reset0);
		dev_err(dev, "failed to acquire cm33reset0\n");
		return ret;
	}

	pdata->cm33reset1 = devm_reset_control_get_exclusive(dev, "cm33reset1");
	if (IS_ERR(pdata->cm33reset1)) {
		ret = PTR_ERR(pdata->cm33reset1);
		dev_err(dev, "failed to acquire cm33reset1\n");
		return ret;
	}
	}

	/*
	 * Secure and non-secure vector addresses. Only the CM33 needs these:
	 * the CR8 takes its entry point from the loaded ELF instead.
	 */
	if (pdata->core == CM33_CORE_NUMBER) {
		for (i = 0; i < 2; i++) {
			if (of_property_read_u32_index(np, "renesas,rz-bootaddrs", i,
							       &pdata->bootaddr[i])) {
				dev_err(dev, "invalid boot address\n");
				return -EINVAL;
			}
		}
	}

	rproc->priv = pdata;
	rproc->auto_boot = of_get_property(np, "renesas,rz-autoboot", NULL) ?
			   true : false;

	pm_runtime_enable(dev);

	/* Check remote processor state */
	regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);

	if (!(val & 0x000E0000)) {
		/* Remote processor is already powered on */
		struct resource_table *rsc_table = NULL;
		uint32_t rsc_pa ;
		void __iomem *rsc_va;

		rproc->state = RPROC_DETACHED;

		pm_runtime_get_sync(dev);

		/* Get loaded rsc table */
		if (of_property_read_u32_index(np, "renesas,rz-rsctbl", 0, &rsc_pa)) {
			dev_warn(dev, "detached processor's firmware has no resource table\n");
			goto rproc_prepare;
		}

		rsc_va = devm_ioremap_wc(dev, rsc_pa, RSC_TBL_SIZE);
		if (!rsc_va) {
			dev_err(dev, "unable to map memory region: %pa+%d\n",
				&rsc_pa, RSC_TBL_SIZE);
			goto rproc_prepare;
		}

		rsc_table = (struct resource_table *)rsc_va;
		if (rsc_table->ver !=1) {
			devm_iounmap(dev, rsc_va);
			dev_warn(dev, "detached processor's firmware has no resource table\n");
		} else {
			rproc->table_ptr = rsc_table;
			/* Assuming the resource table fits in 1kB is fair */
			rproc->table_sz = RSC_TBL_SIZE;
		}

rproc_prepare:
		/* Parse memory regions */
		rz_rproc_prepare(rproc);
	}

	platform_set_drvdata(pdev, rproc);

	/* Register remote processor */
	ret = rproc_add(rproc);
	if (ret) {
		dev_err(dev, "failed to register rproc\n");
		goto error;
	}

	dev_info(dev, "probed\n");

	return 0;

error:
	rproc_free(rproc);

	pm_runtime_disable(dev);

	return ret;
}

static int rz_rproc_remove(struct platform_device *pdev)
{
	struct rproc *rproc = platform_get_drvdata(pdev);

	rproc_del(rproc);

	rproc_free(rproc);

	pm_runtime_disable(&pdev->dev);

	return 0;
}

static const struct of_device_id rz_rproc_of_match[] = {
	{ .compatible = "renesas,rz-cm33", },
	{ .compatible = "renesas,rzv2h-cr8", },
	{ /* end of list */ },
};
MODULE_DEVICE_TABLE(of, rz_rproc_of_match);

static struct platform_driver rz_rproc_driver = {
	.probe	= rz_rproc_probe,
	.remove = rz_rproc_remove,
	.driver = {
		.name = "rz-rproc",
		.of_match_table = rz_rproc_of_match,
	},
};
module_platform_driver(rz_rproc_driver);

MODULE_AUTHOR("Tu Duong <tu.duong.zy@renesas.com>");
MODULE_DESCRIPTION("Renesas RZ remote processor control driver");
MODULE_LICENSE("GPL v2");
