/* SPDX-License-Identifier: GPL-2.0-only
 *
 * NXP i.MX95 PCIe host bridge driver for Xen
 *
 * Based on Linux drivers/pci/controller/dwc/pci-imx6.c
 * Based on xen/arch/arm/pci/pci-host-rcar4.c
 *
 * The i.MX95 PCIe controller uses a Synopsys DesignWare PCIe core with
 * SoC-specific App registers that include a Look-Up Table (LUT) for
 * translating PCI Requester IDs (BDF) to SMMU Stream IDs.
 *
 * Register regions expected from DT (reg-names):
 *   "dbi"    - DesignWare BI configuration registers (root port config)
 *   "config" - Child device ECAM configuration space
 *   "atu"    - iATU (internal Address Translation Unit) registers
 *   "app"    - SoC-specific application registers (LUT, LTSSM, etc.)
 */

#include <xen/init.h>
#include <xen/pci.h>

#include <asm/device.h>
#include <asm/io.h>
#include <asm/pci.h>

#include "pci-designware.h"

#define IMX95_DWC_VERSION           0x520A

/*
 * i.MX95 PCIe LUT (Look-Up Table) registers.
 * Located within the App register space, these translate PCI Requester IDs
 * (BDF) to SMMU Stream IDs.
 *
 * Programming sequence (write):
 *   1. Write DATA1 (stream ID + valid bit)
 *   2. Write DATA2 (requester ID + mask)
 *   3. Write ACSCTRL with entry index (no RWA bit) to commit
 *
 * Programming sequence (read):
 *   1. Write ACSCTRL with RWA bit | entry index
 *   2. Read DATA1 and DATA2
 */
#define IMX95_PE0_LUT_ACSCTRL       0x1008
#define IMX95_PE0_LUT_RWA           BIT(16, UL)     /* Set for read access */
#define IMX95_PE0_LUT_ENLOC         GENMASK(4, 0)   /* Entry index */

#define IMX95_PE0_LUT_DATA1         0x100c
#define IMX95_PE0_LUT_VLD           BIT(31, UL)     /* Entry valid */
#define IMX95_PE0_LUT_DAC_ID        GENMASK(10, 8)  /* DAC identifier */
#define IMX95_PE0_LUT_STREAM_ID     GENMASK(5, 0)   /* SMMU Stream ID */

#define IMX95_PE0_LUT_DATA2         0x1010
#define IMX95_PE0_LUT_REQID         GENMASK(31, 16) /* PCI BDF (Requester ID) */
#define IMX95_PE0_LUT_MASK          GENMASK(15, 0)  /* BDF match mask */

#define IMX95_MAX_LUT               32

struct imx95_pcie_priv {
    void __iomem *app_base;
    DECLARE_BITMAP(lut_bitmap, IMX95_MAX_LUT);
    bool lut_init_done;
};

static void imx95_pcie_writel_app(struct imx95_pcie_priv *priv,
                                  uint32_t reg, uint32_t val)
{
    writel(val, priv->app_base + reg);
}

static uint32_t __maybe_unused imx95_pcie_readl_app(
                                     struct imx95_pcie_priv *priv,
                                     uint32_t reg)
{
    return readl(priv->app_base + reg);
}

/*
 * LUT management API.
 *
 * These functions manage the RID-to-StreamID look-up table entries.
 * They may be called from the IOMMU (SMMUv3) driver when performing
 * PCI device passthrough to guest domains.
 */

/**
 * imx95_pcie_lut_init - Initialize all LUT entries to invalid.
 * @bridge: PCI host bridge
 *
 * Called once during the first LUT operation. Clears all LUT entries
 * and resets the allocation bitmap.
 */
int imx95_pcie_lut_init(struct pci_host_bridge *bridge)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    int i;

    if ( priv->lut_init_done )
        return 0;
    priv->lut_init_done = true;

    /* Invalidate all LUT entries */
    for ( i = 0; i < IMX95_MAX_LUT; i++ )
    {
        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA1, 0);
        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA2, 0);
        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL, i);
    }

    bitmap_zero(priv->lut_bitmap, IMX95_MAX_LUT);

    printk("%s: Initialized %d LUT entries\n",
           bridge->dt_node->full_name, IMX95_MAX_LUT);

    return 0;
}

/**
 * imx95_pcie_lut_alloc - Allocate a free LUT entry.
 * @bridge: PCI host bridge
 *
 * Returns the index of the allocated entry, or -EBUSY if all entries
 * are in use.
 */
int imx95_pcie_lut_alloc(struct pci_host_bridge *bridge)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    int idx;

    idx = find_first_zero_bit(priv->lut_bitmap, IMX95_MAX_LUT);
    if ( idx != IMX95_MAX_LUT )
        set_bit(idx, priv->lut_bitmap);
    else
        idx = -EBUSY;

    return idx;
}

/**
 * imx95_pcie_lut_free - Free a previously allocated LUT entry.
 * @bridge: PCI host bridge
 * @idx: LUT entry index to free
 */
void imx95_pcie_lut_free(struct pci_host_bridge *bridge, unsigned int idx)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);

    clear_bit(idx, priv->lut_bitmap);
}

/**
 * imx95_pcie_lut_set - Program a LUT entry to map BDF to Stream ID.
 * @bridge: PCI host bridge
 * @idx: LUT entry index
 * @sid: SMMU Stream ID
 * @bdf: PCI Bus/Device/Function (Requester ID)
 */
void imx95_pcie_lut_set(struct pci_host_bridge *bridge, unsigned int idx,
                        uint32_t sid, uint32_t bdf)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    uint32_t data1, data2;

    data1 = IMX95_PE0_LUT_VLD;
    data1 |= FIELD_PREP(IMX95_PE0_LUT_DAC_ID, 0);
    data1 |= FIELD_PREP(IMX95_PE0_LUT_STREAM_ID, sid);
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA1, data1);

    data2 = FIELD_PREP(IMX95_PE0_LUT_REQID, bdf);
    data2 |= IMX95_PE0_LUT_MASK;   /* Match all bits of RID */
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA2, data2);

    /* Commit the entry */
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL, idx);
}

/**
 * imx95_pcie_lut_clear - Invalidate a LUT entry.
 * @bridge: PCI host bridge
 * @idx: LUT entry index
 */
void imx95_pcie_lut_clear(struct pci_host_bridge *bridge, unsigned int idx)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);

    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA1, 0);
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA2, 0);
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL, idx);
}

/*
 * PCI host bridges often have different ways to access the root and child
 * bus config spaces:
 *   "dbi"   : the aperture where root port's own configuration registers
 *             are available.
 *   "config": child's configuration space
 *   "atu"   : iATU registers for DWC version 4.80 or later
 */
static int __init imx95_cfg_reg_index(struct dt_device_node *np)
{
    return dt_property_match_string(np, "reg-names", "dbi");
}

static int __init imx95_child_cfg_reg_index(struct dt_device_node *np)
{
    return dt_property_match_string(np, "reg-names", "config");
}

/* ECAM ops for root port's own config space (via DBI) */
const struct pci_ecam_ops imx95_pcie_ops = {
    .bus_shift  = 20,
    .cfg_reg_index = imx95_cfg_reg_index,
    .pci_ops    = {
        .map_bus                = pci_ecam_map_bus,
        .read                   = pci_generic_config_read,
        .write                  = pci_generic_config_write,
        .need_p2m_hwdom_mapping = pci_ecam_need_p2m_hwdom_mapping,
        .init_bus_range         = pci_generic_init_bus_range,
    }
};

/* ECAM ops for child devices' config space (via iATU) */
const struct pci_ecam_ops imx95_pcie_child_ops = {
    .bus_shift  = 20,
    .cfg_reg_index = imx95_child_cfg_reg_index,
    .pci_ops    = {
        .map_bus                = dw_pcie_child_map_bus,
        .read                   = dw_pcie_child_config_read,
        .write                  = dw_pcie_child_config_write,
        .need_p2m_hwdom_mapping = dw_pcie_child_need_p2m_hwdom_mapping,
        .init_bus_range         = pci_generic_init_bus_range_child,
    }
};

static const struct dt_device_match __initconstrel imx95_pcie_dt_match[] = {
    { .compatible = "fsl,imx95-pcie" },
    {},
};

static int __init pci_host_imx95_probe(struct dt_device_node *dev,
                                       const void *data)
{
    struct pci_host_bridge *bridge;
    paddr_t app_phys_addr;
    paddr_t app_size;
    int app_idx, ret;

    struct imx95_pcie_priv *priv = xzalloc(struct imx95_pcie_priv);
    if ( !priv )
        return -ENOMEM;

    bridge = dw_pcie_host_probe(dev, data, &imx95_pcie_ops,
                                &imx95_pcie_child_ops);
    if ( IS_ERR(bridge) )
    {
        ret = PTR_ERR(bridge);
        goto err;
    }

    /* Map the App register space (LUT, LTSSM control, etc.) */
    app_idx = dt_property_match_string(dev, "reg-names", "app");
    if ( app_idx < 0 )
    {
        printk(XENLOG_ERR "Cannot find \"app\" range index in device tree\n");
        ret = app_idx;
        goto err;
    }
    ret = dt_device_get_address(dev, app_idx, &app_phys_addr, &app_size);
    if ( ret )
    {
        printk(XENLOG_ERR "Cannot find \"app\" range in device tree\n");
        goto err;
    }

    priv->app_base = ioremap_nocache(app_phys_addr, app_size);
    if ( !priv->app_base )
    {
        printk(XENLOG_ERR "APP ioremap failed\n");
        ret = -ENXIO;
        goto err;
    }
    printk("i.MX95 PCIe APP at [mem 0x%" PRIpaddr "-0x%" PRIpaddr "]\n",
           app_phys_addr, app_phys_addr + app_size - 1);

    dw_pcie_set_priv(bridge, priv);
    dw_pcie_set_version(bridge, IMX95_DWC_VERSION);

    return 0;
err:
    xfree(priv);
    return ret;
}

DT_DEVICE_START(pci_imx95, "PCI HOST IMX95", DEVICE_PCI_HOSTBRIDGE)
.dt_match = imx95_pcie_dt_match,
.init = pci_host_imx95_probe,
DT_DEVICE_END

/*
 * Local variables:
 * mode: C
 * c-file-style: "BSD"
 * c-basic-offset: 4
 * tab-width: 4
 * indent-tabs-mode: nil
 * End:
 */
