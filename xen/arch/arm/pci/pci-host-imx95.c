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

static int imx95_pcie_lut_init(struct pci_host_bridge *bridge)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    int i;

    if ( priv->lut_init_done )
        return 0;
    priv->lut_init_done = true;

    for ( i = 0; i < IMX95_MAX_LUT; i++ )
    {
        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA1, 0);
        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA2, 0);
        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL, i);
    }

    bitmap_zero(priv->lut_bitmap, IMX95_MAX_LUT);

    return 0;
}

static int imx95_pcie_lut_find_bdf(struct pci_host_bridge *bridge, uint32_t bdf)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    int i;

    for ( i = 0; i < IMX95_MAX_LUT; i++ )
    {
        uint32_t d1, d2;

        if ( !test_bit(i, priv->lut_bitmap) )
            continue;

        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL,
                              IMX95_PE0_LUT_RWA | i);
        d1 = imx95_pcie_readl_app(priv, IMX95_PE0_LUT_DATA1);
        if ( !(d1 & IMX95_PE0_LUT_VLD) )
        {
            clear_bit(i, priv->lut_bitmap);
            continue;
        }
        d2 = imx95_pcie_readl_app(priv, IMX95_PE0_LUT_DATA2);
        if ( (d2 >> 16) == bdf )
            return i;
    }

    return -ENOENT;
}

static int imx95_pcie_lut_alloc(struct pci_host_bridge *bridge)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    int idx;

    idx = find_first_zero_bit(priv->lut_bitmap, IMX95_MAX_LUT);
    if ( idx == IMX95_MAX_LUT )
        return -EBUSY;

    set_bit(idx, priv->lut_bitmap);
    return idx;
}

static void imx95_pcie_lut_free(struct pci_host_bridge *bridge, unsigned int idx)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);

    clear_bit(idx, priv->lut_bitmap);
}

static void imx95_pcie_lut_set(struct pci_host_bridge *bridge, unsigned int idx,
                        uint32_t sid, uint32_t bdf)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    uint32_t data1, data2;

    data1 = IMX95_PE0_LUT_VLD;
    data1 |= FIELD_PREP(IMX95_PE0_LUT_DAC_ID, 0);
    data1 |= FIELD_PREP(IMX95_PE0_LUT_STREAM_ID, sid);
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA1, data1);

    data2 = FIELD_PREP(IMX95_PE0_LUT_REQID, bdf);
    data2 |= IMX95_PE0_LUT_MASK;
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA2, data2);

    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL, idx);
}

static void imx95_pcie_lut_clear(struct pci_host_bridge *bridge, unsigned int idx)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);

    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA1, 0);
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_DATA2, 0);
    imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL, idx);
}

static int imx95_pcie_setup_rid_to_sid(struct pci_host_bridge *bridge,
                                       uint32_t bdf, uint32_t sid)
{
    int idx, ret;

    ret = imx95_pcie_lut_init(bridge);
    if ( ret )
        return ret;

    idx = imx95_pcie_lut_find_bdf(bridge, bdf);
    if ( idx >= 0 )
    {
        imx95_pcie_lut_set(bridge, idx, sid, bdf);
        return 0;
    }

    idx = imx95_pcie_lut_alloc(bridge);
    if ( idx < 0 )
        return idx;

    imx95_pcie_lut_set(bridge, idx, sid, bdf);

    return 0;
}

static int imx95_pcie_remove_rid_to_sid(struct pci_host_bridge *bridge,
                                        uint32_t bdf)
{
    struct imx95_pcie_priv *priv = dw_pcie_get_priv(bridge);
    int i;

    for ( i = 0; i < IMX95_MAX_LUT; i++ )
    {
        uint32_t d1, d2;

        imx95_pcie_writel_app(priv, IMX95_PE0_LUT_ACSCTRL,
                              IMX95_PE0_LUT_RWA | i);
        d1 = imx95_pcie_readl_app(priv, IMX95_PE0_LUT_DATA1);
        if ( !(d1 & IMX95_PE0_LUT_VLD) )
            continue;

        d2 = imx95_pcie_readl_app(priv, IMX95_PE0_LUT_DATA2);
        if ( (d2 >> 16) == bdf )
        {
            imx95_pcie_lut_clear(bridge, i);
            imx95_pcie_lut_free(bridge, i);
            return 0;
        }
    }

    return -ENOENT;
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

    bridge->setup_rid_to_sid = imx95_pcie_setup_rid_to_sid;
    bridge->remove_rid_to_sid = imx95_pcie_remove_rid_to_sid;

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
