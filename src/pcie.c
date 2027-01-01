/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "adt.h"
#include "cpu_regs.h"
#include "memory.h"
#include "pcie.h"
#include "pmgr.h"
#include "string.h"
#include "tunables.h"
#include "utils.h"

/*
 * The ADT uses 17 register sets:
 *
 * 0:  90000000 00000006 10000000 00000000  ECAM
 * 1:  80000000 00000006 00040000 00000000  RC
 * 2:  80080000 00000006 00090000 00000000  PHY
 * 3:  800c0000 00000006 00020000 00000000  PHY IP
 * 4:  8c000000 00000006 00004000 00000000  AXI
 * 5:  3d2bc000 00000000 00001000 00000000  fuses
 * 6:  81000000 00000006 00008000 00000000  port 0 config
 * 7:  81010000 00000006 00001000 00000000  port 0 LTSSM debug
 * 8:  80084000 00000006 00004000 00000000  port 0 PHY
 * 9:  800c8000 00000006 00016610 00000000  port 0 PHY IP
   <macOS 12.0 RC and later add a per-port Intr2AXI reg here>
 * 10: 82000000 00000006 00008000 00000000  port 1 config
 * 11: 82010000 00000006 00001000 00000000  port 1 LTSSM debug
 * 12: 80088000 00000006 00004000 00000000  port 1 PHY
 * 13: 800d0000 00000006 00006000 00000000  port 1 PHY IP
   <...>
 * 14: 83000000 00000006 00008000 00000000  port 2 config
 * 15: 83010000 00000006 00001000 00000000  port 2 LTSSM debug
 * 16: 8008c000 00000006 00004000 00000000  port 2 PHY
 * 17: 800d8000 00000006 00006000 00000000  port 2 PHY IP
   <...>
 */

/* PHY registers */

#define APCIE_PHY_CTRL             0x000
#define APCIE_PHY_CTRL_CLK0REQ     BIT(0)
#define APCIE_PHY_CTRL_CLK1REQ     BIT(1)
#define APCIE_PHY_CTRL_CLK0ACK     BIT(2)
#define APCIE_PHY_CTRL_CLK1ACK     BIT(3)
#define APCIE_PHY_CTRL_RESET_T8103 BIT(7)
#define APCIE_PHY_CTRL_RESET_T8132 BIT(4)

#define APCIE_PHYIF_CTRL     0x024
#define APCIE_PHYIF_CTRL_RUN BIT(0)

/* PHY common registers */
#define APCIE_PHYCMN_CLK         0x000
#define APCIE_PHYCMN_CLK_MODE    GENMASK(1, 0) /* Guesswork */
#define APCIE_PHYCMN_CLK_MODE_ON 1
#define APCIE_PHYCMN_CLK_100MHZ  BIT(31)

/* Port registers */

#define APCIE_PORT_LINKSTS      0x208
#define APCIE_PORT_LINKSTS_UP   BIT(0)
#define APCIE_PORT_LINKSTS_BUSY BIT(2)
#define APCIE_PORT_LINKSTS_L2   BIT(6)

#define APCIE_PORT_APPCLK    0x800
#define APCIE_PORT_APPCLK_EN BIT(0)

#define APCIE_PORT_STATUS     0x804
#define APCIE_PORT_STATUS_RUN BIT(0)

#define APCIE_PORT_RESET     0x814
#define APCIE_PORT_RESET_DIS BIT(0)

#define APCIE_T602X_PORT_RESET  0x82c
#define APCIE_T602X_PORT_MSIMAP 0x3800

/* PCIe capability registers */
#define PCIE_CAP_BASE    0x70
#define PCIE_LNKCAP      0x0c
#define PCIE_LNKCAP_SLS  GENMASK(3, 0)
#define PCIE_LNKCAP_MLW  GENMASK(9, 4)
#define PCIE_LNKCAP2     0x2c
#define PCIE_LNKCAP2_SLS GENMASK(6, 1)
#define PCIE_LNKCTL2     0x30
#define PCIE_LNKCTL2_TLS GENMASK(3, 0)

/* DesignWare PCIe Core registers */

#define DWC_DBI_RO_WR    0x8bc
#define DWC_DBI_RO_WR_EN BIT(0)

#define DWC_DBI_PORT_LINK_CONTROL        0x710
#define DWC_DBI_PORT_LINK_DLL_LINK_EN    BIT(5)
#define DWC_DBI_PORT_LINK_FAST_LINK_MODE BIT(7)
#define DWC_DBI_PORT_LINK_MODE           GENMASK(21, 16)
#define DWC_DBI_PORT_LINK_MODE_1_LANE    0x1
#define DWC_DBI_PORT_LINK_MODE_2_LANES   0x3
#define DWC_DBI_PORT_LINK_MODE_4_LANES   0x7
#define DWC_DBI_PORT_LINK_MODE_8_LANES   0xf
#define DWC_DBI_PORT_LINK_MODE_16_LANES  0x1f

#define DWC_DBI_LINK_WIDTH_SPEED_CONTROL 0x80c
#define DWC_DBI_LINK_WIDTH               GENMASK(12, 8)
#define DWC_DBI_SPEED_CHANGE             BIT(17)

#define PHY_STRIDE   0x4000
#define PHYIP_STRIDE 0x40000

struct fuse_bits {
    u16 src_reg;
    u16 tgt_reg;
    u8 src_bit;
    u8 tgt_bit;
    u8 width;
};

const struct fuse_bits pcie_fuse_bits_t8103[] = {
    {0x0084, 0x6238, 4, 0, 6},   {0x0084, 0x6220, 10, 14, 3}, {0x0084, 0x62a4, 13, 17, 2},
    {0x0418, 0x522c, 27, 9, 2},  {0x0418, 0x522c, 13, 12, 3}, {0x0418, 0x5220, 18, 14, 3},
    {0x0418, 0x52a4, 21, 17, 2}, {0x0418, 0x522c, 23, 16, 5}, {0x0418, 0x5278, 23, 20, 3},
    {0x0418, 0x5018, 31, 2, 1},  {0x041c, 0x1204, 0, 2, 5},   {},
};

const struct fuse_bits pcie_fuse_bits_t6000[] = {
    {0x004c, 0x1004, 3, 2, 5},   {0x0048, 0x522c, 26, 16, 5}, {0x0048, 0x522c, 29, 9, 2},
    {0x0048, 0x522c, 26, 12, 3}, {0x0048, 0x522c, 26, 16, 5}, {0x0048, 0x52a4, 24, 17, 2},
    {0x004c, 0x5018, 2, 3, 1},   {0x0048, 0x50a4, 14, 17, 2}, {0x0048, 0x62a4, 14, 17, 2},
    {0x0048, 0x6220, 8, 14, 3},  {0x0048, 0x6238, 2, 0, 6},   {},
};

/* clang-format off */
const struct fuse_bits pcie_fuse_bits_t8112[] = {
    {0x0490, 0x6238, 0, 0, 6},   {0x0490, 0x6220, 6, 14, 3},  {0x0490, 0x62a4, 12, 17, 2},
    {0x0490, 0x5018, 14, 2, 1},  {0x0490, 0x5220, 15, 14, 3}, {0x0490, 0x52a4, 18, 17, 2},
    {0x0490, 0x5278, 20, 20, 3}, {0x0490, 0x522c, 23, 12, 3}, {0x0490, 0x522c, 26, 9, 2},
    {0x0490, 0x522c, 28, 16, 4}, {0x0494, 0x522c, 0, 20, 1},  {0x0494, 0x1204, 5, 2, 5},
    {},
};
/* clang-format on */

enum apcie_type {
    APCIE_T81XX = 0,
    APCIE_T602X = 1,
    APCIE_T8122 = 2,
    APCIE_T6031 = 3,
    APCIE_T8132 = 4,
    APCIE_T8140 = 5,
    APCIE_T8142 = 6,
};

struct reg_info {
    enum apcie_type type;
    enum apcie_type compat;
    int shared_reg_count;
    int config_idx;
    int rc_idx;
    int phy_common_idx;
    int phy_idx;
    u32 phy_ctrl_reset;
    int phy_ip_idx;
    int axi_idx;
    int fuse_idx;
    int clkgen_idx;
    bool alt_phy_start;
};

static const struct reg_info regs_t8xxx_t600x = {
    .type = APCIE_T81XX,
    .compat = APCIE_T81XX,
    .shared_reg_count = 6,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = -1,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 3,
    .axi_idx = 4,
    .fuse_idx = 5,
};

static const struct reg_info regs_t602x = {
    .type = APCIE_T602X,
    .compat = APCIE_T602X,
    .shared_reg_count = 8,
    .config_idx = 0,
    .rc_idx = 1,
    // 2 = phy unknown?
    .phy_common_idx = 3,
    .phy_idx = 4,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 5,
    .axi_idx = 6,
    .fuse_idx = 7,
};

static const struct reg_info regs_t8122 = {
    .type = APCIE_T8122,
    .compat = APCIE_T8122,
    .shared_reg_count = 7,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 3,
    .axi_idx = 4,
    .fuse_idx = 5,
};

static const struct reg_info regs_t8132 = {
    .type = APCIE_T8132,
    .compat = APCIE_T8122,
    .shared_reg_count = 7,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8132,
    .phy_ip_idx = 3,
    .axi_idx = 4,
    .fuse_idx = 5,
    .clkgen_idx = 6,
};

static const struct reg_info regs_t8140 = {
    .type = APCIE_T8140,
    .compat = APCIE_T8122,
    .shared_reg_count = 7,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8132,
    .phy_ip_idx = 3,
    .axi_idx = 4,
    .clkgen_idx = 6,
};

static const struct reg_info regs_t8142 = {
    .type = APCIE_T8142,
    .compat = APCIE_T8122,
    .shared_reg_count = 8,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8132,
    .phy_ip_idx = 4,
    .axi_idx = 5,
    .fuse_idx = 6,
    .clkgen_idx = 6,
};

static const struct reg_info regs_t6050 = {
    .type = APCIE_T8142,
    .compat = APCIE_T8122,
    .shared_reg_count = 16,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8132,
    .phy_ip_idx = 4,
    .axi_idx = 5,
    .fuse_idx = 6,
    .clkgen_idx = 6,
};

static const struct reg_info regs_t6031 = {
    .type = APCIE_T6031,
    .compat = APCIE_T8122,
    .shared_reg_count = 8,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 3,
    .axi_idx = 4,
};

static bool pcie_initialized = false;

enum PCIE_CONTROLLERS {
    APCIE,
    APCIE_GE0,
    APCIE_GE1,
    NUM_CONTROLLERS,
};

#define MAX_PHYS 4

struct state {
    int num_phys;
    u64 rc_base;
    u64 axi_base;
    u64 phy_common_base;
    u64 phy_base[MAX_PHYS];
    u64 phy_ip_base[MAX_PHYS];
    u64 fuse_base;
    u64 clkgen_base;
    u64 cio3_base;
    u32 port_count;
    u64 port_base[8];
    u64 port_ltssm_base[8];
    u64 port_phy_base[8];
    u64 port_intr2axi_base[8];
    const struct reg_info *pcie_regs;
    bool initialized;

    /* Saved state for iBoot-configured clocks and AXI2AF bridge */
    u32 saved_axi_en0;
    u32 saved_axi_en1;
    u32 saved_cio3[68];
    bool saved_cio3_ok;
};

static struct state controllers[NUM_CONTROLLERS];

static bool pcie_phy_already_up(const struct state *state)
{
    if (state->pcie_regs->type != APCIE_T602X && state->pcie_regs->compat != APCIE_T8122)
        return false;

    for (int phy = 0; phy < state->num_phys; phy++) {
        if (!(read32(state->phy_base[phy] + 4) & 0x10))
            return false;
    }

    return true;
}

static int pcie_init_controller(int controller, const char *path)
{
    struct state *state = &controllers[controller];
    int adt_path[8];
    int adt_offset;
    u32 lane_mode = DWC_DBI_PORT_LINK_MODE_1_LANE;
    u32 link_width = 1;
    const struct fuse_bits *fuse_bits;

    state->initialized = false;
    state->num_phys = 1;

    adt_offset = adt_path_offset_trace(adt, path, adt_path);
    if (adt_offset < 0) {
        printf("pcie: Error getting node %s\n", path);
        return -1;
    }

    if (adt_is_compatible(adt, adt_offset, "apcie,t8103")) {
        fuse_bits = pcie_fuse_bits_t8103;
        state->pcie_regs = &regs_t8xxx_t600x;
        printf("pcie: Initializing t8103 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6000")) {
        fuse_bits = pcie_fuse_bits_t6000;
        state->pcie_regs = &regs_t8xxx_t600x;
        printf("pcie: Initializing t6000 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8112")) {
        fuse_bits = pcie_fuse_bits_t8112;
        state->pcie_regs = &regs_t8xxx_t600x;
        printf("pcie: Initializing t8112 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8122")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8122;
        printf("pcie: Initializing t8122 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6030")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8122;
        printf("pcie: Initializing t6030 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6020")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t602x;
        printf("pcie: Initializing t6020 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6031")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t6031;
        printf("pcie: Initializing t6031 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8132")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8132;
        printf("pcie: Initializing t8132 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8140")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8140;
        printf("pcie: Initializing t8140 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8142")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8142;
        printf("pcie: Initializing t8142 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6050")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t6050;
        printf("pcie: Initializing t6050 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6040")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8132;
        printf("pcie: Initializing t6040 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie-ge,t6020")) {
        u32 lane_cfg;
        fuse_bits = NULL;
        state->pcie_regs = &regs_t602x;

        printf("pcie: Initializing t6020 PCIe GE controller\n");
        if (ADT_GETPROP(adt, adt_offset, "lane-cfg", &lane_cfg) < 0) {
            printf("pcie: Error getting lane_cfg for %s\n", path);
            return -1;
        }
        switch (lane_cfg) {
            case 0:
                state->num_phys = 4;
                lane_mode = DWC_DBI_PORT_LINK_MODE_16_LANES;
                link_width = 16;
                break;
            case 1:
                state->num_phys = 2;
                lane_mode = DWC_DBI_PORT_LINK_MODE_8_LANES;
                link_width = 8;
                break;
            default:
                printf("pcie: Unknown lane config %d for %s\n", lane_cfg, path);
                return -1;
        }
    } else {
        printf("pcie: Unsupported compatible\n");
        return -1;
    }

    if (ADT_GETPROP(adt, adt_offset, "#ports", &state->port_count) < 0) {
        printf("pcie: Error getting port count for %s\n", path);
        return -1;
    }

    u64 config_base;
    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->config_idx, &config_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->config_idx,
               path);
        return -1;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->rc_idx, &state->rc_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->rc_idx, path);
        return -1;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->axi_idx, &state->axi_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->axi_idx, path);
        return -1;
    }

    if (state->pcie_regs->phy_common_idx != -1) {
        if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->phy_common_idx,
                        &state->phy_common_base, NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   state->pcie_regs->phy_common_idx, path);
            return -1;
        }
    } else {
        state->phy_common_base = 0;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->phy_idx, &state->phy_base[0], NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->phy_idx, path);
        return -1;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->phy_ip_idx, &state->phy_ip_base[0],
                    NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->phy_ip_idx,
               path);
        return -1;
    }

    if (state->pcie_regs->compat == APCIE_T8122) {
        // The T8122 init seems very similar to the T602X, with different offsets,
        // and with reg[2], [3] and [4] coalesced to reg[2] in the ADT.
        state->phy_base[0] += (state->pcie_regs->type == APCIE_T8142) ? 0x20000 : 0x8000;
        state->phy_common_base += 0x4000;
    }

    for (int phy = 1; phy < state->num_phys; phy++) {
        state->phy_base[phy] = state->phy_base[0] + PHY_STRIDE * phy;
        state->phy_ip_base[phy] = state->phy_ip_base[0] + PHYIP_STRIDE * phy;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->fuse_idx, &state->fuse_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->fuse_idx, path);
        return -1;
    }

    if (state->pcie_regs->clkgen_idx > 0 &&
        adt_get_reg(adt, adt_path, "reg", state->pcie_regs->clkgen_idx, &state->clkgen_base,
                    NULL) == 0) {
        state->cio3_base = state->clkgen_base + 0x2200ULL;
    }

    u32 reg_len;
    if (!adt_getprop(adt, adt_offset, "reg", &reg_len)) {
        printf("pcie: Error getting reg length for %s\n", path);
        return -1;
    }

    int port_regs = (reg_len / 16) - state->pcie_regs->shared_reg_count;

    if (port_regs % state->port_count) {
        printf("pcie: %d port registers do not evenly divide into %d ports\n", port_regs,
               state->port_count);
        return -1;
    }

    int port_reg_cnt = port_regs / state->port_count;
    printf("pcie: ADT uses %d reg entries per port\n", port_reg_cnt);

    if (pmgr_adt_power_enable(path)) {
        printf("pcie: Error enabling power for %s\n", path);
        return -1;
    }

    if (!adt_getprop(adt, adt_offset, "apcie-axi2af-tunables", NULL)) {
        printf("pcie: No axi2af tunables\n");
    } else if (tunables_apply_local(path, "apcie-axi2af-tunables", state->pcie_regs->axi_idx)) {
        printf("pcie: Error applying %s for %s\n", "apcie-axi2af-tunables", path);
        return -1;
    }

    /* ??? */
    if (controller == APCIE)
        write32(state->rc_base + 0x4, 0);

    if (!adt_getprop(adt, adt_offset, "apcie-common-tunables", NULL)) {
        printf("pcie: No common tunables\n");
    } else if (tunables_apply_local(path, "apcie-common-tunables", state->pcie_regs->rc_idx)) {
        printf("pcie: Error applying %s for %s\n", "apcie-common-tunables", path);
        return -1;
    }

    /*
     * Initialize PHY. When iBoot leaves a Gen-4 PHY running (ctrl+4 BIT(4)
     * set), re-tuning AUSPMA registers (phy_ip+0xa000) faults and ctrl+8 no
     * longer asserts ready; after S2R warm wake the PHY is in reset and
     * pcie_init() brings it up in full.
     */
    bool phy_already_up = pcie_phy_already_up(state);

    if (!phy_already_up) {
        if (!adt_getprop(adt, adt_offset, "apcie-phy-tunables", NULL)) {
            printf("pcie: No PHY tunables\n");
        } else if (tunables_apply_local(path, "apcie-phy-tunables", state->pcie_regs->phy_idx)) {
            printf("pcie: Error applying %s for %s\n", "apcie-phy-tunables", path);
            return -1;
        }
    }

    if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->type == APCIE_T6031) {
        if (poll32(state->phy_common_base + APCIE_PHYCMN_CLK, APCIE_PHYCMN_CLK_100MHZ,
                   APCIE_PHYCMN_CLK_100MHZ, 250000)) {
            printf("pcie: Reference clock not available\n");
            return -1;
        }
    }

    for (int phy = 0; !phy_already_up && phy < state->num_phys; phy++) {
        set32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0REQ);
        if (poll32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0ACK,
                   APCIE_PHY_CTRL_CLK0ACK, 50000)) {
            printf("pcie: Timeout enabling PHY CLK0\n");
            return -1;
        }

        set32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1REQ);
        if (poll32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1ACK,
                   APCIE_PHY_CTRL_CLK1ACK, 50000)) {
            printf("pcie: Timeout enabling PHY CLK1\n");
            return -1;
        }

        clear32(state->phy_base[phy] + APCIE_PHY_CTRL, state->pcie_regs->phy_ctrl_reset);
        udelay(10);

        /* ??? */
        if (state->pcie_regs->type == APCIE_T81XX) {
            set32(state->rc_base + APCIE_PHYIF_CTRL, APCIE_PHYIF_CTRL_RUN);
            udelay(1);
        } else if (state->pcie_regs->type == APCIE_T602X ||
                   state->pcie_regs->compat == APCIE_T8122) {
            set32(state->phy_base[phy] + 4, 0x01);
        }

        /* Apply "fuses". */
        for (int i = 0; fuse_bits && fuse_bits[i].width; i++) {
            u32 fuse;
            fuse = (read32(state->fuse_base + fuse_bits[i].src_reg) >> fuse_bits[i].src_bit);
            fuse &= (1 << fuse_bits[i].width) - 1;
            mask32(state->phy_ip_base[phy] + fuse_bits[i].tgt_reg,
                   ((1 << fuse_bits[i].width) - 1) << fuse_bits[i].tgt_bit,
                   fuse << fuse_bits[i].tgt_bit);
        }

        if (state->pcie_regs->type == APCIE_T81XX || state->pcie_regs->type == APCIE_T602X ||
            state->pcie_regs->compat == APCIE_T8122) {
            char pll_prop[64];
            char auspma_prop[64];

            if (state->num_phys == 1) {
                strcpy(pll_prop, "apcie-phy-ip-pll-tunables");
                strcpy(auspma_prop, "apcie-phy-ip-auspma-tunables");
            } else {
                snprintf(pll_prop, sizeof(pll_prop), "apcie-phy-%d-ip-pll-tunables", phy);
                snprintf(auspma_prop, sizeof(auspma_prop), "apcie-phy-%d-ip-auspma-tunables", phy);
            }

            if (tunables_apply_local_addr(path, pll_prop, state->phy_ip_base[phy])) {
                printf("pcie: Error applying %s for %s\n", pll_prop, path);
                return -1;
            }
            if (tunables_apply_local_addr(path, auspma_prop, state->phy_ip_base[phy])) {
                printf("pcie: Error applying %s for %s\n", auspma_prop, path);
                return -1;
            }
        }

        /*
         * Gen-4 PHY-IP post-tuning write; the bit's function is unknown.
         * TODO: check on T6050; this write was only found on T8140/T8142.
         */
        if (state->pcie_regs->type == APCIE_T8142 || state->pcie_regs->type == APCIE_T8140)
            clear32(state->phy_ip_base[phy] + 0x90, BIT(16));

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
            set32(state->phy_base[phy] + 4, 0x10);
        }
    }

    if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
        mask32(state->phy_common_base + APCIE_PHYCMN_CLK, APCIE_PHYCMN_CLK_MODE,
               FIELD_PREP(APCIE_PHYCMN_CLK_MODE, 1));

        if (!phy_already_up) {
            // Why always PHY 1 in this case?
            u32 off = state->num_phys > 1 ? PHY_STRIDE : 0;
            if (poll32(state->phy_base[0] + off + 0x8, 1, 1, 250000)) {
                printf("pcie: PHY clock enable timed out\n");
                return -1;
            }
            for (int phy = 0; phy < state->num_phys; phy++) {
                if (state->pcie_regs->type == APCIE_T602X) {
                    set32(state->phy_base[phy] + APCIE_PHY_CTRL, 0x300);
                } else if (state->pcie_regs->type == APCIE_T8142 ||
                           state->pcie_regs->type == APCIE_T8140) {
                    set32(state->phy_base[phy] + APCIE_PHY_CTRL, BIT(27));
                } else if (state->pcie_regs->compat == APCIE_T8122) {
                    set32(state->phy_base[phy] + APCIE_PHY_CTRL, 0x200);
                }
            }
            udelay(50);
        }

        write32(state->rc_base + 0x54, 0x140);
        write32(state->rc_base + 0x50, 0x1);
        if (poll32(state->rc_base + 0x58, 1, 1, 250000)) {
            printf("pcie: Failed to initialize RC thing\n");
            return -1;
        }
        if (state->pcie_regs->type == APCIE_T602X) {
            if (controller == APCIE)
                clear32(state->rc_base + 0x3c, 0x1);
            pmgr_adt_power_disable_index(path, 1);
        }
    }

    for (u32 port = 0; port < state->port_count; port++) {
        char bridge[64];
        int bridge_offset;

        /*
         * Initialize RC port.
         */

        switch (controller) {
            case APCIE:
                snprintf(bridge, sizeof(bridge), "%s/pci-bridge%d", path, port);
                break;
            case APCIE_GE0:
                strcpy(bridge, "/arm-io/apcie-ge0/pci-ge0-bridge");
                break;
            case APCIE_GE1:
                strcpy(bridge, "/arm-io/apcie-ge1/pci-ge1-bridge");
                break;
        }

        if ((bridge_offset = adt_path_offset(adt, bridge)) < 0) {
            /* Move to the next PCIe device on this bus. */
            config_base += (1 << 15);
            continue;
        }

        printf("pcie: Initializing port %d\n", port);

        if (adt_get_reg(adt, adt_path, "reg",
                        port * port_reg_cnt + state->pcie_regs->shared_reg_count,
                        &state->port_base[port], NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   port * port_reg_cnt + state->pcie_regs->shared_reg_count, path);
            return -1;
        }

        if (adt_get_reg(adt, adt_path, "reg",
                        port * port_reg_cnt + state->pcie_regs->shared_reg_count + 1,
                        &state->port_ltssm_base[port], NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   port * port_reg_cnt + state->pcie_regs->shared_reg_count + 1, path);
            return -1;
        }

        if (adt_get_reg(adt, adt_path, "reg",
                        port * port_reg_cnt + state->pcie_regs->shared_reg_count + 2,
                        &state->port_phy_base[port], NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   port * port_reg_cnt + state->pcie_regs->shared_reg_count + 2, path);
            return -1;
        }

        if (port_reg_cnt >= 5) {
            if (adt_get_reg(adt, adt_path, "reg",
                            port * port_reg_cnt + state->pcie_regs->shared_reg_count + 4,
                            &state->port_intr2axi_base[port], NULL)) {
                printf("pcie: Error getting reg with index %d for %s\n",
                       port * port_reg_cnt + state->pcie_regs->shared_reg_count + 4, path);
                return -1;
            }
        } else {
            state->port_intr2axi_base[port] = 0;
        }

        if (state->pcie_regs->type == APCIE_T602X) {
            set32(state->rc_base + 0x3c, 0x1);

            // ??????
            if (controller == APCIE)
                write32(state->port_base[port] + 0x10, 0x2);
        }

        if (state->pcie_regs->type == APCIE_T6031) {
            clear32(state->axi_base + 0x600, BIT(16));
        }

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
            write32(state->port_base[port] + 0x88, 0x110);
            write32(state->port_base[port] + 0x100, 0xffffffff);
            write32(state->port_base[port] + 0x148, 0xffffffff);
            write32(state->port_base[port] + 0x210, 0xffffffff);
            write32(state->port_base[port] + 0x80, 0x0);
            write32(state->port_base[port] + 0x84, 0x0);
            if (state->pcie_regs->type == APCIE_T602X) {
                write32(state->port_base[port] + 0x104, 0x7fffffff);
            } else if (state->pcie_regs->compat == APCIE_T8122) {
                write32(state->port_base[port] + 0x104, 0xfffffff0);
            }
            write32(state->port_base[port] + 0x124, 0x100);
            write32(state->port_base[port] + 0x16c, 0x0);
            write32(state->port_base[port] + 0x13c, 0x10);
            write32(state->port_base[port] + 0x800, 0x100100);
            write32(state->port_base[port] + 0x808, 0x1000ff);
            if (state->pcie_regs->type == APCIE_T8142)
                write32(state->port_base[port] + 0x82c, BIT(16));
            else
                write32(state->port_base[port] + 0x82c, 0x0);
            if (state->pcie_regs->compat == APCIE_T8122) {
                for (int i = 0; i < 16; i++) {
                    write32(state->port_base[port] + 0x3000 + 4 * i, 0);
                }
            }
            // It seems fine to write the full range (512) here.
            for (int i = 0; i < 512; i++) {
                write32(state->port_base[port] + APCIE_T602X_PORT_MSIMAP + 4 * i, 0);
            }
            if (state->pcie_regs->type == APCIE_T602X) {
                write32(state->port_base[port] + 0x397c, 0x0);
            }
            if (controller == APCIE)
                write32(state->port_base[port] + 0x130, 0x3000000);
            else
                write32(state->port_base[port] + 0x130, 0x3000008);
            write32(state->port_base[port] + 0x140, 0x10);
            write32(state->port_base[port] + 0x144, 0x253770);
            write32(state->port_base[port] + 0x21c, 0x0);
            write32(state->port_base[port] + 0x834, 0x0);
            if (controller != APCIE || state->pcie_regs->compat == APCIE_T8122)
                write32(state->port_base[port] + 0x83c, 0x0);
        }

        if (tunables_apply_local_addr(bridge, "apcie-config-tunables", state->port_base[port])) {
            printf("pcie: Error applying %s for %s\n", "apcie-config-tunables", bridge);
            return -1;
        }

        set32(state->port_base[port] + APCIE_PORT_APPCLK, APCIE_PORT_APPCLK_EN);

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
            clear32(state->port_phy_base[port] + APCIE_PHY_CTRL,
                    APCIE_PHY_CTRL_CLK0REQ | APCIE_PHY_CTRL_CLK1REQ);

            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0REQ);
            if (poll32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0ACK,
                       APCIE_PHY_CTRL_CLK0ACK, 50000)) {
                printf("pcie: Timeout enabling PHY CLK0\n");
                return -1;
            }

            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1REQ);
            if (poll32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1ACK,
                       APCIE_PHY_CTRL_CLK1ACK, 50000)) {
                printf("pcie: Timeout enabling PHY CLK1\n");
                return -1;
            }

            if (state->pcie_regs->type == APCIE_T602X) {
                clear32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x4000);
            } else if (state->pcie_regs->compat == APCIE_T8122) {
                clear32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x10);
            }
            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x200);
            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x400);

            set32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);
            if (state->pcie_regs->type == APCIE_T8142) {
                if (poll32(state->port_base[port] + 0xa8, BIT(0), BIT(0), 250000)) {
                    printf("pcie: Port reset handshake timed out on %s\n", bridge);
                    return -1;
                }
                clear32(state->port_base[port] + APCIE_T602X_PORT_RESET, BIT(16));
            }
        } else {
            /* PERSTN */
            set32(state->port_base[port] + APCIE_PORT_RESET, APCIE_PORT_RESET_DIS);
        }

        if (poll32(state->port_base[port] + APCIE_PORT_STATUS, APCIE_PORT_STATUS_RUN,
                   APCIE_PORT_STATUS_RUN, 250000)) {
            printf("pcie: Port failed to come up on %s\n", bridge);
            return -1;
        }

        if (state->pcie_regs->type == APCIE_T602X && controller != APCIE) {
            write32(state->port_ltssm_base[port] + 0x10, 0x2);
            write32(state->port_ltssm_base[port] + 0x1c, 0x4);
            set32(state->port_ltssm_base[port] + 0x20, 0x2);
            write32(state->port_ltssm_base[port] + 0x14, 0x1);

            clear32(state->port_base[port] + APCIE_PORT_APPCLK, 0x100);
        }

        if (poll32(state->port_base[port] + APCIE_PORT_LINKSTS, APCIE_PORT_LINKSTS_BUSY, 0,
                   250000)) {
            printf("pcie: Port failed to become idle on %s\n", bridge);
            return -1;
        }

        /* Do it again? */
        if (state->pcie_regs->type == APCIE_T602X && controller == APCIE) {
            clear32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);
            set32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);

            if (poll32(state->port_base[port] + APCIE_PORT_LINKSTS, APCIE_PORT_LINKSTS_BUSY, 0,
                       250000)) {
                printf("pcie: Port failed to become idle (2) on %s\n", bridge);
                return -1;
            }

            udelay(1000);

            write32(state->port_ltssm_base[port] + 0x10, 0x2);
            write32(state->port_ltssm_base[port] + 0x1c, 0x4);
            set32(state->port_ltssm_base[port] + 0x20, 0x2);
            write32(state->port_ltssm_base[port] + 0x14, 0x1);
        }

        /* Make Designware PCIe Core registers writable. */
        set32(config_base + DWC_DBI_RO_WR, DWC_DBI_RO_WR_EN);

        if (tunables_apply_local_addr(bridge, "pcie-rc-tunables", config_base)) {
            printf("pcie: Error applying %s for %s\n", "pcie-rc-tunables", bridge);
            return -1;
        }
        if (tunables_apply_local_addr(bridge, "pcie-rc-gen3-shadow-tunables", config_base)) {
            printf("pcie: Error applying %s for %s\n", "pcie-rc-gen3-shadow-tunables", bridge);
            return -1;
        }
        if (tunables_apply_local_addr(bridge, "pcie-rc-gen4-shadow-tunables", config_base)) {
            printf("pcie: Error applying %s for %s\n", "pcie-rc-gen4-shadow-tunables", bridge);
            return -1;
        }

        u32 max_speed;
        if (ADT_GETPROP(adt, bridge_offset, "maximum-link-speed", &max_speed) >= 0) {
            /* Some devices override "maximum-link-speed" in the device child nodes.
             * The property used for the link speed seems to be ad-hoc made up.
             * The 10 GB ethernet adapter uses "target-link-speed" and the SD card
             * reader uses "expected-link-speed". Assume that PCIe link speed override
             * resides in the first (only?) child node.
             */
            if (max_speed == 1) {
                int np = adt_first_child_offset(adt, bridge_offset);
                if (np >= 0) {
                    int target_speed;
                    if (ADT_GETPROP(adt, np, "target-link-speed", &target_speed) >= 0 &&
                        target_speed > 0) {
                        max_speed = target_speed;
                    } else if (ADT_GETPROP(adt, np, "expected-link-speed", &target_speed) >= 0 &&
                               target_speed > 0) {
                        max_speed = target_speed;
                    }
                }
            }

            printf("pcie: Port %d max speed = %d\n", port, max_speed);

            if (max_speed == 0) {
                printf("pcie: Invalid max-speed\n");
                return -1;
            }

            mask32(config_base + PCIE_CAP_BASE + PCIE_LNKCAP, PCIE_LNKCAP_SLS,
                   FIELD_PREP(PCIE_LNKCAP_SLS, max_speed));

            mask32(config_base + PCIE_CAP_BASE + PCIE_LNKCAP2, PCIE_LNKCAP2_SLS,
                   FIELD_PREP(PCIE_LNKCAP2_SLS, (1 << max_speed) - 1));

            mask16(config_base + PCIE_CAP_BASE + PCIE_LNKCTL2, PCIE_LNKCTL2_TLS,
                   FIELD_PREP(PCIE_LNKCTL2_TLS, max_speed));

            set32(config_base + DWC_DBI_LINK_WIDTH_SPEED_CONTROL, DWC_DBI_SPEED_CHANGE);
        }

        /* Max link width */
        mask32(config_base + DWC_DBI_PORT_LINK_CONTROL, DWC_DBI_PORT_LINK_MODE,
               FIELD_PREP(DWC_DBI_PORT_LINK_MODE, lane_mode));
        mask32(config_base + DWC_DBI_LINK_WIDTH_SPEED_CONTROL, DWC_DBI_LINK_WIDTH,
               FIELD_PREP(DWC_DBI_LINK_WIDTH, link_width));
        mask32(config_base + PCIE_CAP_BASE + PCIE_LNKCAP, PCIE_LNKCAP_MLW,
               FIELD_PREP(PCIE_LNKCAP_MLW, link_width));

        /* Make Designware PCIe Core registers readonly. */
        clear32(config_base + DWC_DBI_RO_WR, DWC_DBI_RO_WR_EN);

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->type == APCIE_T6031) {
            write32(state->port_base[port] + 0x4020, 0x3);
            if (state->port_intr2axi_base[port])
                write32(state->port_intr2axi_base[port] + 0x80, 0x1);

            clear32(state->rc_base + 0x3c, 0x1);
            for (int i = 0; i < 32; i++)
                write32(state->port_base[port] + APCIE_T602X_PORT_MSIMAP + 4 * i, 0x80000000 | i);
        }

        read32(state->port_base[port] + APCIE_PORT_LINKSTS);

        /* Move to the next PCIe device on this bus. */
        config_base += (1 << 15);
    }

    printf("pcie: Initialized controller %d\n", controller);
    state->initialized = true;

    return 0;
}

int pcie_init(void)
{
    bool success = false;

    if (pcie_initialized)
        return 0;

    success |= pcie_init_controller(APCIE, "/arm-io/apcie") == 0;
    success |= pcie_init_controller(APCIE, "/arm-io/apcie0") == 0;
    success |= pcie_init_controller(APCIE_GE0, "/arm-io/apcie-ge0") == 0;
    success |= pcie_init_controller(APCIE_GE1, "/arm-io/apcie-ge1") == 0;

    if (success)
        pcie_initialized = true;

    return success ? 0 : -1;
}

int pcie_shutdown(void)
{
    if (!pcie_initialized)
        return 0;

    for (u32 controller = 0; controller < NUM_CONTROLLERS; controller++) {
        struct state *state = &controllers[controller];

        if (!state->initialized)
            continue;

        for (u32 port = 0; port < state->port_count; port++) {
            if (state->pcie_regs->type == APCIE_T602X)
                clear32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);
            else
                clear32(state->port_base[port] + APCIE_PORT_RESET, APCIE_PORT_RESET_DIS);
            clear32(state->port_base[port] + APCIE_PORT_APPCLK, APCIE_PORT_APPCLK_EN);
        }

        for (int phy = 0; phy < state->num_phys; phy++) {
            clear32(state->phy_base[phy] + APCIE_PHY_CTRL, state->pcie_regs->phy_ctrl_reset);
            clear32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1REQ);
            clear32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0REQ);
        }

        state->initialized = false;
    }

    pcie_initialized = false;
    printf("pcie: Shutdown.\n");

    return 0;
}

void pcie_mark_uninitialized(void)
{
    for (u32 controller = 0; controller < NUM_CONTROLLERS; controller++)
        controllers[controller].initialized = false;
    pcie_initialized = false;
}

static struct {
    uintptr_t gp_ps;
    uintptr_t sys_gp_ps;
    uintptr_t sys_gp_ocla_ps;
    uintptr_t st_ps;
    uintptr_t sys_st_ps;
    uintptr_t sys_st_ocla_ps;
    uintptr_t phy_sw_ps;
    uintptr_t st0_aus5_aon_ps;
    uintptr_t st0_aus5_ps;
    uintptr_t ans_ps;
    bool valid;
} pcie_pm_doms;

static void pcie_init_pm_domains(void)
{
    if (pcie_pm_doms.valid)
        return;

    pcie_pm_doms.gp_ps = pmgr_get_device_addr(0, "APCIE_GP");
    pcie_pm_doms.sys_gp_ps = pmgr_get_device_addr(0, "APCIE_SYS_GP");
    pcie_pm_doms.sys_gp_ocla_ps = pmgr_get_device_addr(0, "SYS_GP_OCLA");
    pcie_pm_doms.st_ps = pmgr_get_device_addr(0, "APCIE_ST");
    pcie_pm_doms.sys_st_ps = pmgr_get_device_addr(0, "APCIE_SYS_ST");
    pcie_pm_doms.sys_st_ocla_ps = pmgr_get_device_addr(0, "SYS_ST_OCLA");
    pcie_pm_doms.phy_sw_ps = pmgr_get_device_addr(0, "APCIE_PHY_SW");
    pcie_pm_doms.st0_aus5_aon_ps = pmgr_get_device_addr(0, "ST0_AUS5_AON");
    pcie_pm_doms.st0_aus5_ps = pmgr_get_device_addr(0, "ST0_AUS5");
    pcie_pm_doms.ans_ps = pmgr_get_device_addr(0, "ANS");
    pcie_pm_doms.valid = true;
}

void pcie_suspend(void)
{
    struct state *st = &controllers[APCIE];

    pcie_init_pm_domains();
    if (!pcie_pm_doms.gp_ps)
        return;

    if (!pmgr_ps_is_off(pcie_pm_doms.gp_ps)) {
        pmgr_ps_raise(pcie_pm_doms.gp_ps);
        pmgr_ps_raise(pcie_pm_doms.sys_gp_ps);
        pmgr_ps_raise(pcie_pm_doms.st_ps);
        pmgr_ps_raise(pcie_pm_doms.sys_st_ps);

        if (!st->saved_cio3_ok && st->cio3_base) {
            if (st->axi_base) {
                st->saved_axi_en0 = read32(st->axi_base + 0x104ULL);
                st->saved_axi_en1 = read32(st->axi_base + 0x108ULL);
            }
            for (u32 i = 0; i < 68U; i++)
                st->saved_cio3[i] = read32(st->cio3_base + (u64)i * 4ULL);
            st->saved_cio3_ok = true;
            dc_civac_range(st, sizeof(*st));
            sysop("dsb sy");
        }

        /* 1. Shut down Gen-4 APCIE PHY cleanly before power-gating */
        if (pcie_pm_doms.phy_sw_ps && st->phy_base[0] &&
            !pmgr_ps_is_off(pcie_pm_doms.phy_sw_ps)) {
            pmgr_ps_raise(pcie_pm_doms.phy_sw_ps);
            if (pcie_pm_doms.st0_aus5_ps) {
                pmgr_ps_raise(pcie_pm_doms.st0_aus5_aon_ps);
                pmgr_ps_raise(pcie_pm_doms.st0_aus5_ps);
            }
            const u64 ctrl = st->phy_base[0] + APCIE_PHY_CTRL;
            const u64 run = st->phy_base[0] + 4ULL;
            const u64 phy_ip = st->phy_ip_base[0];

            set32(ctrl, BIT(27));
            sysop("dsb sy");
            udelay(10);

            clear32(phy_ip + 0x38ULL, 3U << 26);
            set32(phy_ip + 0x8cULL, 0xfU << 24);
            sysop("dsb sy");
            udelay(5);

            set32(ctrl, APCIE_PHY_CTRL_RESET_T8132);
            sysop("dsb sy");
            udelay(2);

            clear32(ctrl, APCIE_PHY_CTRL_CLK1REQ);
            sysop("dsb sy");
            poll32(ctrl, APCIE_PHY_CTRL_CLK1ACK, 0, 50000);
            udelay(2);

            clear32(ctrl, APCIE_PHY_CTRL_CLK0REQ);
            sysop("dsb sy");
            poll32(ctrl, APCIE_PHY_CTRL_CLK0ACK, 0, 50000);
            udelay(2);

            if (pcie_pm_doms.st0_aus5_ps) {
                pmgr_ps_lower(pcie_pm_doms.st0_aus5_ps);
                pmgr_ps_lower(pcie_pm_doms.st0_aus5_aon_ps);
            }

            clear32(ctrl, BIT(27));
            sysop("dsb sy");
            udelay(10);

            clear32(run, BIT(4));
            clear32(run, BIT(0));
            sysop("dsb sy");
        } else if (pcie_pm_doms.st0_aus5_ps) {
            pmgr_ps_lower(pcie_pm_doms.st0_aus5_ps);
            pmgr_ps_lower(pcie_pm_doms.st0_aus5_aon_ps);
        }
        if (pcie_pm_doms.phy_sw_ps)
            pmgr_ps_lower(pcie_pm_doms.phy_sw_ps);

        /* 2. Shut down pcieclkgen PLL */
        if (st->clkgen_base) {
            u64 clk = st->clkgen_base;
            mask32(clk, BIT(5), 3U << 3);
            mask32(clk, BIT(0), BIT(1));
            sysop("dsb sy");
            poll32(clk, BIT(31), 0, 20000);
            set32(clk, BIT(2));
            mask32(clk, BIT(1), BIT(0));
            sysop("dsb sy");
        }

        if (pcie_pm_doms.sys_st_ocla_ps)
            pmgr_ps_lower(pcie_pm_doms.sys_st_ocla_ps);
        pmgr_ps_lower(pcie_pm_doms.sys_st_ps);
        pmgr_ps_lower(pcie_pm_doms.st_ps);
        if (st->axi_base) {
            clear32(st->axi_base + 0x104ULL, 1U);
            clear32(st->axi_base + 0x108ULL, 7U);
            sysop("dsb sy");
        }
        if (pcie_pm_doms.sys_gp_ocla_ps)
            pmgr_ps_lower(pcie_pm_doms.sys_gp_ocla_ps);
        pmgr_ps_lower(pcie_pm_doms.sys_gp_ps);
        pmgr_ps_lower(pcie_pm_doms.gp_ps);
    } else if (pcie_pm_doms.st0_aus5_ps) {
        pmgr_ps_lower(pcie_pm_doms.st0_aus5_ps);
        pmgr_ps_lower(pcie_pm_doms.st0_aus5_aon_ps);
    }

    if (pcie_pm_doms.ans_ps)
        pmgr_ps_lower(pcie_pm_doms.ans_ps);
}

void pcie_resume_domains(void)
{
    struct state *st = &controllers[APCIE];

    pcie_init_pm_domains();

    if (pcie_pm_doms.ans_ps)
        pmgr_ps_raise(pcie_pm_doms.ans_ps);

    if (!pcie_pm_doms.gp_ps)
        return;

    pmgr_ps_raise(pcie_pm_doms.gp_ps);
    pmgr_ps_raise(pcie_pm_doms.sys_gp_ps);
    if (pcie_pm_doms.sys_gp_ocla_ps)
        pmgr_ps_raise(pcie_pm_doms.sys_gp_ocla_ps);
    sysop("dsb sy");

    if (st->axi_base) {
        int apcie_node = adt ? adt_path_offset(adt, "/arm-io/apcie") : -1;
        if (apcie_node >= 0 && adt_getprop(adt, apcie_node, "apcie-axi2af-tunables", NULL))
            tunables_apply_local_addr("/arm-io/apcie", "apcie-axi2af-tunables", st->axi_base);
        u32 axi0 = st->saved_axi_en0 ? st->saved_axi_en0 : 0x00010003U;
        u32 axi1 = st->saved_axi_en1 ? st->saved_axi_en1 : 0x000413b1U;
        write32(st->axi_base + 0x100ULL, 0x000000ffU);
        write32(st->axi_base + 0x104ULL, axi0);
        write32(st->axi_base + 0x108ULL, axi1);
        sysop("dsb sy");

        if (st->pcie_regs && st->pcie_regs->type == APCIE_T8142 && st->port_base[0]) {
            u64 port0_status = st->port_base[0] + APCIE_PORT_STATUS;
            for (u32 retry = 0; retry < 24U && !(read32(port0_status) & BIT(2)); retry++) {
                write32(st->axi_base + 0x104ULL, axi0 & ~1U);
                write32(st->axi_base + 0x108ULL, axi1 & ~7U);
                sysop("dsb sy");
                if (pcie_pm_doms.sys_gp_ocla_ps)
                    pmgr_ps_lower(pcie_pm_doms.sys_gp_ocla_ps);
                pmgr_ps_lower(pcie_pm_doms.sys_gp_ps);
                udelay(50);
                pmgr_ps_raise(pcie_pm_doms.sys_gp_ps);
                if (pcie_pm_doms.sys_gp_ocla_ps)
                    pmgr_ps_raise(pcie_pm_doms.sys_gp_ocla_ps);
                write32(st->axi_base + 0x100ULL, 0x000000ffU);
                write32(st->axi_base + 0x104ULL, axi0);
                write32(st->axi_base + 0x108ULL, axi1);
                sysop("dsb sy");
            }
        }
    }

    pmgr_ps_raise(pcie_pm_doms.st_ps);
    pmgr_ps_raise(pcie_pm_doms.sys_st_ps);
    if (pcie_pm_doms.sys_st_ocla_ps)
        pmgr_ps_raise(pcie_pm_doms.sys_st_ocla_ps);
    if (pcie_pm_doms.phy_sw_ps)
        pmgr_ps_raise(pcie_pm_doms.phy_sw_ps);
    if (pcie_pm_doms.st0_aus5_ps) {
        pmgr_ps_raise(pcie_pm_doms.st0_aus5_aon_ps);
        pmgr_ps_raise(pcie_pm_doms.st0_aus5_ps);
    }
    sysop("dsb sy");
}

void pcie_resume_clks(void)
{
    struct state *st = &controllers[APCIE];

    if (!st->cio3_base || !st->clkgen_base)
        return;

    /* Restore cio3pllcore & pcieclkgen if unlocked across S2R */
    u64 cio3 = st->cio3_base;
    u64 clk = st->clkgen_base;
    u32 clk_before = read32(clk);

    if (!(read32(cio3 + 0x34ULL) & BIT(31))) {
        int apcie_node = adt ? adt_path_offset(adt, "/arm-io/apcie") : -1;
        if (apcie_node >= 0 && adt_getprop(adt, apcie_node, "apcie-cio3pllcore-tunables", NULL))
            tunables_apply_local_addr("/arm-io/apcie", "apcie-cio3pllcore-tunables", cio3);
        if (st->saved_cio3_ok) {
            for (u32 i = 0; i < 68U; i++) {
                u32 off = i * 4U;
                if (off == 0x00U || off == 0x34U)
                    continue;
                if (read32(cio3 + off) != st->saved_cio3[i])
                    write32(cio3 + off, st->saved_cio3[i]);
            }
        }
        write32(cio3 + 0x00ULL, 0x00081f55U);
        write32(cio3 + 0x24ULL, 0x00000818U);
        write32(cio3 + 0x28ULL, 0x00000b18U);
        write32(cio3 + 0x4cULL, st->saved_cio3_ok ? st->saved_cio3[0x4c / 4] : 0x1f800093U);
        write32(cio3 + 0xe8ULL, 0x01024201U);
        sysop("dsb sy");
        poll32(cio3 + 0x34ULL, BIT(31), BIT(31), 10000);
    }

    if ((clk_before & 0x3ffU) != 0x239U) {
        write32(clk + 0x00ULL, 0x0000023dU);
        write32(clk + 0x04ULL, 0x80000030U);
        write32(clk + 0x00ULL, 0x00000239U);
        sysop("dsb sy");
        poll32(clk, BIT(31), 0, 10000);
        udelay(100);
        write32(clk + 0x00ULL, 0x00000239U);
        sysop("dsb sy");
        poll32(clk, BIT(31), 0, 10000);
        udelay(100);
    }
}
