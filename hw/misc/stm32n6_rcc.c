/*
 * STM32N6 reset and clock control (RCC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 * Register shell for the STM32N6 clock controller, laid out exactly like
 * RCC_TypeDef in the ST CMSIS device header stm32n657xx.h: a flat array
 * of RW words over the whole register span. The shell exists so that
 * STM32Cube HAL/LL and tinyusb start-up code runs to completion on the
 * machine:
 *
 *  - the clock-ready flags are OR'ed into every read of SR and CIFR, so
 *    every "while (!(SR & xRDY))" and "__HAL_RCC_GET_FLAG(...RDYF)" poll
 *    ends on its first iteration and no oscillator / PLL start-up can
 *    hang the guest;
 *  - the CMSIS RCC bit definitions contain no BUSY-style bits, so no
 *    poll that waits for a bit to clear can exist in this block;
 *  - the hardware's set / clear alias banks are honoured: CSR and CCR
 *    update the CR enable bits, STOPCSR and STOPCCR update STOPCR, and
 *    each *SR / *CR bank of the reset, enable and sleep-enable groups
 *    (0x0A08 .. 0x0ABC, 0x1208 .. 0x12BC, plus the PRIVCFG* / PUBCFG*
 *    banks) updates its plain register in the 0x0208 .. 0x02BC group,
 *    so drivers that release resets through the *CR banks see the
 *    control register follow;
 *  - dividers, muxes and the IC / CCI clock generation are stored but
 *    have no effect: the model produces no clocks of a defined
 *    frequency and models no clock security events, so the "irq" output
 *    is never asserted.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/memory.h"
#include "migration/vmstate.h"
#include "hw/misc/stm32n6_rcc.h"

/*
 * Word indices into the register array, one per RCC_TypeDef member
 * (offset / 4). Only the registers with modelled behaviour are named;
 * everything else in the window is plain RW.
 */
enum Stm32n6RccReg {
    RCC_CR                = 0x0000 / 4,
    RCC_SR                = 0x0004 / 4,
    RCC_STOPCR            = 0x0008 / 4,
    RCC_CFGR1             = 0x0020 / 4,
    RCC_CFGR2             = 0x0024 / 4,
    RCC_BDCR              = 0x002C / 4,
    RCC_HWRSR             = 0x0030 / 4,
    RCC_RSR               = 0x0034 / 4,
    RCC_LSECFGR           = 0x0040 / 4,
    RCC_MSICFGR           = 0x0044 / 4,
    RCC_HSICFGR           = 0x0048 / 4,
    RCC_HSIMCR            = 0x004C / 4,
    RCC_HSIMSR            = 0x0050 / 4,
    RCC_HSECFGR           = 0x0054 / 4,
    RCC_PLL1CFGR1         = 0x0080 / 4,
    RCC_PLL2CFGR1         = 0x0090 / 4,
    RCC_PLL3CFGR1         = 0x00A0 / 4,
    RCC_PLL4CFGR1         = 0x00B0 / 4,
    RCC_IC1CFGR           = 0x00C4 / 4,
    RCC_CIER              = 0x0124 / 4,
    RCC_CIFR              = 0x0128 / 4,
    RCC_CICR              = 0x012C / 4,
    RCC_CCIPR1            = 0x0144 / 4,
    RCC_MISCRSTR          = 0x0208 / 4,
    RCC_MEMRSTR           = 0x020C / 4,
    RCC_AHB1RSTR          = 0x0210 / 4,
    RCC_AHB2RSTR          = 0x0214 / 4,
    RCC_AHB3RSTR          = 0x0218 / 4,
    RCC_AHB4RSTR          = 0x021C / 4,
    RCC_AHB5RSTR          = 0x0220 / 4,
    RCC_APB1RSTR1         = 0x0224 / 4,
    RCC_APB1RSTR2         = 0x0228 / 4,
    RCC_APB2RSTR          = 0x022C / 4,
    RCC_APB4RSTR1         = 0x0234 / 4,
    RCC_APB4RSTR2         = 0x0238 / 4,
    RCC_APB5RSTR          = 0x023C / 4,
    RCC_DIVENR            = 0x0240 / 4,
    RCC_BUSENR            = 0x0244 / 4,
    RCC_MISCENR           = 0x0248 / 4,
    RCC_MEMENR            = 0x024C / 4,
    RCC_AHB1ENR           = 0x0250 / 4,
    RCC_AHB2ENR           = 0x0254 / 4,
    RCC_AHB3ENR           = 0x0258 / 4,
    RCC_AHB4ENR           = 0x025C / 4,
    RCC_AHB5ENR           = 0x0260 / 4,
    RCC_APB1ENR1          = 0x0264 / 4,
    RCC_APB1ENR2          = 0x0268 / 4,
    RCC_APB2ENR           = 0x026C / 4,
    RCC_APB3ENR           = 0x0270 / 4,
    RCC_APB4ENR1          = 0x0274 / 4,
    RCC_APB4ENR2          = 0x0278 / 4,
    RCC_APB5ENR           = 0x027C / 4,
    RCC_BUSLPENR          = 0x0284 / 4,
    RCC_MISCLPENR         = 0x0288 / 4,
    RCC_MEMLPENR          = 0x028C / 4,
    RCC_AHB1LPENR         = 0x0290 / 4,
    RCC_AHB2LPENR         = 0x0294 / 4,
    RCC_AHB3LPENR         = 0x0298 / 4,
    RCC_AHB4LPENR         = 0x029C / 4,
    RCC_AHB5LPENR         = 0x02A0 / 4,
    RCC_APB1LPENR1        = 0x02A4 / 4,
    RCC_APB1LPENR2        = 0x02A8 / 4,
    RCC_APB2LPENR         = 0x02AC / 4,
    RCC_APB3LPENR         = 0x02B0 / 4,
    RCC_APB4LPENR1        = 0x02B4 / 4,
    RCC_APB4LPENR2        = 0x02B8 / 4,
    RCC_APB5LPENR         = 0x02BC / 4,
    RCC_SECCFGR0          = 0x0780 / 4,
    RCC_PRIVCFGR0         = 0x0784 / 4,
    RCC_LOCKCFGR0         = 0x0788 / 4,
    RCC_PUBCFGR0          = 0x078C / 4,
    RCC_SECCFGR1          = 0x0790 / 4,
    RCC_PRIVCFGR1         = 0x0794 / 4,
    RCC_LOCKCFGR1         = 0x0798 / 4,
    RCC_PUBCFGR1          = 0x079C / 4,
    RCC_SECCFGR2          = 0x07A0 / 4,
    RCC_PRIVCFGR2         = 0x07A4 / 4,
    RCC_LOCKCFGR2         = 0x07A8 / 4,
    RCC_PUBCFGR2          = 0x07AC / 4,
    RCC_SECCFGR3          = 0x07B0 / 4,
    RCC_PRIVCFGR3         = 0x07B4 / 4,
    RCC_LOCKCFGR3         = 0x07B8 / 4,
    RCC_PUBCFGR3          = 0x07BC / 4,
    RCC_SECCFGR4          = 0x07C0 / 4,
    RCC_PRIVCFGR4         = 0x07C4 / 4,
    RCC_LOCKCFGR4         = 0x07C8 / 4,
    RCC_PUBCFGR4          = 0x07CC / 4,
    RCC_PUBCFGR5          = 0x07D0 / 4,
    RCC_CSR               = 0x0800 / 4,
    RCC_STOPCSR           = 0x0808 / 4,
    RCC_MISCRSTSR         = 0x0A08 / 4,
    RCC_MEMRSTSR          = 0x0A0C / 4,
    RCC_AHB1RSTSR         = 0x0A10 / 4,
    RCC_AHB2RSTSR         = 0x0A14 / 4,
    RCC_AHB3RSTSR         = 0x0A18 / 4,
    RCC_AHB4RSTSR         = 0x0A1C / 4,
    RCC_AHB5RSTSR         = 0x0A20 / 4,
    RCC_APB1RSTSR1        = 0x0A24 / 4,
    RCC_APB1RSTSR2        = 0x0A28 / 4,
    RCC_APB2RSTSR         = 0x0A2C / 4,
    RCC_APB4RSTSR1        = 0x0A34 / 4,
    RCC_APB4RSTSR2        = 0x0A38 / 4,
    RCC_APB5RSTSR         = 0x0A3C / 4,
    RCC_DIVENSR           = 0x0A40 / 4,
    RCC_BUSENSR           = 0x0A44 / 4,
    RCC_MISCENSR          = 0x0A48 / 4,
    RCC_MEMENSR           = 0x0A4C / 4,
    RCC_AHB1ENSR          = 0x0A50 / 4,
    RCC_AHB2ENSR          = 0x0A54 / 4,
    RCC_AHB3ENSR          = 0x0A58 / 4,
    RCC_AHB4ENSR          = 0x0A5C / 4,
    RCC_AHB5ENSR          = 0x0A60 / 4,
    RCC_APB1ENSR1         = 0x0A64 / 4,
    RCC_APB1ENSR2         = 0x0A68 / 4,
    RCC_APB2ENSR          = 0x0A6C / 4,
    RCC_APB3ENSR          = 0x0A70 / 4,
    RCC_APB4ENSR1         = 0x0A74 / 4,
    RCC_APB4ENSR2         = 0x0A78 / 4,
    RCC_APB5ENSR          = 0x0A7C / 4,
    RCC_BUSLPENSR         = 0x0A84 / 4,
    RCC_MISCLPENSR        = 0x0A88 / 4,
    RCC_MEMLPENSR         = 0x0A8C / 4,
    RCC_AHB1LPENSR        = 0x0A90 / 4,
    RCC_AHB2LPENSR        = 0x0A94 / 4,
    RCC_AHB3LPENSR        = 0x0A98 / 4,
    RCC_AHB4LPENSR        = 0x0A9C / 4,
    RCC_AHB5LPENSR        = 0x0AA0 / 4,
    RCC_APB1LPENSR1       = 0x0AA4 / 4,
    RCC_APB1LPENSR2       = 0x0AA8 / 4,
    RCC_APB2LPENSR        = 0x0AAC / 4,
    RCC_APB3LPENSR        = 0x0AB0 / 4,
    RCC_APB4LPENSR1       = 0x0AB4 / 4,
    RCC_APB4LPENSR2       = 0x0AB8 / 4,
    RCC_APB5LPENSR        = 0x0ABC / 4,
    RCC_PRIVCFGSR0        = 0x0F84 / 4,
    RCC_PUBCFGSR0         = 0x0F8C / 4,
    RCC_PRIVCFGSR1        = 0x0F94 / 4,
    RCC_PUBCFGSR1         = 0x0F9C / 4,
    RCC_PRIVCFGSR2        = 0x0FA4 / 4,
    RCC_PUBCFGSR2         = 0x0FAC / 4,
    RCC_PRIVCFGSR3        = 0x0FB4 / 4,
    RCC_PUBCFGSR3         = 0x0FBC / 4,
    RCC_PRIVCFGSR4        = 0x0FC4 / 4,
    RCC_PUBCFGSR4         = 0x0FCC / 4,
    RCC_PUBCFGSR5         = 0x0FD0 / 4,
    RCC_CCR               = 0x1000 / 4,
    RCC_STOPCCR           = 0x1008 / 4,
    RCC_MISCRSTCR         = 0x1208 / 4,
    RCC_MEMRSTCR          = 0x120C / 4,
    RCC_AHB1RSTCR         = 0x1210 / 4,
    RCC_AHB2RSTCR         = 0x1214 / 4,
    RCC_AHB3RSTCR         = 0x1218 / 4,
    RCC_AHB4RSTCR         = 0x121C / 4,
    RCC_AHB5RSTCR         = 0x1220 / 4,
    RCC_APB1RSTCR1        = 0x1224 / 4,
    RCC_APB1RSTCR2        = 0x1228 / 4,
    RCC_APB2RSTCR         = 0x122C / 4,
    RCC_APB4RSTCR1        = 0x1234 / 4,
    RCC_APB4RSTCR2        = 0x1238 / 4,
    RCC_APB5RSTCR         = 0x123C / 4,
    RCC_DIVENCR           = 0x1240 / 4,
    RCC_BUSENCR           = 0x1244 / 4,
    RCC_MISCENCR          = 0x1248 / 4,
    RCC_MEMENCR           = 0x124C / 4,
    RCC_AHB1ENCR          = 0x1250 / 4,
    RCC_AHB2ENCR          = 0x1254 / 4,
    RCC_AHB3ENCR          = 0x1258 / 4,
    RCC_AHB4ENCR          = 0x125C / 4,
    RCC_AHB5ENCR          = 0x1260 / 4,
    RCC_APB1ENCR1         = 0x1264 / 4,
    RCC_APB1ENCR2         = 0x1268 / 4,
    RCC_APB2ENCR          = 0x126C / 4,
    RCC_APB3ENCR          = 0x1270 / 4,
    RCC_APB4ENCR1         = 0x1274 / 4,
    RCC_APB4ENCR2         = 0x1278 / 4,
    RCC_APB5ENCR          = 0x127C / 4,
    RCC_BUSLPENCR         = 0x1284 / 4,
    RCC_MISCLPENCR        = 0x1288 / 4,
    RCC_MEMLPENCR         = 0x128C / 4,
    RCC_AHB1LPENCR        = 0x1290 / 4,
    RCC_AHB2LPENCR        = 0x1294 / 4,
    RCC_AHB3LPENCR        = 0x1298 / 4,
    RCC_AHB4LPENCR        = 0x129C / 4,
    RCC_AHB5LPENCR        = 0x12A0 / 4,
    RCC_APB1LPENCR1       = 0x12A4 / 4,
    RCC_APB1LPENCR2       = 0x12A8 / 4,
    RCC_APB2LPENCR        = 0x12AC / 4,
    RCC_APB3LPENCR        = 0x12B0 / 4,
    RCC_APB4LPENCR1       = 0x12B4 / 4,
    RCC_APB4LPENCR2       = 0x12B8 / 4,
    RCC_APB5LPENCR        = 0x12BC / 4,
    RCC_PRIVCFGCR0        = 0x1784 / 4,
    RCC_PUBCFGCR0         = 0x178C / 4,
    RCC_PRIVCFGCR1        = 0x1794 / 4,
    RCC_PUBCFGCR1         = 0x179C / 4,
    RCC_PRIVCFGCR2        = 0x17A4 / 4,
    RCC_PUBCFGCR2         = 0x17AC / 4,
    RCC_PRIVCFGCR3        = 0x17B4 / 4,
    RCC_PUBCFGCR3         = 0x17BC / 4,
    RCC_PRIVCFGCR4        = 0x17C4 / 4,
    RCC_PUBCFGCR4         = 0x17CC / 4,
    RCC_PUBCFGCR5         = 0x17D0 / 4,

    RCC_NUM_REGS          = STM32N6_RCC_MMIO_SIZE / 4,
};

/*
 * Clock-ready flags, hardwired to 1 at read time so that every HAL/LL
 * start-up poll terminates. Derived from the CMSIS mask macros:
 *
 * SR   (0x0004): RCC_SR_LSIRDY 0x1, LSERDY 0x2, MSIRDY 0x4, HSIRDY 0x8,
 *                HSERDY 0x10, PLL1..4RDY 0x100 .. 0x800.
 * CIFR (0x0128): RCC_CIFR_*RDYF, the ready interrupt flags at the same
 *                bit positions; they read as 1 too, so a poll on
 *                __HAL_RCC_GET_FLAG(RCC_FLAG_..._RDYF) ends as well.
 *                The CSS flags in CIFR stay plain RW.
 */
static const uint32_t stm32n6_rcc_ready_mask[RCC_NUM_REGS] = {
    [RCC_SR]   = 0x00000F1F,
    [RCC_CIFR] = 0x00000F1F,
};

/* CR / CSR / CCR enable bits: LSI/LSE/MSI/HSI/HSEON, PLL1..4ON. */
#define RCC_ON_BITS  0x000000BF
/* STOPCR enable bits: MSISTOPEN, HSISTOPEN. */
#define RCC_STOPON_BITS  0x00000003

/*
 * CFGR1 switch-request / switch-status field pairs, per RM0486:
 * CPUSW [17:16] -> CPUSWS [21:20], SYSSW [25:24] -> SYSSWS [29:28].
 */
#define RCC_CFGR1_CPUSW_MASK    0x00030000
#define RCC_CFGR1_CPUSWS_MASK   0x00300000
#define RCC_CFGR1_SYSSW_MASK    0x03000000
#define RCC_CFGR1_SYSSWS_MASK   0x30000000

/*
 * Set / clear alias banks. A write of @set_reg ORs (masked by @wmask)
 * into @dst, a write of @clr_reg clears the same bits; both alias
 * registers read as 0. The status mirrors (*SR) act as set banks for
 * their plain control register, per the CMSIS register pairing.
 */
typedef struct STM32N6RccAlias {
    uint16_t dst;
    uint16_t set_reg;
    uint16_t clr_reg;
    uint32_t wmask;
} STM32N6RccAlias;

#define RCC_ALIAS(dst_, set_, clr_, wmask_) \
    { .dst = dst_, .set_reg = set_, .clr_reg = clr_, .wmask = wmask_ }

static const STM32N6RccAlias stm32n6_rcc_aliases[] = {
    RCC_ALIAS(RCC_CR,        RCC_CSR,        RCC_CCR,        RCC_ON_BITS),
    RCC_ALIAS(RCC_STOPCR,    RCC_STOPCSR,    RCC_STOPCCR,    RCC_STOPON_BITS),
    RCC_ALIAS(RCC_MISCRSTR,  RCC_MISCRSTSR,  RCC_MISCRSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_MEMRSTR,   RCC_MEMRSTSR,   RCC_MEMRSTCR,   UINT32_MAX),
    RCC_ALIAS(RCC_AHB1RSTR,  RCC_AHB1RSTSR,  RCC_AHB1RSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_AHB2RSTR,  RCC_AHB2RSTSR,  RCC_AHB2RSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_AHB3RSTR,  RCC_AHB3RSTSR,  RCC_AHB3RSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_AHB4RSTR,  RCC_AHB4RSTSR,  RCC_AHB4RSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_AHB5RSTR,  RCC_AHB5RSTSR,  RCC_AHB5RSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_APB1RSTR1, RCC_APB1RSTSR1, RCC_APB1RSTCR1, UINT32_MAX),
    RCC_ALIAS(RCC_APB1RSTR2, RCC_APB1RSTSR2, RCC_APB1RSTCR2, UINT32_MAX),
    RCC_ALIAS(RCC_APB2RSTR,  RCC_APB2RSTSR,  RCC_APB2RSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_APB4RSTR1, RCC_APB4RSTSR1, RCC_APB4RSTCR1, UINT32_MAX),
    RCC_ALIAS(RCC_APB4RSTR2, RCC_APB4RSTSR2, RCC_APB4RSTCR2, UINT32_MAX),
    RCC_ALIAS(RCC_APB5RSTR,  RCC_APB5RSTSR,  RCC_APB5RSTCR,  UINT32_MAX),
    RCC_ALIAS(RCC_DIVENR,    RCC_DIVENSR,    RCC_DIVENCR,    UINT32_MAX),
    RCC_ALIAS(RCC_BUSENR,    RCC_BUSENSR,    RCC_BUSENCR,    UINT32_MAX),
    RCC_ALIAS(RCC_MISCENR,   RCC_MISCENSR,   RCC_MISCENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_MEMENR,    RCC_MEMENSR,    RCC_MEMENCR,    UINT32_MAX),
    RCC_ALIAS(RCC_AHB1ENR,   RCC_AHB1ENSR,   RCC_AHB1ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_AHB2ENR,   RCC_AHB2ENSR,   RCC_AHB2ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_AHB3ENR,   RCC_AHB3ENSR,   RCC_AHB3ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_AHB4ENR,   RCC_AHB4ENSR,   RCC_AHB4ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_AHB5ENR,   RCC_AHB5ENSR,   RCC_AHB5ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_APB1ENR1,  RCC_APB1ENSR1,  RCC_APB1ENCR1,  UINT32_MAX),
    RCC_ALIAS(RCC_APB1ENR2,  RCC_APB1ENSR2,  RCC_APB1ENCR2,  UINT32_MAX),
    RCC_ALIAS(RCC_APB2ENR,   RCC_APB2ENSR,   RCC_APB2ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_APB3ENR,   RCC_APB3ENSR,   RCC_APB3ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_APB4ENR1,  RCC_APB4ENSR1,  RCC_APB4ENCR1,  UINT32_MAX),
    RCC_ALIAS(RCC_APB4ENR2,  RCC_APB4ENSR2,  RCC_APB4ENCR2,  UINT32_MAX),
    RCC_ALIAS(RCC_APB5ENR,   RCC_APB5ENSR,   RCC_APB5ENCR,   UINT32_MAX),
    RCC_ALIAS(RCC_BUSLPENR,  RCC_BUSLPENSR,  RCC_BUSLPENCR,  UINT32_MAX),
    RCC_ALIAS(RCC_MISCLPENR, RCC_MISCLPENSR, RCC_MISCLPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_MEMLPENR,  RCC_MEMLPENSR,  RCC_MEMLPENCR,  UINT32_MAX),
    RCC_ALIAS(RCC_AHB1LPENR, RCC_AHB1LPENSR, RCC_AHB1LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_AHB2LPENR, RCC_AHB2LPENSR, RCC_AHB2LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_AHB3LPENR, RCC_AHB3LPENSR, RCC_AHB3LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_AHB4LPENR, RCC_AHB4LPENSR, RCC_AHB4LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_AHB5LPENR, RCC_AHB5LPENSR, RCC_AHB5LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_APB1LPENR1, RCC_APB1LPENSR1, RCC_APB1LPENCR1, UINT32_MAX),
    RCC_ALIAS(RCC_APB1LPENR2, RCC_APB1LPENSR2, RCC_APB1LPENCR2, UINT32_MAX),
    RCC_ALIAS(RCC_APB2LPENR, RCC_APB2LPENSR, RCC_APB2LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_APB3LPENR, RCC_APB3LPENSR, RCC_APB3LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_APB4LPENR1, RCC_APB4LPENSR1, RCC_APB4LPENCR1, UINT32_MAX),
    RCC_ALIAS(RCC_APB4LPENR2, RCC_APB4LPENSR2, RCC_APB4LPENCR2, UINT32_MAX),
    RCC_ALIAS(RCC_APB5LPENR, RCC_APB5LPENSR, RCC_APB5LPENCR, UINT32_MAX),
    RCC_ALIAS(RCC_PRIVCFGR0, RCC_PRIVCFGSR0, RCC_PRIVCFGCR0, UINT32_MAX),
    RCC_ALIAS(RCC_PRIVCFGR1, RCC_PRIVCFGSR1, RCC_PRIVCFGCR1, UINT32_MAX),
    RCC_ALIAS(RCC_PRIVCFGR2, RCC_PRIVCFGSR2, RCC_PRIVCFGCR2, UINT32_MAX),
    RCC_ALIAS(RCC_PRIVCFGR3, RCC_PRIVCFGSR3, RCC_PRIVCFGCR3, UINT32_MAX),
    RCC_ALIAS(RCC_PRIVCFGR4, RCC_PRIVCFGSR4, RCC_PRIVCFGCR4, UINT32_MAX),
    RCC_ALIAS(RCC_PUBCFGR0,  RCC_PUBCFGSR0,  RCC_PUBCFGCR0,  UINT32_MAX),
    RCC_ALIAS(RCC_PUBCFGR1,  RCC_PUBCFGSR1,  RCC_PUBCFGCR1,  UINT32_MAX),
    RCC_ALIAS(RCC_PUBCFGR2,  RCC_PUBCFGSR2,  RCC_PUBCFGCR2,  UINT32_MAX),
    RCC_ALIAS(RCC_PUBCFGR3,  RCC_PUBCFGSR3,  RCC_PUBCFGCR3,  UINT32_MAX),
    RCC_ALIAS(RCC_PUBCFGR4,  RCC_PUBCFGSR4,  RCC_PUBCFGCR4,  UINT32_MAX),
    RCC_ALIAS(RCC_PUBCFGR5,  RCC_PUBCFGSR5,  RCC_PUBCFGCR5,  UINT32_MAX),
};

static uint64_t stm32n6_rcc_read(void *opaque, hwaddr addr, unsigned size)
{
    Stm32n6RccState *s = opaque;
    uint32_t reg = addr / 4;

    if (reg >= RCC_NUM_REGS) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad read at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return 0;
    }
    return s->regs[reg] | stm32n6_rcc_ready_mask[reg];
}

static void stm32n6_rcc_write(void *opaque, hwaddr addr, uint64_t value,
                              unsigned size)
{
    Stm32n6RccState *s = opaque;
    uint32_t v = (uint32_t)value;
    uint32_t reg = addr / 4;
    unsigned n;

    if (reg >= RCC_NUM_REGS) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad write at 0x%"
                      HWADDR_PRIx "\n", __func__, addr);
        return;
    }

    for (n = 0; n < ARRAY_SIZE(stm32n6_rcc_aliases); n++) {
        const STM32N6RccAlias *a = &stm32n6_rcc_aliases[n];

        if (reg == a->set_reg) {
            s->regs[a->dst] |= v & a->wmask;
            return;
        }
        if (reg == a->clr_reg) {
            s->regs[a->dst] &= ~(v & a->wmask);
            return;
        }
    }
    s->regs[reg] = v;
    if (reg == RCC_CFGR1) {
        /*
         * Clock switching is instantaneous: the SWS status follows SW,
         * shifted up by one nibble (SYSSW [25:24] -> SYSSWS [29:28]).
         */
        uint32_t cfgr1 = v;

        cfgr1 = (cfgr1 & ~RCC_CFGR1_SYSSWS_MASK) |
                ((v & RCC_CFGR1_SYSSW_MASK) << 4);
        cfgr1 = (cfgr1 & ~RCC_CFGR1_CPUSWS_MASK) |
                ((v & RCC_CFGR1_CPUSW_MASK) << 4);
        s->regs[reg] = cfgr1;
    }
}

static const MemoryRegionOps stm32n6_rcc_ops = {
    .read = stm32n6_rcc_read,
    .write = stm32n6_rcc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
        .unaligned = false,
    },
};

static void stm32n6_rcc_reset_hold(Object *obj, ResetType type)
{
    Stm32n6RccState *s = STM32N6_RCC(obj);

    memset(s->regs, 0, sizeof(s->regs));
}

static const VMStateDescription vmstate_stm32n6_rcc = {
    .name = TYPE_STM32N6_RCC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Stm32n6RccState, RCC_NUM_REGS),
        VMSTATE_END_OF_LIST()
    }
};

static void stm32n6_rcc_init(Object *obj)
{
    Stm32n6RccState *s = STM32N6_RCC(obj);

    memory_region_init_io(&s->mmio, obj, &stm32n6_rcc_ops, s,
                          TYPE_STM32N6_RCC, STM32N6_RCC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
    qdev_init_gpio_out_named(DEVICE(obj), &s->irq, STM32N6_RCC_IRQ_NAME, 1);
}

static void stm32n6_rcc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "STM32N6 reset and clock control (RCC)";
    dc->vmsd = &vmstate_stm32n6_rcc;
    rc->phases.hold = stm32n6_rcc_reset_hold;
}

static const TypeInfo stm32n6_rcc_info = {
    .name = TYPE_STM32N6_RCC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Stm32n6RccState),
    .instance_init = stm32n6_rcc_init,
    .class_init = stm32n6_rcc_class_init,
};

static void stm32n6_rcc_register_types(void)
{
    type_register_static(&stm32n6_rcc_info);
}

type_init(stm32n6_rcc_register_types)
