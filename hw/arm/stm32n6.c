/*
 * STM32N6570-DK discovery board machine (ST STM32N6, Cortex-M55).
 *
 * Memory map per RM0486 / CMSIS stm32n657xx.h. Secure address aliases
 * (base + 0x10000000) and non-secure aliases map the same objects;
 * security attribution is not modeled. Boot ROM is not modeled: the
 * core boots from ITCM (secure vector table at 0x10000000), so -kernel
 * images should link their vector table there (the ITCM is also
 * aliased at 0x00000000 for the non-secure view).
 *
 * Modeled devices: USARTs (console on USART1), GPIO ports A-H,
 * HPDMA1/GPDMA1, TIMx timers (TIM1-18), LPTIM1-5, IWDG/WWDG,
 * XSPI1-3, SPI1-6, I2C1-4, FDCAN1-3 + clock calibration unit,
 * RTC, TAMP, CRC, RNG, DTS, VREFBUF, SDMMC1-2 + DLYB1-2, CSI,
 * ADC1-2, PWR, RCC, EXTI, SYSCFG, USB1 device controller
 * (+ CDC host proxy). Other peripheral windows decode as
 * unimplemented devices.
 *
 * Machine property:
 *   gpio-input-file="path"  lines "PORT PIN VALUE" (e.g. "A 3 1")
 *   drive the corresponding GPIO input lines at machine start.
 *   cdc-socket="SPEC"   bridge the USB1 CDC gadget to a chardev via an
 *   in-QEMU CDC host proxy: ":PORT" (TCP server on lo), "chr:ID"
 *   (existing -chardev), or any comma-free qemu_chr_new spec.
 *   pwm="A0:TIM2:1;B1:TIM5:2" routes timer OC channel waveforms onto
 *   GPIO pads (AF-mode IDR reads the channel); parsed at machine init.
 *   boot-base=0xNNNNNNNN moves the CM55 secure vector base away from
 *   the default ITCM boot at 0x10000000, e.g. 0x70000000 to execute an
 *   SB image XIP from the XSPI2 window (pair it with xspi2-size=NN).
 *
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "chardev/char.h"
#include "hw/arm/armv7m.h"
#include "hw/arm/stm32n6.h"
#include "hw/char/stm32n6_usart.h"
#include "hw/core/or-irq.h"
#include "hw/core/irq.h"
#include "hw/dma/stm32n6_dma.h"
#include "hw/timer/stm32n6_tim.h"
#include "hw/timer/stm32n6_lptim.h"
#include "hw/watchdog/stm32n6_iwdg.h"
#include "hw/watchdog/stm32n6_wwdg.h"
#include "hw/gpio/stm32n6_gpio.h"
#include "hw/misc/stm32n6_csi.h"
#include "hw/misc/stm32n6_pwr.h"
#include "hw/misc/pwm_motor.h"
#include "hw/misc/sheet-transport.h"
#include "hw/misc/stm32n6_rcc.h"
#include "hw/usb/hcd-dwc2.h"
#include "hw/usb/stm32n6_udc.h"
#include "hw/usb/cdc-proxy.h"
#include "hw/misc/stm32n6_usb.h"
#include "hw/misc/unimp.h"
#include "hw/misc/stm32n6_xspi.h"
#include "hw/adc/stm32n6_adc.h"
#include "hw/misc/stm32n6_exti.h"
#include "hw/misc/stm32n6_syscfg.h"
#include "hw/misc/stm32n6_crc.h"
#include "hw/misc/stm32n6_rng.h"
#include "hw/misc/stm32n6_dts.h"
#include "hw/misc/stm32n6_vrefbuf.h"
#include "hw/ssi/stm32n6_spi.h"
#include "hw/i2c/stm32n6_i2c.h"
#include "hw/misc/stm32n6_dlyb.h"
#include "hw/misc/stm32n6_tamp.h"
#include "hw/misc/stm32n6_fdcan.h"
#include "hw/rtc/stm32n6_rtc.h"
#include "hw/sd/stm32n6_sdmmc.h"
#include "hw/core/clock.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "migration/vmstate.h"
#include "qemu/units.h"
#include "system/address-spaces.h"
#include "system/system.h"
#include "hw/arm/boot.h"

#define STM32N6_ALIAS_OFFSET 0x10000000
#define N6_SYSCLK_HZ 1000000000

typedef struct N6RAMInfo {
    hwaddr base;       /* secure alias base */
    ram_addr_t size;
    const char *name;
} N6RAMInfo;

static const N6RAMInfo n6_rams[] = {
    { 0x10000000, 256 * KiB, "stm32n6.itcm" },
    { 0x30000000, 256 * KiB, "stm32n6.dtcmm" },
    { 0x34000000, 400 * KiB, "stm32n6.flexram" },
    { 0x34064000, 624 * KiB, "stm32n6.axisram1" },
    { 0x34100000, 1 * MiB,   "stm32n6.axisram2" },
    { 0x34200000, 448 * KiB, "stm32n6.axisram3" },
    { 0x34270000, 448 * KiB, "stm32n6.axisram4" },
    { 0x342e0000, 448 * KiB, "stm32n6.axisram5" },
    { 0x34350000, 448 * KiB, "stm32n6.axisram6" },
    { 0x343c0000, 256 * KiB, "stm32n6.axisram7-cacheaxi" },
    { 0x34400000, 128 * KiB, "stm32n6.axisram8-vencram" },
    { 0x38000000, 16 * KiB,  "stm32n6.ahbsram1" },
    { 0x38004000, 16 * KiB,  "stm32n6.ahbsram2" },
    { 0x3c000000, 8 * KiB,   "stm32n6.bkpsram" },
};

typedef struct N6USARTInfo {
    const char *name;
    hwaddr base;       /* non-secure */
    int irq;
    bool console;
} N6USARTInfo;

static const N6USARTInfo n6_usarts[] = {
    { "usart1",   0x42001000, 159, true },
    { "usart6",   0x42001400, 164, false },
    { "uart9",    0x42001800, 167, false },
    { "usart10",  0x42001c00, 168, false },
    { "usart2",   0x40004400, 160, false },
    { "usart3",   0x40004800, 161, false },
    { "uart4",    0x40004c00, 162, false },
    { "uart5",    0x40005000, 163, false },
    { "uart7",    0x40007800, 165, false },
    { "uart8",    0x40007c00, 166, false },
    { "lpuart1",  0x46000c00, 169, false },
};

typedef struct N6StubInfo {
    const char *name;
    hwaddr base;       /* non-secure */
    hwaddr size;
} N6StubInfo;

/*
 * Every STM32N6 peripheral or reserved register window that no model
 * claims, per RM0486 Table 3 (rows cross-checked against CMSIS
 * stm32n657xx.h). Decoding them as unimplemented devices keeps guest
 * probing from taking a precise bus fault; accesses log and read zero.
 * Windows belonging to modeled devices are excluded, as are the RAM
 * blocks (n6_rams), the FDCAN message RAM and the FMC/XSPI memory
 * apertures. Window bounds come from the table row (ns_base..ns_end),
 * with two adjustments: the EXTI row's 0x1000 bus slot is consumed by
 * the modeled device, so the adjacent reserved stub starts above it;
 * and "flash" has no base defined in CMSIS (controller registers
 * absent), so it stays a 0x400 defensive placeholder fitted inside
 * its reserved row, below GPION's base. The degenerate RM row at
 * 0x40010000 (start > end, size 0) cannot be mapped and is skipped.
 */
static const N6StubInfo n6_stubs[] = {
    /* APB1 */
    { "reserved1",   0x40002800,  0x400 },
    { "spdifrx",     0x40004000,  0x400 },
    { "i3c1",        0x40006000,  0x400 },
    { "i3c2",        0x40006400,  0x400 },
    { "reserved2",   0x40006800, 0x1000 },
    { "reserved3",   0x40008000, 0x1400 },
    { "mdios",       0x40009400,  0x400 },
    { "reserved4",   0x40009800,  0x800 },
    { "reserved5",   0x4000ac00, 0x1400 },
    { "reserved6",   0x4000ec00, 0x1000 },
    { "ucpd",        0x4000fc00,  0x400 },
    /* AHB1 */
    { "reserved49",  0x40020000, 0x1000 },
    { "reserved7",   0x40022400, 0xddc00 },
    { "reserved8",   0x40100000, 0x88000 },
    /* APB2 */
    { "reserved9",   0x42000800,  0x800 },
    { "reserved10",  0x42002000, 0x1000 },
    { "reserved11",  0x42003800,  0x400 },
    { "reserved12",  0x42005400,  0x400 },
    { "sai1",        0x42005800,  0x400 },
    { "sai2",        0x42005c00,  0x400 },
    { "reserved13",  0x42006000, 0x2000 },
    { "reserved14",  0x42008000, 0x8000 },
    /* AHB2 */
    { "reserved15",  0x42020000, 0x3000 },
    { "ramcfg",      0x42023000, 0x1000 },
    { "reserved16",  0x42024000, 0x1000 },
    { "mdf1",        0x42025000, 0x1000 },
    { "adf1",        0x42026000, 0x1000 },
    { "reserved17",  0x42027000, 0x19000 },
    /* APB3 */
    { "daprom",      0x44000000, 0x1000 }, /* DAP ROM table */
    { "dbgmcu",      0x44001000, 0x1000 },
    { "dftapb",      0x44002000,  0x400 }, /* DFT APB registers */
    { "reserved18",  0x44002400, 0xdc00 },
    /* AHB3 */
    { "hash",        0x44020400,  0x400 },
    { "cryp1",       0x44020800,  0x400 },
    { "reserved19",  0x44020c00,  0x400 },
    { "saes",        0x44021000,  0x400 },
    { "reserved20",  0x44021400,  0xc00 },
    { "pka",         0x44022000, 0x2000 }, /* PKA regs + RAM window */
    { "rifsc",       0x44024000, 0x1000 },
    { "iac",         0x44025000,  0x400 },
    { "reserved21",  0x44025400,  0xc00 },
    { "risaf1",      0x44026000, 0x1000 },
    { "risaf2",      0x44027000, 0x1000 },
    { "risaf3",      0x44028000, 0x1000 },
    { "risaf4",      0x44029000, 0x1000 },
    { "risaf5",      0x4402a000, 0x1000 },
    { "risaf6",      0x4402b000, 0x1000 },
    { "risaf7",      0x4402c000, 0x1000 },
    { "risaf8",      0x4402d000, 0x1000 },
    { "risaf9",      0x4402e000, 0x1000 },
    { "reserved22",  0x4402f000, 0x1000 },
    { "risaf11",     0x44030000, 0x1000 },
    { "risaf12",     0x44031000, 0x1000 },
    { "risaf13",     0x44032000, 0x1000 },
    { "risaf14",     0x44033000, 0x1000 },
    { "risaf15",     0x44034000, 0x1000 },
    { "risaf21",     0x44035000, 0x1000 },
    { "risaf22",     0x44036000, 0x1000 },
    { "risaf23",     0x44037000, 0x1000 },
    { "reserved23",  0x44038000, 0x8000 },
    /* APB4 */
    { "reserved24",  0x46000000,  0x800 },
    { "hdp",         0x46000800,  0x400 },
    { "reserved25",  0x46001000,  0x400 },
    { "reserved26",  0x46001800,  0x400 },
    { "reserved27",  0x46002000,  0x400 },
    { "reserved28",  0x46003400,  0x800 },
    { "reserved29",  0x46004c00, 0x3400 },
    { "bsec",        0x46009000, 0x1000 },
    { "reserved30",  0x4600b000, 0x1000 },
    { "reserved31",  0x4600c000, 0x4000 },
    /* AHB4 */
    { "reserved32",  0x46022000, 0x1000 },
    { "flash",       0x46023000,  0x400 },
    { "gpion",       0x46023400,  0x400 },
    { "gpioo",       0x46023800,  0x400 },
    { "gpiop",       0x46023c00,  0x400 },
    { "gpioq",       0x46024000,  0x400 },
    { "reserved33",  0x46024400,  0x400 },
    { "reserved34",  0x46025400, 0x2c00 }, /* reserved row after EXTI */
    { "reserved35",  0x4602a000, 0x6000 },
    /* APB5 */
    { "reserved36",  0x48000000, 0x1000 },
    { "ltdc",        0x48001000, 0x1000 },
    { "dcmipp",      0x48002000, 0x1000 },
    { "reserved37",  0x48003000, 0x1000 },
    { "gfxtim",      0x48004000, 0x1000 },
    { "venc",        0x48005000, 0x1000 },
    { "reserved38",  0x48008000, 0x8000 },
    /* AHB5 */
    { "dma2d",       0x48021000, 0x1000 },
    { "reserved39",  0x48022000, 0x1000 },
    { "jpeg",        0x48023000, 0x1000 },
    { "fmc",         0x48024000, 0x1000 }, /* regs only; aperture 0x60000000 */
    { "reserved40",  0x48026000,  0x400 }, /* XSPI1 delay block */
    { "pssi",        0x48026400,  0x400 },
    { "dcmi",        0x48028400,  0x400 },
    { "reserved41",  0x48028800, 0x1800 },
    { "reserved42",  0x4802b000,  0x400 }, /* XSPI2 delay block */
    { "xspim",       0x4802b400,  0x400 },
    { "mce1",        0x4802b800,  0x400 },
    { "mce2",        0x4802bc00,  0x400 },
    { "mce3",        0x4802c000,  0x400 },
    { "reserved43",  0x4802c400,  0xc00 },
    { "mce4",        0x4802e000,  0x400 },
    { "reserved44",  0x4802e400, 0x1c00 },
    { "gfxmmu",      0x48030000, 0x4000 },
    { "gpu2d",       0x48034000, 0x1000 },
    { "icache",      0x48035000,  0x400 },
    { "reserved45",  0x48035400,  0xc00 },
    { "eth1",        0x48036000, 0x1400 },
    { "reserved46",  0x48037400, 0x8800 },
    { "reserved47",  0x480c0400, 0x1f800 },
    { "cacheaxi",    0x480dfc00,  0x400 },
    { "npu",         0x480e0000, 0x20000 },
    { "reserved48",  0x48100000, 0x20000 },
};

static const struct GpioMap {
    const char *name;
    hwaddr base;
} n6_gpios[NUM_N6_GPIOS] = {
    { "gpioa", 0x46020000 }, { "gpiob", 0x46020400 },
    { "gpioc", 0x46020800 }, { "gpiod", 0x46020c00 },
    { "gpioe", 0x46021000 }, { "gpiof", 0x46021400 },
    { "gpiog", 0x46021800 }, { "gpioh", 0x46021c00 },
};

#define N6_HPDMA1_BASE  0x48020000
#define N6_GPDMA1_BASE  0x40021000
#define N6_HPDMA1_IRQ   68   /* channel n -> 68 + n */
#define N6_GPDMA1_IRQ   84   /* channel n -> 84 + n */
#define N6_DMA_CHANNELS 16

#define N6_RCC_BASE     0x46028000
#define N6_RCC_IRQ      14   /* RCC_S_IRQn (secure world) */

#define N6_PWR_BASE     0x46024800
#define N6_USB1_BASE    0x48040000
#define N6_USB2_BASE    0x48080000
#define N6_USB1_IRQ     177
#define N6_USB2_IRQ     178
#define N6_USBPHYC1_BASE 0x4803FC00
#define N6_USBPHYC2_BASE 0x480C0000

#define N6_CSI_BASE     0x48006000
#define N6_CSI_IRQ      47
#define N6_ADC1_BASE    0x40022000  /* ADC2 at +0x100, common at +0x300 */
#define N6_ADC12_IRQ    46          /* ADC1 & ADC2 shared line */
#define N6_XSPI_IRQ     170  /* xspi1..3 -> 170..172 */

#define N6_IWDG_BASE    0x46004800
#define N6_IWDG_IRQ     18   /* early wakeup interrupt */
#define N6_WWDG_BASE    0x40002C00
#define N6_WWDG_IRQ     19

#define N6_EXTI_BASE    0x46025000
#define N6_EXTI_IRQ     20   /* EXTI0..EXTI15 -> 20..35 */

#define N6_RTC_BASE     0x46004000
#define N6_RTC_IRQ      16   /* RTC_IRQn   <- "irq" line 0 (nonsecure) */
#define N6_RTC_S_IRQ    10   /* RTC_S_IRQn <- "irq" line 1 (secure)    */
#define N6_TAMP_BASE    0x46004400
#define N6_TAMP_IRQ     11   /* TAMP_IRQn: both pending views OR here */

#define N6_SDMMC1_BASE  0x48027000
#define N6_SDMMC2_BASE  0x48026800
#define N6_DLYB1_BASE   0x48028000  /* delay block of SDMMC1 */
#define N6_DLYB2_BASE   0x48026C00  /* delay block of SDMMC2 */
#define N6_SDMMC1_IRQ   174
#define N6_SDMMC2_IRQ   175

#define N6_FDCAN1_BASE  0x4000A000
#define N6_FDCAN2_BASE  0x4000A400
#define N6_FDCAN_CCU_BASE 0x4000A800
#define N6_FDCAN_RAM_BASE 0x4000C000 /* shared message RAM, 10 KiB */
#define N6_FDCAN3_BASE  0x4000E800
#define N6_FDCAN1_IRQ0  180  /* fdcanN_intr0/1_it -> 180..185 */
#define N6_FDCAN_CCU_IRQ 186 /* FDCAN_CU_IRQn */

static const struct XspiMap {
    hwaddr regs_base;  /* non-secure register block */
    hwaddr mem_base;   /* memory-mapped aperture */
} n6_xspis[3] = {
    { 0x48025000, 0x90000000 },
    { 0x4802a000, 0x70000000 },
    { 0x4802d000, 0x80000000 },
};

/* Map the same MMIO region at the secure alias address too. */
static void map_secure_alias(STM32N6MachineState *s, const char *name,
                             MemoryRegion *mr, hwaddr ns_base)
{
    MemoryRegion *alias = g_new(MemoryRegion, 1);

    memory_region_init_alias(alias, OBJECT(s), name, mr, 0,
                             memory_region_size(mr));
    memory_region_add_subregion(get_system_memory(),
                                ns_base + STM32N6_ALIAS_OFFSET, alias);
}

/*
 * Map a device MMIO region at its non-secure base plus the secure
 * alias, topping the bus slot up with an unimplemented device when the
 * modeled register block is smaller than the slot the bus assigns it
 * (DTS decodes a 0x200 block in a 0x1000 window, VREFBUF 0x100 in
 * 0x400) so the whole window keeps answering, as it did while these
 * windows were plain unimplemented stubs.
 */
static void map_mmio_window(STM32N6MachineState *s, const char *name,
                            SysBusDevice *sbd, hwaddr base, hwaddr window)
{
    MemoryRegion *mr = sysbus_mmio_get_region(sbd, 0);
    hwaddr size = memory_region_size(mr);

    sysbus_mmio_map(sbd, 0, base);
    map_secure_alias(s, name, mr, base);
    if (window > size) {
        g_autofree char *pad = g_strdup_printf("%s-pad", name);
        g_autofree char *pads = g_strdup_printf("%s-pads", name);

        create_unimplemented_device(pad, base + size, window - size);
        create_unimplemented_device(pads,
                                    base + size + STM32N6_ALIAS_OFFSET,
                                    window - size);
    }
}

static void stm32n6_apply_gpio_inputs(STM32N6MachineState *s)
{
    char *contents = NULL;
    gsize len;
    char **lines;

    if (!s->gpio_input_file) {
        return;
    }
    if (!g_file_get_contents(s->gpio_input_file, &contents, &len, NULL)) {
        error_report("stm32n6: cannot read gpio-input-file '%s'",
                     s->gpio_input_file);
        return;
    }
    lines = g_strsplit(contents, "\n", -1);
    for (int i = 0; lines[i]; i++) {
        char portch;
        int pin, val, port;

        /* "PORT PIN VALUE", whitespace-separated; PIN is decimal so
         * pins 10..15 are reachable (single-char scan truncated them) */
        if (sscanf(lines[i], " %c %d %d", &portch, &pin, &val) != 3) {
            continue;  /* blank/comment lines */
        }
        port = g_ascii_toupper(portch) - 'A';
        if (port < 0 || port >= NUM_N6_GPIOS || pin < 0 || pin > 15 ||
            (val != 0 && val != 1)) {
            error_report("stm32n6: bad gpio-input line '%s'", lines[i]);
            continue;
        }
        qemu_set_irq(qdev_get_gpio_in(s->gpio[port], pin), val);
    }
    g_strfreev(lines);
    g_free(contents);
}

/*
 * Timer subsystem per CMSIS stm32n657xx.h: the classic-ST-IP TIMx bank
 * (TIM1/TIM8 advanced-control with BRK/UP/TRG_COM/CC vectors, TIM2/TIM5
 * with 32-bit counters, TIM6/TIM7 basic with no channels) plus the five
 * LPTIMs and the two watchdogs. Kernel clock defaults (see the device
 * properties) can be overridden with -global stm32n6-tim.clk-hz=N,
 * -global stm32n6-lptim.clk-hz=N, -global stm32n6-iwdg.lsi-hz=N,
 * -global stm32n6-wwdg.clk-hz=N.
 */
typedef struct N6TimInfo {
    const char *name;   /* QOM leaf name fragment, also pwm= lookup */
    hwaddr base;        /* non-secure register block */
    uint8_t irq;        /* global vector; advanced: BRK vector */
    uint8_t channels;
    bool advanced;      /* 4 consecutive vectors BRK UP TRG_COM CC */
    bool wide32;
} N6TimInfo;

static const N6TimInfo n6_tims[] = {
    { "tim1",  0x42000000, 112, 4, true,  false },
    { "tim2",  0x40000000, 116, 4, false, true  },
    { "tim3",  0x40000400, 117, 4, false, false },
    { "tim4",  0x40000800, 118, 4, false, true  },
    { "tim5",  0x40000c00, 119, 4, false, true  },
    { "tim6",  0x40001000, 120, 0, false, false },
    { "tim7",  0x40001400, 121, 0, false, false },
    { "tim8",  0x42000400, 122, 4, true,  false },
    { "tim9",  0x42004c00, 126, 2, false, false },
    { "tim10", 0x40003000, 127, 1, false, false },
    { "tim11", 0x40003400, 128, 1, false, false },
    { "tim12", 0x40001800, 129, 2, false, false },
    { "tim13", 0x40001c00, 130, 1, false, false },
    { "tim14", 0x40002000, 131, 1, false, false },
    { "tim15", 0x42004000, 132, 2, false, false },
    { "tim16", 0x42004400, 133, 1, false, false },
    { "tim17", 0x42004800, 134, 1, false, false },
    { "tim18", 0x42003c00, 135, 0, false, false },
};

typedef struct N6LptimInfo {
    const char *name;
    hwaddr base;
    uint8_t irq;
} N6LptimInfo;

static const N6LptimInfo n6_lptims[] = {
    { "lptim1", 0x40002400, 136 },
    { "lptim2", 0x46002400, 137 },
    { "lptim3", 0x46002800, 138 },
    { "lptim4", 0x46002c00, 139 },
    { "lptim5", 0x46003000, 140 },
};

static DeviceState *create_tim(STM32N6MachineState *s, const N6TimInfo *t,
                               uint32_t live_outputs)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_TIM);
    g_autofree char *name = g_strdup_printf("stm32n6.%s", t->name);
    SysBusDevice *sbd;

    qdev_prop_set_uint8(dev, "channels", t->channels);
    qdev_prop_set_bit(dev, "advanced", t->advanced);
    qdev_prop_set_bit(dev, "wide32", t->wide32);
    qdev_prop_set_uint32(dev, "live-outputs", live_outputs);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_mmio_map(sbd, 0, t->base);
    map_secure_alias(s, name, sysbus_mmio_get_region(sbd, 0), t->base);
    for (int i = 0; i < (t->advanced ? 4 : 1); i++) {
        qdev_connect_gpio_out_named(dev, "irq", i,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     t->irq + i));
    }
    return dev;
}

static void create_lptim(STM32N6MachineState *s, int i)
{
    const N6LptimInfo *l = &n6_lptims[i];
    DeviceState *dev = qdev_new(TYPE_STM32N6_LPTIM);
    g_autofree char *name = g_strdup_printf("stm32n6.%s", l->name);
    SysBusDevice *sbd;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_mmio_map(sbd, 0, l->base);
    map_secure_alias(s, name, sysbus_mmio_get_region(sbd, 0), l->base);
    qdev_connect_gpio_out_named(dev, "irq", 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 l->irq));
}

static void create_watchdogs(STM32N6MachineState *s)
{
    DeviceState *iwdg = qdev_new(TYPE_STM32N6_IWDG);
    DeviceState *wwdg = qdev_new(TYPE_STM32N6_WWDG);
    SysBusDevice *sbd;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(iwdg), &error_fatal);
    sbd = SYS_BUS_DEVICE(iwdg);
    sysbus_mmio_map(sbd, 0, N6_IWDG_BASE);
    map_secure_alias(s, "stm32n6.iwdg", sysbus_mmio_get_region(sbd, 0),
                     N6_IWDG_BASE);
    qdev_connect_gpio_out_named(iwdg, "irq", 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_IWDG_IRQ));

    sysbus_realize_and_unref(SYS_BUS_DEVICE(wwdg), &error_fatal);
    sbd = SYS_BUS_DEVICE(wwdg);
    sysbus_mmio_map(sbd, 0, N6_WWDG_BASE);
    map_secure_alias(s, "stm32n6.wwdg", sysbus_mmio_get_region(sbd, 0),
                     N6_WWDG_BASE);
    qdev_connect_gpio_out_named(wwdg, "irq", 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_WWDG_IRQ));
}

/*
 * pwm="A0:TIM2:1;B1:TIM5:2" routes timer output-compare channel pads to
 * GPIO input lines so the pin (in AF mode) mirrors the channel waveform
 * in IDR. Channels beyond an instance's channel count are refused.
 */
typedef struct N6PwmRoute {
    int port;      /* 0 == port A */
    int pin;       /* 0..15 */
    int tim;       /* index into n6_tims[] or -1 */
    int ch;        /* 1..4 */
} N6PwmRoute;

static bool stm32n6_parse_pwm_entry(const char *entry, N6PwmRoute *r)
{
    char portch;
    int pin, ch, t;

    if (sscanf(entry, " %c%d : %*[^:]: %d", &portch, &pin, &ch) != 3) {
        error_report("stm32n6: bad pwm route '%s'", entry);
        return false;
    }
    r->port = g_ascii_toupper(portch) - 'A';
    r->pin = pin;
    r->ch = ch;
    if (r->port < 0 || r->port >= NUM_N6_GPIOS || pin < 0 || pin > 15 ||
        ch < 1 || ch > 4) {
        error_report("stm32n6: bad pwm route '%s'", entry);
        return false;
    }
    for (t = 0; t < ARRAY_SIZE(n6_tims); t++) {
        const char *colon = strchr(entry, ':');
        const char *start = colon + 1;
        const char *end = strchr(start, ':');

        if (end - start == (ptrdiff_t)strlen(n6_tims[t].name) &&
            !g_ascii_strncasecmp(start, n6_tims[t].name, end - start)) {
            break;
        }
    }
    if (t == ARRAY_SIZE(n6_tims) || ch > n6_tims[t].channels) {
        error_report("stm32n6: pwm route '%s': unknown timer or channel",
                     entry);
        r->tim = -1;
        return false;
    }
    r->tim = t;
    return true;
}

/*
 * Channels that the machine drives through GPIO routes must keep their
 * waveform engine armed even when the guest leaves CCxIE/UIE clear: the
 * "live-outputs" mask tells the timer model to schedule for them.
 * This mask must be complete before the timers are realized.
 */
static uint32_t stm32n6_pwm_live_mask(STM32N6MachineState *s, int tim)
{
    g_auto(GStrv) entries = NULL;
    uint32_t mask = 0;

    if (!s->pwm_route) {
        return 0;
    }
    entries = g_strsplit(s->pwm_route, ";", -1);
    for (int i = 0; entries[i]; i++) {
        N6PwmRoute r;

        if (stm32n6_parse_pwm_entry(entries[i], &r) && r.tim == tim) {
            mask |= BIT(r.ch - 1);
        }
    }
    return mask;
}

static void stm32n6_route_pwm(STM32N6MachineState *s, DeviceState **tim_dev)
{
    g_auto(GStrv) entries = NULL;

    if (!s->pwm_route) {
        return;
    }
    entries = g_strsplit(s->pwm_route, ";", -1);
    for (int i = 0; entries[i]; i++) {
        N6PwmRoute r;

        if (!stm32n6_parse_pwm_entry(entries[i], &r)) {
            continue;
        }
        qdev_connect_gpio_out_named(tim_dev[r.tim], "ch", r.ch - 1,
                                    qdev_get_gpio_in(s->gpio[r.port],
                                                     r.pin));
    }
}

/* index into n6_tims[] by timer name prefix ("TIM3:1" -> tim3) */
static int stm32n6_tim_lookup(const char *spec, int *ch_out)
{
    const char *colon = strchr(spec, ':');
    int ch;

    if (!colon || sscanf(colon + 1, "%d", &ch) != 1 || ch < 1) {
        return -1;
    }
    for (int t = 0; t < ARRAY_SIZE(n6_tims); t++) {
        size_t len = strlen(n6_tims[t].name);

        if ((size_t)(colon - spec) == len &&
            !g_ascii_strncasecmp(spec, n6_tims[t].name, len)) {
            *ch_out = ch;
            return t;
        }
    }
    return -1;
}

/*
 * motor="TIM2:2;TIM3:1;D0;D1" attaches a pwm-motor plant model: PWM
 * from TIM2 output-compare channel 2, tach wheel channels A and B into
 * TIM3 capture inputs "ti"[0] and "ti"[1] (the tach timer's two
 * consecutive channels), and the optional direction (D0) and enable
 * (D1) drive pins from GPIO port D. The PWM channel's timer is flagged
 * live-output (before realize) so the waveform toggles with no CCxIE.
 * Bad specs are reported and skipped.
 */
typedef struct {
    int pwmt, pwmch, tacht, tachch;
    char *dir;                        /* optional drive pin, e.g. "D0" */
    char *en;
} N6MotorSpec;

static bool stm32n6_motor_parse(STM32N6MachineState *s, N6MotorSpec *m)
{
    g_auto(GStrv) parts = NULL;
    int pwmt, tacht, pwmch = 0, tachch = 0, nparts = 0;

    memset(m, 0, sizeof *m);
    if (!s->motor_route) {
        return false;
    }
    parts = g_strsplit(s->motor_route, ";", -1);
    while (parts[nparts]) {
        nparts++;
    }
    if (nparts < 2) {
        error_report("stm32n6: motor '%s': need '<pwm-tim>:<ch>;"
                     "<tach-tim>:<ch>[;dir[;en]]'", s->motor_route);
        return false;
    }
    pwmt = stm32n6_tim_lookup(parts[0], &pwmch);
    tacht = stm32n6_tim_lookup(parts[1], &tachch);
    if (pwmt < 0 || tacht < 0) {
        error_report("stm32n6: motor '%s': unknown timer or channel",
                     s->motor_route);
        return false;
    }
    if (pwmch < 1 || pwmch > n6_tims[pwmt].channels ||
        tachch < 1 || tachch + 1 > n6_tims[tacht].channels) {
        error_report("stm32n6: motor '%s': tach needs channels %d and %d, "
                     "%s has %d", s->motor_route, tachch, tachch + 1,
                     n6_tims[tacht].name, n6_tims[tacht].channels);
        return false;
    }
    m->pwmt = pwmt;
    m->pwmch = pwmch;
    m->tacht = tacht;
    m->tachch = tachch;
    m->dir = nparts >= 3 ? g_strdup(parts[2]) : NULL;
    m->en = nparts >= 4 ? g_strdup(parts[3]) : NULL;
    return true;
}

static void stm32n6_motor_drive(STM32N6MachineState *s, DeviceState *motor,
                                const char *name, const char *spec)
{
    char portch;
    int pin;

    if (!spec) {
        return;
    }
    if (sscanf(spec, " %c%d", &portch, &pin) == 2) {
        int port = g_ascii_toupper(portch) - 'A';

        if (port >= 0 && port < NUM_N6_GPIOS && pin >= 0 && pin <= 15) {
            qdev_connect_gpio_out(s->gpio[port], pin,
                                  qdev_get_gpio_in_named(motor, name, 0));
            return;
        }
    }
    error_report("stm32n6: motor %s '%s' invalid", name, spec);
}

static void stm32n6_connect_motor(STM32N6MachineState *s,
                                  DeviceState **tim_dev, N6MotorSpec *m)
{
    DeviceState *motor = qdev_new(TYPE_PWM_MOTOR);

    if (s->motor_panel) {
        g_autofree char *spec = NULL;
        const char *cp = s->motor_panel;
        Chardev *chr;

        if (*cp == ':') {
            /* ":PORT" sugar: TCP server on loopback, no client wait */
            spec = g_strdup_printf("tcp:127.0.0.1%s,server=on,wait=off",
                                   cp);
            cp = spec;
        }
        chr = qemu_chr_new("motor-panel", cp, NULL);
        if (!chr) {
            error_report("stm32n6: bad motor-panel '%s'", s->motor_panel);
        } else {
            qdev_prop_set_chr(motor, "chardev", chr);
        }
    }
    qdev_realize_and_unref(motor, NULL, &error_fatal);
    qdev_connect_gpio_out_named(tim_dev[m->pwmt], "ch", m->pwmch - 1,
                                qdev_get_gpio_in_named(motor, "pwm", 0));
    qdev_connect_gpio_out_named(motor, "tach", 0,
        qdev_get_gpio_in_named(tim_dev[m->tacht], "ti", m->tachch - 1));
    qdev_connect_gpio_out_named(motor, "tach", 1,
        qdev_get_gpio_in_named(tim_dev[m->tacht], "ti", m->tachch));
    stm32n6_motor_drive(s, motor, "dir", m->dir);
    stm32n6_motor_drive(s, motor, "en", m->en);
    if (s->adc[0]) {
        qdev_connect_gpio_out_named(motor, "isen", 0,
            qdev_get_gpio_in_named(s->adc[0], "ain0", 0));
        qdev_connect_gpio_out_named(motor, "isen", 1,
            qdev_get_gpio_in_named(s->adc[1], "ain0", 0));
    }
    g_free(m->dir);
    g_free(m->en);
}

/*
 * transport="TIM2:1;TIM5:1;D0;D1;D2;D3;D4;D5;D6;D7" attaches a
 * sheet-transport plant: PWM channel per drive domain, dir/en GPIO
 * pins per domain, and four GPIO pins reading the progress sensors.
 * GPIO parts may be omitted for a panel-only bring-up.
 */
typedef struct N6TransportSpec {
    int pwmt[2];
    int pwmch[2];
    char *pins[8];   /* dir0 dir1 en0 en1 sensor0..3 */
} N6TransportSpec;

static bool stm32n6_transport_parse(STM32N6MachineState *s,
                                    N6TransportSpec *t)
{
    g_auto(GStrv) parts = NULL;

    memset(t, 0, sizeof *t);
    if (!s->transport_route) {
        return false;
    }
    parts = g_strsplit(s->transport_route, ";", -1);
    int nparts = 0;
    while (parts[nparts]) {
        nparts++;
    }
    if (nparts < 2) {
        error_report("stm32n6: transport '%s': need "
                     "'<tim>:<ch>;<tim>:<ch>[;dir0;dir1;en0;en1;sen0..3]'",
                     s->transport_route);
        return false;
    }
    for (int i = 0; i < 2; i++) {
        int t_idx, ch;
        char nm[8];

        if (sscanf(parts[i], " TIM%d:%d", &t_idx, &ch) != 2) {
            error_report("stm32n6: transport '%s': bad PWM '%s'",
                         s->transport_route, parts[i]);
            return false;
        }
        snprintf(nm, sizeof nm, "tim%d", t_idx);
        t_idx = -1;
        for (int k = 0; k < ARRAY_SIZE(n6_tims); k++) {
            if (!strcmp(n6_tims[k].name, nm)) {
                t_idx = k;
                break;
            }
        }
        if (t_idx < 0 || ch < 1 || ch > n6_tims[t_idx].channels) {
            error_report("stm32n6: transport '%s': unknown timer or "
                         "channel", s->transport_route);
            return false;
        }
        t->pwmt[i] = t_idx;
        t->pwmch[i] = ch;
    }
    if (nparts > 10) {
        error_report("stm32n6: transport '%s': too many pins (max 8 after "
                     "the two timer specs)", s->transport_route);
        return false;
    }
    for (int i = 0; i < 8 && nparts > 2 + i; i++) {
        t->pins[i] = g_strdup(parts[2 + i]);
    }
    return true;
}

static void stm32n6_transport_gpio_in(STM32N6MachineState *s,
                                      DeviceState *dev, const char *name,
                                      int idx, const char *spec)
{
    char portch;
    int pin;

    if (!spec) {
        return;
    }
    if (sscanf(spec, " %c%d", &portch, &pin) == 2) {
        int port = g_ascii_toupper(portch) - 'A';

        if (port >= 0 && port < NUM_N6_GPIOS && pin >= 0 && pin <= 15) {
            qdev_connect_gpio_out(s->gpio[port], pin,
                                  qdev_get_gpio_in_named(dev, name, idx));
            return;
        }
    }
    error_report("stm32n6: transport %s%d '%s' invalid", name, idx, spec);
}

static void stm32n6_connect_transport(STM32N6MachineState *s,
                                      DeviceState **tim_dev,
                                      N6TransportSpec *t)
{
    DeviceState *tr = qdev_new(TYPE_SHEET_TRANSPORT);

    if (s->sheet_panel) {
        g_autofree char *spec = NULL;
        const char *cp = s->sheet_panel;
        Chardev *chr;

        if (*cp == ':') {
            /* ":PORT" sugar: TCP server on loopback, no client wait */
            spec = g_strdup_printf("tcp:127.0.0.1%s,server=on,wait=off",
                                   cp);
            cp = spec;
        } else if (g_str_has_prefix(cp, "websocket:")) {
            /* websocket:HOST:PORT gets server mode + no client wait */
            spec = g_strdup_printf("%s,server=on,wait=off", cp);
            cp = spec;
        }
        chr = qemu_chr_new("sheet-panel", cp, NULL);
        if (!chr) {
            error_report("stm32n6: bad sheet-panel '%s'", s->sheet_panel);
        } else {
            qdev_prop_set_chr(tr, "chardev", chr);
        }
    }
    qdev_realize_and_unref(tr, NULL, &error_fatal);
    for (int i = 0; i < 2; i++) {
        qdev_connect_gpio_out_named(tim_dev[t->pwmt[i]], "ch",
                                    t->pwmch[i] - 1,
                                    qdev_get_gpio_in_named(tr, "pwm", i));
        stm32n6_transport_gpio_in(s, tr, "dir", i, t->pins[i]);
        stm32n6_transport_gpio_in(s, tr, "en", i, t->pins[2 + i]);
    }
    for (int i = 0; i < 4; i++) {
        char portch;
        int pin;

        if (!t->pins[4 + i]) {
            continue;
        }
        if (sscanf(t->pins[4 + i], " %c%d", &portch, &pin) == 2) {
            int port = g_ascii_toupper(portch) - 'A';

            if (port >= 0 && port < NUM_N6_GPIOS &&
                pin >= 0 && pin <= 15) {
                qdev_connect_gpio_out_named(tr, "sense", i,
                    qdev_get_gpio_in(s->gpio[port], pin));
                continue;
            }
        }
        error_report("stm32n6: transport sensor '%s' invalid",
                     t->pins[4 + i]);
    }
    for (int i = 0; i < 8; i++) {
        g_free(t->pins[i]);
    }
}

static DeviceState *create_usart(STM32N6MachineState *s,
                                 const N6USARTInfo *u, qemu_irq nvic)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_USART);
    SysBusDevice *sbd;

    if (u->console && serial_hd(0)) {
        qdev_prop_set_chr(dev, "chardev", serial_hd(0));
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_mmio_map(sbd, 0, u->base);
    map_secure_alias(s, u->name, sysbus_mmio_get_region(sbd, 0), u->base);
    qdev_connect_gpio_out_named(dev, "irq", 0, nvic);
    return dev;
}

static DeviceState *create_dma(STM32N6MachineState *s, const char *name,
                               hwaddr base, int irq0)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_DMA);
    SysBusDevice *sbd;

    qdev_prop_set_uint8(dev, "num-channels", N6_DMA_CHANNELS);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    map_mmio_window(s, name, sbd, base, 0x1000);
    for (int i = 0; i < N6_DMA_CHANNELS; i++) {
        qdev_connect_gpio_out_named(dev, "irq", i,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     irq0 + i));
    }
    return dev;
}

static void create_xspi(STM32N6MachineState *s, int idx, ram_addr_t size_mb)
{
    char name[32];
    DeviceState *dev = qdev_new(TYPE_STM32N6_XSPI);
    SysBusDevice *sbd;

    snprintf(name, sizeof name, "stm32n6.xspi%d", idx + 1);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_mmio_map(sbd, 0, n6_xspis[idx].regs_base);
    map_secure_alias(s, name, sysbus_mmio_get_region(sbd, 0),
                     n6_xspis[idx].regs_base);
    qdev_connect_gpio_out_named(dev, "irq", 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_XSPI_IRQ + idx));
    if (size_mb) {
        MemoryRegion *ram = g_new(MemoryRegion, 1);
        char *rname = g_strdup_printf("%s-ram", name);

        memory_region_init_ram(ram, NULL, rname, size_mb * MiB,
                               &error_fatal);
        memory_region_add_subregion(get_system_memory(),
                                    n6_xspis[idx].mem_base, ram);
        g_free(rname);
    }
}

static void create_csi(STM32N6MachineState *s)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_CSI);
    SysBusDevice *sbd;
    Chardev *chr = serial_hd(1);

    if (chr) {
        qdev_prop_set_chr(dev, "chr", chr);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    sysbus_mmio_map(sbd, 0, N6_CSI_BASE);
    map_secure_alias(s, "stm32n6.csi", sysbus_mmio_get_region(sbd, 0),
                     N6_CSI_BASE);
    qdev_connect_gpio_out_named(dev, "irq", 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_CSI_IRQ));
    if (!chr) {
        error_report("stm32n6: CSI has no backend; use -serial chardev:<id>"
                     " as the second serial for camera stream input");
    }
}

static void create_pwr(STM32N6MachineState *s)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_PWR);
    SysBusDevice *sbd;
    MemoryRegion *block;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    /*
     * Decode only the real 0x400 PWR slot (CMSIS PWR_TypeDef ends at
     * PRIVCFGR 0x074; CRC_BASE is 0x46024c00), even though the model's
     * register array spans 0x800: mapping it whole would shadow the
     * CRC window.
     */
    block = g_new(MemoryRegion, 1);
    memory_region_init_alias(block, OBJECT(s), "stm32n6.pwr",
                             sysbus_mmio_get_region(sbd, 0), 0, 0x400);
    memory_region_add_subregion(get_system_memory(), N6_PWR_BASE, block);
    map_secure_alias(s, "stm32n6.pwr.sec", block, N6_PWR_BASE);
}

static void create_rcc(STM32N6MachineState *s)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_RCC);
    SysBusDevice *sbd;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    map_mmio_window(s, "stm32n6.rcc", sbd, N6_RCC_BASE, 0x2000);
    qdev_connect_gpio_out_named(dev, STM32N6_RCC_IRQ_NAME, 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_RCC_IRQ));
}

/*
 * SPI1..6 and I2C1..4: one model instance per peripheral, "instance"
 * selects the RM0486 table 657 feature set (SPI4/5: 8-byte FIFOs,
 * 16-bit data) and only the log message (I2C).
 */
static const struct SpiMap {
    hwaddr base;   /* non-secure register block */
    int irq;       /* SPIx_IRQn */
} n6_spis[] = {
    { 0x42003000, 153 },  /* SPI1 */
    { 0x40003800, 154 },  /* SPI2 */
    { 0x40003c00, 155 },  /* SPI3 */
    { 0x42003400, 156 },  /* SPI4 */
    { 0x42005000, 157 },  /* SPI5 */
    { 0x46001400, 158 },  /* SPI6 */
};

static const struct I2cMap {
    hwaddr base;
    int ev_irq;    /* I2Cx_EV_IRQn */
    int er_irq;    /* I2Cx_ER_IRQn */
} n6_i2cs[] = {
    { 0x40005400, 100, 101 },  /* I2C1 */
    { 0x40005800, 102, 103 },  /* I2C2 */
    { 0x40005c00, 104, 105 },  /* I2C3 */
    { 0x46001c00, 106, 107 },  /* I2C4 */
};

/*
 * Single-instance register blocks: SYSCFG, CRC and VREFBUF have no
 * interrupt at all (RM0486 ch. 16, 26, 34), RNG drives RNG_IRQn (40)
 * and DTS drives DTS_IRQn (2); both interrupting models name their
 * output "irq".
 */
static const struct RegBlock {
    const char *name;
    const char *type;
    hwaddr base;
    hwaddr window;   /* bus slot; pads a smaller modeled block */
    int irq;         /* NVIC line, -1 when the block has no interrupt */
} n6_regblocks[] = {
    { "stm32n6.syscfg",  TYPE_STM32N6_SYSCFG,  0x46008000, 0x1000,  -1 },
    { "stm32n6.crc",     TYPE_STM32N6_CRC,     0x46024c00,  0x400,  -1 },
    { "stm32n6.rng",     TYPE_STM32N6_RNG,     0x44020000,  0x400,   40 },
    { "stm32n6.dts",     TYPE_STM32N6_DTS,     0x4600a000, 0x1000,    2 },
    { "stm32n6.vrefbuf", TYPE_STM32N6_VREFBUF, 0x46003c00,  0x400,   -1 },
};

/*
 * EXTI occupies the 0x400 RM row (0x46025000..0x460253ff); the rest of
 * the 0x1000 bus slot is covered by the reserved34 stub. Lines 0..15
 * are the configurable events and drive NVIC
 * 20..35 (EXTI0_IRQn..EXTI15_IRQn). The 96 "in" event inputs stay
 * unwired for now: the model consumes already-muxed events, so feeding
 * it from the GPIO/EXTICR mux is a later pass.
 */
static void create_exti(STM32N6MachineState *s)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_EXTI);
    SysBusDevice *sbd;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    map_mmio_window(s, "stm32n6.exti", sbd, N6_EXTI_BASE, 0x400);
    for (int i = 0; i < STM32N6_EXTI_NUM_IRQS; i++) {
        qdev_connect_gpio_out_named(dev, STM32N6_EXTI_IRQ_NAME, i,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     N6_EXTI_IRQ + i));
    }
}

static void create_regblocks(STM32N6MachineState *s)
{
    for (int i = 0; i < ARRAY_SIZE(n6_regblocks); i++) {
        const struct RegBlock *b = &n6_regblocks[i];
        DeviceState *dev = qdev_new(b->type);
        SysBusDevice *sbd;

        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sbd = SYS_BUS_DEVICE(dev);
        map_mmio_window(s, b->name, sbd, b->base, b->window);
        if (b->irq >= 0) {
            qdev_connect_gpio_out_named(dev, "irq", 0,
                                        qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                         b->irq));
        }
    }
}

static void create_spis(STM32N6MachineState *s)
{
    for (int i = 0; i < ARRAY_SIZE(n6_spis); i++) {
        const struct SpiMap *m = &n6_spis[i];
        g_autofree char *name = g_strdup_printf("stm32n6.spi%d", i + 1);
        DeviceState *dev = qdev_new(TYPE_STM32N6_SPI);
        SysBusDevice *sbd;

        qdev_prop_set_uint8(dev, "instance", i + 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sbd = SYS_BUS_DEVICE(dev);
        map_mmio_window(s, name, sbd, m->base, STM32N6_SPI_MMIO_SIZE);
        qdev_connect_gpio_out_named(dev, "irq", 0,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     m->irq));
    }
}

static void create_i2cs(STM32N6MachineState *s)
{
    for (int i = 0; i < ARRAY_SIZE(n6_i2cs); i++) {
        const struct I2cMap *m = &n6_i2cs[i];
        g_autofree char *name = g_strdup_printf("stm32n6.i2c%d", i + 1);
        DeviceState *dev = qdev_new(TYPE_STM32N6_I2C);
        SysBusDevice *sbd;

        qdev_prop_set_uint8(dev, "instance", i + 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sbd = SYS_BUS_DEVICE(dev);
        map_mmio_window(s, name, sbd, m->base, STM32N6_I2C_MMIO_SIZE);
        qdev_connect_gpio_out_named(dev, STM32N6_I2C_IRQ_NAME,
                                    STM32N6_I2C_IRQ_EVENT,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     m->ev_irq));
        qdev_connect_gpio_out_named(dev, STM32N6_I2C_IRQ_NAME,
                                    STM32N6_I2C_IRQ_ERROR,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     m->er_irq));
    }
}

/*
 * USB1 is the device side: the DWC2 gadget core. USB2 is the host side:
 * QEMU's generic DWC2 host controller, so one guest can close its own
 * USB loop (tinyusb device on USB1 enumerated by a host driver on USB2,
 * over an emulated cable through the auto-inserted USB hub).
 */
static void create_usb(STM32N6MachineState *s, BusState *host_bus)
{
    DeviceState *udc = qdev_new(TYPE_STM32N6_UDC);
    DeviceState *gadget = qdev_new(TYPE_STM32N6_UDC_GADGET);
    SysBusDevice *sbd;

    qdev_prop_set_uint32(udc, "fifo-depth", STM32N6_UDC_FIFO_DEPTH_DEFAULT);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(udc), &error_fatal);
    sbd = SYS_BUS_DEVICE(udc);
    map_mmio_window(s, "stm32n6.usb1", sbd, N6_USB1_BASE, 0x40000);
    if (s->cdc_socket) {
        create_unimplemented_device("stm32n6.usb2", N6_USB2_BASE, 0x40000);
        create_unimplemented_device("stm32n6.usb2-s",
                                    N6_USB2_BASE + STM32N6_ALIAS_OFFSET,
                                    0x40000);
    }
    qdev_connect_gpio_out_named(udc, STM32N6_UDC_IRQ_NAME, 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_USB1_IRQ));

    object_property_set_link(OBJECT(gadget), "udc", OBJECT(udc),
                             &error_abort);
    if (s->cdc_socket) {
        /*
         * With a CDC socket configured, the in-QEMU host proxy owns the
         * cable: enumerate the gadget and bridge its bulk endpoints to
         * the chardev; the DWC2 host controller is not created at all.
         */
        DeviceState *proxy = qdev_new(TYPE_CDC_PROXY);
        Chardev *chr;

        if (s->cdc_socket[0] == ':') {
            /* ":PORT" shorthand: TCP server on localhost, non-blocking */
            char *spec = g_strdup_printf(
                "tcp:127.0.0.1%s,server=on,wait=off", s->cdc_socket);

            chr = qemu_chr_new("cdc-proxy", spec, NULL);
            g_free(spec);
        } else if (g_str_has_prefix(s->cdc_socket, "chr:")) {
            /* reference to a -chardev created on the command line */
            chr = qemu_chr_find(s->cdc_socket + 4);
        } else {
            chr = qemu_chr_new("cdc-proxy", s->cdc_socket, NULL);
        }

        if (chr == NULL) {
            error_report("cannot create cdc-proxy chardev from '%s'",
                         s->cdc_socket);
            exit(1);
        }
        qdev_prop_set_chr(proxy, "chardev", chr);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(proxy), &error_fatal);
        host_bus = QLIST_FIRST(&DEVICE(proxy)->child_bus);
    }
    qdev_realize(DEVICE(gadget), host_bus, &error_fatal);
    object_unref(OBJECT(gadget));
}

static BusState *create_usb_host(STM32N6MachineState *s)
{
    DeviceState *dwc2 = qdev_new(TYPE_DWC2_USB);
    SysBusDevice *sbd;

    object_property_add_const_link(OBJECT(dwc2), "dma-mr",
                                   OBJECT(get_system_memory()));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dwc2), &error_fatal);
    sbd = SYS_BUS_DEVICE(dwc2);
    map_mmio_window(s, "stm32n6.usb2", sbd, N6_USB2_BASE, 0x40000);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                N6_USB2_IRQ));
    return QLIST_FIRST(&DEVICE(dwc2)->child_bus);
}

static void create_usb_phyc(STM32N6MachineState *s, const char *name,
                            hwaddr base)
{
    DeviceState *dev = qdev_new(TYPE_STM32N6_USBPHYC);
    SysBusDevice *sbd;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sbd = SYS_BUS_DEVICE(dev);
    map_mmio_window(s, name, sbd, base, 0x400);
}

/*
 * ADC1/ADC2: created always. Hardware maps ADC1 at 0x40022000 and
 * ADC2 at 0x40022100 (each a 0x100 instance block) and the common
 * block CSR/CCR/CDR at ADC12_COMMON 0x40022300. The device model
 * carries the instance block at region offset +0x000 and the common
 * block at +0x300, so every physical window is a 0x100 alias into the
 * owning device region. Both instances drive the shared ADC1_2 line
 * (CMSIS IRQ 46); qdev GPIO drives are last-writer, so the outputs
 * pass through an explicit OR aggregator.
 */
static void create_adcs(STM32N6MachineState *s)
{
    DeviceState *orirq;

    for (int i = 0; i < 2; i++) {
        DeviceState *dev = qdev_new(TYPE_STM32N6_ADC);

        qdev_prop_set_uint8(dev, "instance", i + 1);
        s->adc[i] = dev;
    }
    for (int i = 0; i < 2; i++) {
        DeviceState *dev = s->adc[i];
        SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
        MemoryRegion *block;
        hwaddr base = N6_ADC1_BASE + i * 0x100;

        sysbus_realize_and_unref(sbd, &error_fatal);
        STM32N6_ADC(dev)->peer = STM32N6_ADC(s->adc[1 - i]);

        block = g_new(MemoryRegion, 1);
        memory_region_init_alias(block, OBJECT(s),
                                 i ? "stm32n6.adc2" : "stm32n6.adc1",
                                 sysbus_mmio_get_region(sbd, 0), 0, 0x100);
        memory_region_add_subregion(get_system_memory(), base, block);
        map_secure_alias(s, i ? "stm32n6.adc2.sec" : "stm32n6.adc1.sec",
                         block, base);
    }

    /* ADC12 common block: alias at offset 0x300 of ADC1's region */
    {
        MemoryRegion *common = g_new(MemoryRegion, 1);

        memory_region_init_alias(common, OBJECT(s),
                                 "stm32n6.adc12common",
                                 sysbus_mmio_get_region(
                                     SYS_BUS_DEVICE(s->adc[0]), 0),
                                 0x300, 0x100);
        memory_region_add_subregion(get_system_memory(),
                                    N6_ADC1_BASE + 0x300, common);
        map_secure_alias(s, "stm32n6.adc12common.sec", common,
                         N6_ADC1_BASE + 0x300);
    }

    /* Reserved 0x100 hole between ADC2 and the common block. */
    create_unimplemented_device("stm32n6.adc12gap",
                                N6_ADC1_BASE + 0x200, 0x100);
    create_unimplemented_device("stm32n6.adc12gap-s",
                                N6_ADC1_BASE + 0x200 + STM32N6_ALIAS_OFFSET,
                                0x100);

    /* shared ADC1_2 line: OR-aggregate both instance outputs */
    orirq = qdev_new(TYPE_OR_IRQ);
    qdev_prop_set_uint32(orirq, "num-lines", 2);
    qdev_realize_and_unref(orirq, NULL, &error_fatal);
    for (int i = 0; i < 2; i++) {
        qdev_connect_gpio_out_named(s->adc[i], "irq", 0,
                                    qdev_get_gpio_in(orirq, i));
    }
    qdev_connect_gpio_out(orirq, 0,
                          qdev_get_gpio_in(DEVICE(&s->armv7m), N6_ADC12_IRQ));
}

/*
 * RTC and TAMP on APB4 (backup domain). CMSIS stm32n657xx.h splits the
 * RTC event flags over two NVIC lines: RTC_IRQn 16 carries the
 * nonsecure view (model "irq" line 0), RTC_S_IRQn 10 the secure one
 * (line 1). TAMP has both views too but only a single TAMP_IRQn 11, so
 * its two lines go through an OR aggregator, as the ADC pair does.
 * The RTC "ts" timestamp pin and the seven TAMP tamper inputs have no
 * board driver and stay unconnected.
 */
static void create_rtc_tamp(STM32N6MachineState *s)
{
    DeviceState *rtc = qdev_new(TYPE_STM32N6_RTC);
    DeviceState *tamp = qdev_new(TYPE_STM32N6_TAMP);
    DeviceState *orirq;
    SysBusDevice *sbd;

    sysbus_realize_and_unref(SYS_BUS_DEVICE(rtc), &error_fatal);
    sbd = SYS_BUS_DEVICE(rtc);
    map_mmio_window(s, "stm32n6.rtc", sbd, N6_RTC_BASE,
                    STM32N6_RTC_MMIO_SIZE);
    qdev_connect_gpio_out_named(rtc, STM32N6_RTC_IRQ_NAME,
                                STM32N6_RTC_IRQ_NONSECURE,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_RTC_IRQ));
    qdev_connect_gpio_out_named(rtc, STM32N6_RTC_IRQ_NAME,
                                STM32N6_RTC_IRQ_SECURE,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_RTC_S_IRQ));

    sysbus_realize_and_unref(SYS_BUS_DEVICE(tamp), &error_fatal);
    sbd = SYS_BUS_DEVICE(tamp);
    map_mmio_window(s, "stm32n6.tamp", sbd, N6_TAMP_BASE,
                    STM32N6_TAMP_MMIO_SIZE);

    orirq = qdev_new(TYPE_OR_IRQ);
    qdev_prop_set_uint32(orirq, "num-lines", STM32N6_TAMP_IRQ_COUNT);
    qdev_realize_and_unref(orirq, NULL, &error_fatal);
    for (int i = 0; i < STM32N6_TAMP_IRQ_COUNT; i++) {
        qdev_connect_gpio_out_named(tamp, STM32N6_TAMP_IRQ_NAME, i,
                                    qdev_get_gpio_in(orirq, i));
    }
    qdev_connect_gpio_out(orirq, 0,
                          qdev_get_gpio_in(DEVICE(&s->armv7m), N6_TAMP_IRQ));
}

/*
 * SDMMC1/2 with their receive delay blocks DLYBSD1/DLYBSD2 on AHB5
 * (RM0486 ch. 30/31). Every controller is realized with its real
 * "sd-bus" SDBus child but no card is attached: the model then answers
 * a probing guest with the documented cardless timeouts instead of
 * hanging. The DLYB has no interrupt at all.
 *
 * The RM bus slot of SDMMC1 is the 4 KiB row 0x48027000..0x48027fff
 * while the register block decodes 0x400 (FIFO ends at 0x0bc), so its
 * slot is topped up to DLYBSD1 at 0x48028000; SDMMC2's 1 KiB row is
 * covered by the modeled block itself.
 */
static const struct SdmmcMap {
    hwaddr sdmmc_base;   /* SDMMCx register block       */
    hwaddr window;       /* bus slot: SDMMC1 0x1000, SDMMC2 0x400 */
    hwaddr dlyb_base;    /* paired DLYBSDx              */
    int irq;             /* SDMMCx_IRQn                 */
} n6_sdmms[] = {
    { N6_SDMMC1_BASE, 0x1000, N6_DLYB1_BASE, N6_SDMMC1_IRQ },
    { N6_SDMMC2_BASE,  0x400, N6_DLYB2_BASE, N6_SDMMC2_IRQ },
};

static void create_sdmms(STM32N6MachineState *s)
{
    for (int i = 0; i < ARRAY_SIZE(n6_sdmms); i++) {
        const struct SdmmcMap *m = &n6_sdmms[i];
        g_autofree char *sdname = g_strdup_printf("stm32n6.sdmmc%d", i + 1);
        g_autofree char *dlname = g_strdup_printf("stm32n6.dlyb%d", i + 1);
        DeviceState *sd = qdev_new(TYPE_STM32N6_SDMMC);
        DeviceState *dl = qdev_new(TYPE_STM32N6_DLYB);
        SysBusDevice *sbd;

        qdev_prop_set_uint8(sd, "instance", i + 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(sd), &error_fatal);
        sbd = SYS_BUS_DEVICE(sd);
        map_mmio_window(s, sdname, sbd, m->sdmmc_base, m->window);
        qdev_connect_gpio_out_named(sd, STM32N6_SDMMC_IRQ_NAME, 0,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     m->irq));

        qdev_prop_set_uint8(dl, "instance", i + 1);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dl), &error_fatal);
        map_mmio_window(s, dlname, SYS_BUS_DEVICE(dl), m->dlyb_base,
                        STM32N6_DLYB_MMIO_SIZE);
    }
}

/*
 * FDCAN1/2/3 plus the clock calibration unit (RM0486 ch. 71). The three
 * controllers share one 10 KiB message RAM which has its own window
 * (0x4000c000..0x4000e7ff, between FDCAN2/CCU and FDCAN3): FDCAN1 owns
 * it, so it is created and realized first and every slave is wired to
 * that RAM with stm32n6_fdcan_share_message_ram() before its realize
 * (an instance 2/3 without the wiring fails to realize). Interrupt
 * lines follow CMSIS: fdcanN_intr0_it / fdcanN_intr1_it are the model's
 * "irq" lines 0/1 and map to 180..185, the CCU to FDCAN_CU_IRQn 186.
 */
static const struct FdcanMap {
    hwaddr base;
    const char *name;
    int irq0;    /* fdcanN_intr0_it */
    int irq1;    /* fdcanN_intr1_it */
} n6_fdcans[] = {
    { N6_FDCAN1_BASE, "stm32n6.fdcan1", N6_FDCAN1_IRQ0,
      N6_FDCAN1_IRQ0 + 1 },
    { N6_FDCAN2_BASE, "stm32n6.fdcan2", N6_FDCAN1_IRQ0 + 2,
      N6_FDCAN1_IRQ0 + 3 },
    { N6_FDCAN3_BASE, "stm32n6.fdcan3", N6_FDCAN1_IRQ0 + 4,
      N6_FDCAN1_IRQ0 + 5 },
};

static void create_fdcans(STM32N6MachineState *s)
{
    DeviceState *master = NULL;
    MemoryRegion *ram;
    DeviceState *ccu = qdev_new(TYPE_STM32N6_FDCAN_CCU);

    for (int i = 0; i < ARRAY_SIZE(n6_fdcans); i++) {
        const struct FdcanMap *m = &n6_fdcans[i];
        DeviceState *dev = qdev_new(TYPE_STM32N6_FDCAN);
        SysBusDevice *sbd;

        qdev_prop_set_uint8(dev, "instance", i + 1);
        if (i > 0) {
            stm32n6_fdcan_share_message_ram(STM32N6_FDCAN(master),
                                            STM32N6_FDCAN(dev));
        }
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sbd = SYS_BUS_DEVICE(dev);
        map_mmio_window(s, m->name, sbd, m->base, STM32N6_FDCAN_MMIO_SIZE);
        qdev_connect_gpio_out_named(dev, STM32N6_FDCAN_IRQ_NAME, 0,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     m->irq0));
        qdev_connect_gpio_out_named(dev, STM32N6_FDCAN_IRQ_NAME, 1,
                                    qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                     m->irq1));
        if (i == 0) {
            master = dev;
        }
    }

    /*
     * The shared message RAM is not part of any controller window: map
     * the master's RAM region in its own aperture, plus the secure
     * alias like every other register block here.
     */
    ram = stm32n6_fdcan_message_ram_region(STM32N6_FDCAN(master));
    g_assert(ram);
    {
        MemoryRegion *blk = g_new(MemoryRegion, 1);

        memory_region_init_alias(blk, OBJECT(s), "stm32n6.fdcan.ram",
                                 ram, 0, memory_region_size(ram));
        memory_region_add_subregion(get_system_memory(), N6_FDCAN_RAM_BASE,
                                    blk);
        map_secure_alias(s, "stm32n6.fdcan.sec", blk, N6_FDCAN_RAM_BASE);
    }

    sysbus_realize_and_unref(SYS_BUS_DEVICE(ccu), &error_fatal);
    map_mmio_window(s, "stm32n6.fdcanccu", SYS_BUS_DEVICE(ccu),
                    N6_FDCAN_CCU_BASE, STM32N6_FDCAN_CCU_MMIO_SIZE);
    qdev_connect_gpio_out_named(ccu, STM32N6_FDCAN_CCU_IRQ_NAME, 0,
                                qdev_get_gpio_in(DEVICE(&s->armv7m),
                                                 N6_FDCAN_CCU_IRQ));
}

static void stm32n6_machine_init(MachineState *machine)
{
    STM32N6MachineState *s = STM32N6_MACHINE(machine);
    DeviceState *armv7mdev;
    MemoryRegion *system_memory = get_system_memory();
    Clock *sysclk;

    if (machine->ram_size != MACHINE_GET_CLASS(machine)->default_ram_size) {
        error_report("stm32n6: the memory map is fixed on-die blocks; "
                     "-m is not supported");
        exit(1);
    }

    object_initialize_child(OBJECT(machine), "armv7m", &s->armv7m,
                            TYPE_ARMV7M);
    /* num-irq is the exact external line count; CMSIS stm32n657xx.h
     * ends at LTDC_UP_ERR_IRQn = 194 -> lines 0..194 */
    qdev_prop_set_uint32(DEVICE(&s->armv7m), "num-irq",
                         NUM_N6_NVIC_IRQS);
    qdev_prop_set_string(DEVICE(&s->armv7m), "cpu-type",
                         ARM_CPU_TYPE_NAME("cortex-m55"));
    qdev_prop_set_uint32(DEVICE(&s->armv7m), "init-svtor",
                         s->boot_base ? s->boot_base : 0x10000000);
    armv7mdev = DEVICE(&s->armv7m);
    object_property_set_link(OBJECT(&s->armv7m), "memory",
                             OBJECT(system_memory), &error_abort);

    /* Clock: fixed 1 GHz HSE-equivalent; no CC modeled. */
    sysclk = clock_new(OBJECT(machine), "SYSCLK");
    clock_set_hz(sysclk, N6_SYSCLK_HZ);
    qdev_connect_clock_in(armv7mdev, "cpuclk", sysclk);
    qdev_connect_clock_in(armv7mdev, "refclk", sysclk);
    sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), &error_fatal);

    for (int i = 0; i < ARRAY_SIZE(n6_rams); i++) {
        const N6RAMInfo *ri = &n6_rams[i];
        MemoryRegion *mr = g_new(MemoryRegion, 1);

        memory_region_init_ram(mr, NULL, ri->name, ri->size,
                               &error_fatal);
        /* real region at the non-secure base */
        memory_region_add_subregion(system_memory,
                                    ri->base - STM32N6_ALIAS_OFFSET, mr);
        /* secure alias */
        {
            MemoryRegion *sa = g_new(MemoryRegion, 1);
            char *aname = g_strdup_printf("%s-s", ri->name);

            memory_region_init_alias(sa, OBJECT(s), aname, mr, 0, ri->size);
            memory_region_add_subregion(system_memory, ri->base, sa);
            g_free(aname);
        }
    }

    for (int i = 0; i < ARRAY_SIZE(n6_stubs); i++) {
        const N6StubInfo *st = &n6_stubs[i];
        g_autofree char *name = g_strdup_printf("stm32n6.%s", st->name);
        g_autofree char *sname = g_strdup_printf("stm32n6.%s-s", st->name);

        create_unimplemented_device(name, st->base, st->size);
        create_unimplemented_device(sname, st->base + STM32N6_ALIAS_OFFSET,
                                    st->size);
    }

    for (int i = 0; i < ARRAY_SIZE(n6_usarts); i++) {
        create_usart(s, &n6_usarts[i],
                     qdev_get_gpio_in(armv7mdev, n6_usarts[i].irq));
    }

    for (int i = 0; i < NUM_N6_GPIOS; i++) {
        DeviceState *dev = qdev_new(TYPE_STM32N6_GPIO);
        SysBusDevice *sbd;

        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sbd = SYS_BUS_DEVICE(dev);
        sysbus_mmio_map(sbd, 0, n6_gpios[i].base);
        map_secure_alias(s, n6_gpios[i].name, sysbus_mmio_get_region(sbd, 0),
                         n6_gpios[i].base);
        s->gpio[i] = dev;
    }

    create_dma(s, "stm32n6.hpdma1", N6_HPDMA1_BASE, N6_HPDMA1_IRQ);
    create_dma(s, "stm32n6.gpdma1", N6_GPDMA1_BASE, N6_GPDMA1_IRQ);

    for (int i = 0; i < ARRAY_SIZE(n6_xspis); i++) {
        if (s->xspi_size[i] > 256) {
            error_report("stm32n6: xspi%d-size %u exceeds the 256 MB aperture",
                         i + 1, s->xspi_size[i]);
            exit(1);
        }
    }
    for (int i = 0; i < 3; i++) {
        ram_addr_t mb = s->xspi_size[i];

        if (mb == 0 && i == 0) {
            mb = 64;   /* the DK ships an Octal-RAM PSRAM on XSPI1 */
        }
        create_xspi(s, i, mb);
    }
    create_csi(s);
    create_pwr(s);
    create_rcc(s);
    create_exti(s);
    create_regblocks(s);
    create_spis(s);
    create_i2cs(s);
    create_adcs(s);
    create_rtc_tamp(s);
    create_sdmms(s);
    create_fdcans(s);
    {
        N6MotorSpec motor;
        N6TransportSpec trans;
        bool have_motor = stm32n6_motor_parse(s, &motor);
        bool have_trans = stm32n6_transport_parse(s, &trans);
        DeviceState *tim_dev[ARRAY_SIZE(n6_tims)];

        for (int i = 0; i < ARRAY_SIZE(n6_tims); i++) {
            uint32_t live = stm32n6_pwm_live_mask(s, i);

            if (have_motor && i == motor.pwmt) {
                live |= BIT(motor.pwmch - 1);
            }
            if (have_trans) {
                for (int d = 0; d < 2; d++) {
                    if (i == trans.pwmt[d]) {
                        live |= BIT(trans.pwmch[d] - 1);
                    }
                }
            }
            tim_dev[i] = create_tim(s, &n6_tims[i], live);
        }
        for (int i = 0; i < ARRAY_SIZE(n6_lptims); i++) {
            create_lptim(s, i);
        }
        create_watchdogs(s);
        stm32n6_route_pwm(s, tim_dev);
        if (have_motor) {
            stm32n6_connect_motor(s, tim_dev, &motor);
        }
        if (have_trans) {
            stm32n6_connect_transport(s, tim_dev, &trans);
        }
    }
    {
        /* With cdc-socket the proxy is the host; no DWC2 controller. */
        BusState *host_bus = s->cdc_socket ? NULL : create_usb_host(s);

        create_usb(s, host_bus);
    }
    create_usb_phyc(s, "stm32n6.usbphyc1", N6_USBPHYC1_BASE);
    create_usb_phyc(s, "stm32n6.usbphyc2", N6_USBPHYC2_BASE);

    if (machine->kernel_filename) {
        /* ELF images load at their own segment addresses; a raw
         * binary lands at boot-base (default: the boot source ITCM
         * alias 0x10000000, matching init-svtor above). The size
         * limit for the raw path is the remainder of the window
         * containing the load address: load_image_targphys only
         * checks its max_size argument and silently truncates
         * writes past a region end, so any cap larger than the
         * aperture (a flat 64 MiB, say) would turn a too-large
         * image into silent corruption. Windows are the RAM blocks
         * (at their non-secure base and secure +0x10000000 alias)
         * and the XSPI apertures sized by the xspi1..3-size
         * properties. A boot-base outside every modeled window
         * would discard the load just as quietly, so it is a hard
         * error. */
        uint64_t base = s->boot_base ? s->boot_base : 0x10000000ULL;
        uint64_t limit = 0;

        for (int i = 0; i < ARRAY_SIZE(n6_rams) && !limit; i++) {
            for (int a = 0; a < 2; a++) {
                uint64_t wb = n6_rams[i].base -
                              (a ? STM32N6_ALIAS_OFFSET : 0);
                if (base >= wb && base < wb + n6_rams[i].size) {
                    limit = wb + n6_rams[i].size - base;
                    break;
                }
            }
        }
        for (int i = 0; i < ARRAY_SIZE(n6_xspis) && !limit; i++) {
            uint64_t sz = s->xspi_size[i];
            uint64_t wb = n6_xspis[i].mem_base;

            if (sz == 0 && i == 0) {
                sz = 64;  /* default Octal-RAM PSRAM, see create_xspi */
            }
            sz *= MiB;
            if (sz && base >= wb && base < wb + sz) {
                limit = wb + sz - base;
            }
        }
        if (!limit) {
            error_report("stm32n6: boot-base 0x%" PRIx64
                         " is outside every modeled memory window;"
                         " a raw image load would be discarded", base);
            exit(1);
        }
        if (limit > (uint64_t)INT_MAX) {
            error_report("stm32n6: raw-image size limit exceeds int range");
            exit(1);
        }
        armv7m_load_kernel(s->armv7m.cpu, machine->kernel_filename,
                           base, limit);
    } else {
        /* Still registers the CPU reset handler when there is no kernel. */
        armv7m_load_kernel(s->armv7m.cpu, NULL, 0, 0);
    }

    stm32n6_apply_gpio_inputs(s);
}

static char *stm32n6_get_gpio_input_file(Object *obj, Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    return g_strdup(s->gpio_input_file);
}

static void stm32n6_set_gpio_input_file(Object *obj, const char *value,
                                        Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    g_free(s->gpio_input_file);
    s->gpio_input_file = g_strdup(value);
}

static char *stm32n6_get_cdc_socket(Object *obj, Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    return g_strdup(s->cdc_socket);
}

static void stm32n6_set_cdc_socket(Object *obj, const char *value,
                                   Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    g_free(s->cdc_socket);
    s->cdc_socket = g_strdup(value);
}

static char *stm32n6_get_pwm_route(Object *obj, Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    return g_strdup(s->pwm_route);
}

static void stm32n6_set_pwm_route(Object *obj, const char *value,
                                  Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    g_free(s->pwm_route);
    s->pwm_route = g_strdup(value);
}

static char *stm32n6_get_motor_route(Object *obj, Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    return g_strdup(s->motor_route);
}

static void stm32n6_set_motor_route(Object *obj, const char *value,
                                    Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    g_free(s->motor_route);
    s->motor_route = g_strdup(value);
}

static char *stm32n6_get_motor_panel(Object *obj, Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    return g_strdup(s->motor_panel);
}

static void stm32n6_set_motor_panel(Object *obj, const char *value,
                                    Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    g_free(s->motor_panel);
    s->motor_panel = g_strdup(value);
}

static char *stm32n6_get_transport_route(Object *obj, Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    return g_strdup(s->transport_route);
}

static void stm32n6_set_transport_route(Object *obj, const char *value,
                                        Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    g_free(s->transport_route);
    s->transport_route = g_strdup(value);
}

static char *stm32n6_get_sheet_panel(Object *obj, Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    return g_strdup(s->sheet_panel);
}

static void stm32n6_set_sheet_panel(Object *obj, const char *value,
                                    Error **errp)
{
    STM32N6MachineState *s = STM32N6_MACHINE(obj);

    g_free(s->sheet_panel);
    s->sheet_panel = g_strdup(value);
}

static void stm32n6_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "ST STM32N6 (Cortex-M55)";
    mc->init = stm32n6_machine_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-m55");
    mc->max_cpus = 1;
    /*
     * All memories are fixed on-die blocks enumerated in n6_rams[];
     * there is no board RAM DIMM for -m to size. default_ram_size 0
     * keeps machine->ram_size unset, and init below rejects any -m.
     */
    mc->default_ram_size = 0;
    object_class_property_add_str(oc, "gpio-input-file",
                                  stm32n6_get_gpio_input_file,
                                  stm32n6_set_gpio_input_file);
    object_class_property_add_str(oc, "cdc-socket",
                                  stm32n6_get_cdc_socket,
                                  stm32n6_set_cdc_socket);
    object_class_property_add_str(oc, "pwm",
                                  stm32n6_get_pwm_route,
                                  stm32n6_set_pwm_route);
    object_class_property_add_str(oc, "transport",
                                  stm32n6_get_transport_route,
                                  stm32n6_set_transport_route);
    object_class_property_add_str(oc, "sheet-panel",
                                  stm32n6_get_sheet_panel,
                                  stm32n6_set_sheet_panel);
    object_class_property_add_str(oc, "motor",
                                  stm32n6_get_motor_route,
                                  stm32n6_set_motor_route);
    object_class_property_add_str(oc, "motor-panel",
                                  stm32n6_get_motor_panel,
                                  stm32n6_set_motor_panel);
    object_class_property_add_uint32_ptr(oc, "xspi1-size",
                                         offsetof(STM32N6MachineState,
                                                  xspi_size[0]),
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_add_uint32_ptr(oc, "xspi2-size",
                                         offsetof(STM32N6MachineState,
                                                  xspi_size[1]),
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_add_uint32_ptr(oc, "xspi3-size",
                                         offsetof(STM32N6MachineState,
                                                  xspi_size[2]),
                                         OBJ_PROP_FLAG_READWRITE);
    object_class_property_add_uint32_ptr(oc, "boot-base",
                                         offsetof(STM32N6MachineState,
                                                  boot_base),
                                         OBJ_PROP_FLAG_READWRITE);
}

static const TypeInfo stm32n6_machine_types[] = {
    {
        .name          = TYPE_STM32N6_MACHINE,
        .parent        = TYPE_MACHINE,
        .instance_size = sizeof(STM32N6MachineState),
        .class_init    = stm32n6_machine_class_init,
    },
};

DEFINE_TYPES(stm32n6_machine_types)
