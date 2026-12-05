#pragma once

#include <stddef.h>
#include <stdint.h>

// The register/IRQ subset used by TinyUSB's AT32 FSDEV port.
#define APB1PERIPH_BASE 0x40000000UL

typedef enum {
    USBFS_H_CAN1_TX_IRQn = 19,
    USBFS_L_CAN1_RX0_IRQn = 20,
    USBFSWakeUp_IRQn = 42,
    USBFS_MAPH_IRQn = 73,
    USBFS_MAPL_IRQn = 74,
} IRQn_Type;

typedef struct {
    uint32_t reserved0[0x30 / 4];
    struct {
        uint32_t reserved0 : 24;
        volatile uint32_t usbbufs : 1;
        uint32_t reserved1 : 7;
    } misc1_bit;
    uint32_t reserved1[(0x5C - 0x34) / 4];
    struct {
        volatile uint32_t usbintmap : 1;
        uint32_t reserved : 31;
    } intmap_bit;
} Fn32UsbClockRegisters;

#if defined(__cplusplus)
static_assert(offsetof(Fn32UsbClockRegisters, misc1_bit) == 0x30);
static_assert(offsetof(Fn32UsbClockRegisters, intmap_bit) == 0x5C);
#else
_Static_assert(offsetof(Fn32UsbClockRegisters, misc1_bit) == 0x30, "AT32 CRM MISC1 offset");
_Static_assert(offsetof(Fn32UsbClockRegisters, intmap_bit) == 0x5C, "AT32 CRM INTMAP offset");
#endif

#define CRM ((volatile Fn32UsbClockRegisters *)0x40021000UL)

static inline void NVIC_EnableIRQ(IRQn_Type irq) {
    volatile uint32_t *const enable = (volatile uint32_t *)0xE000E100UL;
    enable[(unsigned)irq / 32] = 1u << ((unsigned)irq % 32);
}

static inline void NVIC_DisableIRQ(IRQn_Type irq) {
    volatile uint32_t *const disable = (volatile uint32_t *)0xE000E180UL;
    disable[(unsigned)irq / 32] = 1u << ((unsigned)irq % 32);
    __asm__ volatile ("dsb\n isb" ::: "memory");
}
