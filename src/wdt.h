/* SPDX-License-Identifier: MIT */

#ifndef __WDT_H__
#define __WDT_H__

void wdt_disable(void);
void wdt_reboot(void);

#ifdef __arm__
/* 32-bit chips: see src/arm32/a32_wdt.c */
void wdt_early_init(void);
void wdt_proxy_waiting(void);
void wdt_proxy_connected(void);
void wdt_usb_enumerated(void);
void wdt_usb_configured(void);
void wdt_usb_opened(void);
void wdt_handover(void);
void wdt_extend(void);
#endif

#endif
