/* Host-test stand-in for Core/Inc/main.h (CMSIS intrinsics + UID). */
#pragma once
#include <stdint.h>
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __set_PRIMASK(uint32_t v) { (void)v; }
static inline void __disable_irq(void) {}
static inline void __DMB(void) {}
uint32_t HAL_GetUIDw0(void);
uint32_t HAL_GetUIDw1(void);
uint32_t HAL_GetUIDw2(void);
