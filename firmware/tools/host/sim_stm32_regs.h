/* Forced into the STM32F405 drivers for a host test: every register access goes
 * through sim_reg() first, so the model can act on the write before it (an
 * update generated through TIMx_EGR) in the order the driver made them. */
#ifndef AK_TEST_SIM_STM32_REGS_H
#define AK_TEST_SIM_STM32_REGS_H

#include <stdint.h>

#include "regs.h"

volatile uint32_t *sim_reg(uint32_t addr);

#undef AK_REG32
#define AK_REG32(addr) (*sim_reg((uint32_t)(addr)))

#endif
