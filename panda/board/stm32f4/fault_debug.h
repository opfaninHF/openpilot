#pragma once

// The linker reserves these words outside .data/.bss and the stack. SRAM
// survives a system reset, allowing the existing 0xc9 diagnostic readback.
extern volatile uint32_t fault_debug[4];
#define DBG_FAULT_PC        fault_debug[0]
#define DBG_FAULT_LR        fault_debug[1]
#define DBG_FAULT_MARK      fault_debug[2]
#define DBG_FAULT_REGISTER  fault_debug[3]
