/*
 * mac_types.h — fixed-width integer types for the bare-metal driver.
 * The RISC-V toolchain on this machine ships gcc but no newlib, so
 * <stdint.h>'s include_next has nothing to land on; in freestanding mode
 * (-ffreestanding) gcc's own <stdint-gcc.h> provides the same typedefs.
 * The host-side C++ (Verilator harness, DPI shim) takes the hosted branch.
 */
#ifndef MAC_TYPES_H
#define MAC_TYPES_H
#if __STDC_HOSTED__
#include <stdint.h>
#else
#include <stdint-gcc.h>
#endif
#endif
