#pragma once
// The single-threaded harness does not model AVR interrupt masking.
#define ATOMIC_BLOCK(mode) for (bool atomic_once = true; atomic_once; atomic_once = false)
