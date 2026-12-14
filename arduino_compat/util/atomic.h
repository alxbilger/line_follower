#pragma once
// <util/atomic.h> of avr-libc: ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { ... }

#include "Arduino.h"

struct AtomicRestoreState {
    bool was_enabled;
    AtomicRestoreState() : was_enabled(legacy_hw::board().interrupts_enabled()) { legacy_hw::board().no_interrupts(); }
    ~AtomicRestoreState() {
        if (was_enabled) legacy_hw::board().interrupts();
    }
};
#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(type) \
    for (AtomicRestoreState atomic_guard_, *atomic_once_ = &atomic_guard_; atomic_once_; atomic_once_ = nullptr)

