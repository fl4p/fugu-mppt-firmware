#pragma once

#include <unity.h>
#include "sys/qemu.h"

// Call first in the test, before it allocates a peripheral: TEST_IGNORE longjmps past destructors.
#define SKIP_IN_QEMU(why) do { if (runningInQemu()) TEST_IGNORE_MESSAGE("QEMU: " why); } while (0)
