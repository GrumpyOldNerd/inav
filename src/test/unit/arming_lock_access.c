// Test-only access shim for arming_lock_unittest.cc: the real, unmodified
// fc_core.c with its file-static arming check, which the PID loop runs at 200 Hz.

#include <stdbool.h>

bool lockMainPID(void); // declared only in the target.h of SITL

#include "fc/fc_core.c"

void testUpdateArmingStatus(void) { updateArmingStatus(); }
