/* Task 6.2 diagnostic shim (not part of the product). LD_PRELOADed into diagnosed simulation processes so that a
 * same-user gdb can attach under kernel.yama.ptrace_scope=1 and record thread backtraces of a hung process before
 * ros2 launch escalates to SIGTERM/SIGKILL. It only calls prctl(PR_SET_PTRACER, PR_SET_PTRACER_ANY). */
#include <sys/prctl.h>
#ifndef PR_SET_PTRACER_ANY
#define PR_SET_PTRACER_ANY ((unsigned long)-1)
#endif
__attribute__((constructor)) static void rar_allow_ptrace(void) { prctl(PR_SET_PTRACER, PR_SET_PTRACER_ANY, 0, 0, 0); }
