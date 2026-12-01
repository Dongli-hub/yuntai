/*
 * SWD bring-up diagnostic:
 * Do not call SysConfig or initialize any peripheral. The core only waits in a
 * busy loop, which makes it possible to distinguish an application-init problem
 * from a board-level SWD problem.
 */

int main(void)
{
    volatile unsigned int keep_alive = 0u;

    while (1) {
        keep_alive++;
        __asm__ volatile ("nop");
    }
}
