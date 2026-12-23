#include <stdint.h>
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);
void Reset_Handler(void)
{
    *(volatile uint32_t *)0xE000ED88u |= 0xFu << 20; /* floating-point unit on */
    __asm volatile("dsb\n isb");
    for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    main();
    for (;;) {}
}
/* The port may define this to bring the hardware into a safe state. */
__attribute__((weak)) void port_panic(void) {}
static void Fault_Handler(void)
{
    port_panic();
    for (;;) {}
}
__attribute__((weak)) void ADC_IRQHandler(void) { Fault_Handler(); }
typedef void (*vector)(void);
__attribute__((section(".vectors"), used)) static const vector vectors[16 + 86] = {
    (vector)&_estack, Reset_Handler, Fault_Handler, Fault_Handler, Fault_Handler, Fault_Handler, Fault_Handler,
    [16 + 18] = ADC_IRQHandler,
};
