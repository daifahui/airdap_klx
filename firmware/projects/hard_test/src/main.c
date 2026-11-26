/* CH572D (QFN20) hardware self-test.
 *
 * Drives PA0..PA11, the complete GPIO set of CH572D, as push-pull outputs and
 * toggles all of them once per second. No USB/RF/UART function is enabled and
 * the reset-default 6.4 MHz HSE clock is kept, so every pin can be probed with
 * a meter, LED or scope to check QFN soldering.
 *
 * PA0/PA1 are the USB D-/D+ pins and PA8 may be the external reset input
 * depending on the chip configuration word. Clear the matching bit in
 * TEST_PIN_MASK when those pins must stay inactive on the target board.
 */

#include "ch572/ch572.h"

#define TEST_PIN_MASK 0x0FFFU /* PA0..PA11 on CH572D QFN20 */

/* Reset default is HSE 32 MHz / 5, see the CH572 register description. */
#define TEST_HCLK_HZ       6400000U
#define TEST_TOGGLE_CYCLES TEST_HCLK_HZ

/* Kept in .data so the image always has an initialised RAM section. */
static volatile uint32_t TEST_level = TEST_PIN_MASK;

static void TEST_PinInit(void) {
    /* Drop alternate functions, the debug interface and the USB analog I/O. */
    R16_PIN_ALTERNATE &= (uint16_t)~(RB_PIN_DEBUG_EN | RB_PIN_USB_EN);
    R16_PIN_ALTERNATE_H = 0;

    /* Preload high, then enable 5 mA push-pull outputs without pull resistors.
     * The weaker drive keeps a solder bridge from drawing the 20 mA setting. */
    R32_PA_PU &= ~TEST_PIN_MASK;
    R32_PA_PD_DRV &= ~TEST_PIN_MASK;
    R32_PA_SET = TEST_PIN_MASK;
    R32_PA_DIR |= TEST_PIN_MASK;
}

static void TEST_TimeInit(void) {
    /* Free-running 32-bit up counter on HCLK; no interrupt is used. */
    SysTick->CTLR = 0;
    SysTick->CNT  = 0;
    SysTick->CMP  = 0xFFFFFFFFU;
    SysTick->SR   = 0;
    SysTick->CTLR = SysTick_CTLR_STCLK | SysTick_CTLR_STE;
}

int main(void) {
    TEST_PinInit();
    TEST_TimeInit();

    uint32_t last = SysTick->CNTL;

    for (;;) {
        uint32_t now = SysTick->CNTL;

        if ((uint32_t)(now - last) >= TEST_TOGGLE_CYCLES) {
            last += TEST_TOGGLE_CYCLES;
            TEST_level ^= TEST_PIN_MASK;
            R32_PA_OUT = TEST_level;
        }
    }
}
