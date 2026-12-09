/*
 * Board-specific acquisition firmware for TI MSP-EXP430G2ET LaunchPad
 * Target MCU: MSP430G2553 (DIP-20 target device supplied with the kit)
 * Toolchain: TI MSP430 compiler / Code Composer Studio, device header msp430.h
 *
 * Single-motor characterization channel:
 *   P1.6 / TA0.1  -> H-bridge PWM input (verify driver input compatibility)
 *   P1.4          -> H-bridge direction input
 *   P2.0          -> single-channel encoder pulse input (rising-edge count)
 *   P1.1/UCA0RXD  <- LaunchPad backchannel UART RX (not used)
 *   P1.2/UCA0TXD  -> LaunchPad backchannel UART TX -> PC serial terminal
 *   GND           -> common signal ground between LaunchPad and motor driver
 *
 * IMPORTANT: This is real, board-targeted C source, but has NOT been flashed
 * or measured on a physical board in this environment. Set ENCODER_CPR to the
 * encoder's measured counts/revolution (after gearing) before using results.
 * Motor supply must be external and within the H-bridge/motor ratings. Never
 * power a motor from the LaunchPad GPIO or 3.3-V rail.
 *
 * CSV: time_s,input_v,speed_rad_s
 * The input_v field is the requested motor-terminal voltage estimate based
 * on PWM duty and the separately measured motor supply, not a voltage ADC
 * measurement. For true terminal voltage, add a properly scaled ADC divider.
 */
#include <msp430.h>
#include <stdint.h>
#include <stdio.h>

#define SMCLK_HZ          1000000UL
#define UART_BAUD         9600UL
#define SAMPLE_PERIOD_MS  20u       /* 50 Hz; conservative for ASCII UART logging */
#define LOG_SAMPLES       300u
#define PWM_PERIOD        1000u
#define MOTOR_SUPPLY_V    6.0f      /* SET to actual external motor supply */
#define ENCODER_CPR       360u      /* SET to encoder counts/rev after gearbox */
#define STEP_DUTY         40u
#define REVERSE_DUTY      30u

static volatile uint32_t encoder_edges = 0;
static volatile uint32_t last_sample_edges = 0;
static volatile int8_t motor_direction = 1;
static volatile uint16_t pwm_duty = 0;

static void clock_init_1mhz(void) {
    if (CALBC1_1MHZ == 0xFF) for (;;) { }
    DCOCTL = 0;
    BCSCTL1 = CALBC1_1MHZ;
    DCOCTL = CALDCO_1MHZ;
}

static void uart_init(void) {
    P1SEL  |= BIT1 | BIT2;
    P1SEL2 |= BIT1 | BIT2;
    UCA0CTL1 |= UCSWRST;
    UCA0CTL1 = UCSWRST | UCSSEL_2;  /* SMCLK */
    UCA0BR0 = 104;                  /* 1 MHz / 9600, modulation for baud accuracy */
    UCA0BR1 = 0;
    UCA0MCTL = UCBRS0;
    UCA0CTL1 &= ~UCSWRST;
}

static void uart_putc(char c) {
    while (!(IFG2 & UCA0TXIFG)) { }
    UCA0TXBUF = (uint8_t)c;
}

static void uart_puts(const char *s) {
    while (*s) uart_putc(*s++);
}

static void pwm_motor_init(void) {
    P1DIR |= BIT4 | BIT6;
    P1OUT &= ~BIT4;
    P1SEL |= BIT6;                 /* P1.6 = TA0.1 on MSP430G2553 */
    TA0CCR0 = PWM_PERIOD - 1;
    TA0CCTL1 = OUTMOD_7;
    TA0CCR1 = 0;
    TA0CTL = TASSEL_2 | MC_1 | TACLR; /* SMCLK, up mode */
}

static void encoder_init(void) {
    P2DIR &= ~BIT0;
    P2REN |= BIT0;
    P2OUT |= BIT0;                 /* pull-up for open-collector encoder */
    P2IES &= ~BIT0;                /* rising edge */
    P2IFG &= ~BIT0;
    P2IE  |= BIT0;
}

static void motor_set(int8_t direction, uint16_t duty_percent) {
    if (duty_percent > 95u) duty_percent = 95u;
    motor_direction = (direction >= 0) ? 1 : -1;
    if (motor_direction > 0) P1OUT |= BIT4;
    else                     P1OUT &= ~BIT4;
    pwm_duty = duty_percent;
    TA0CCR1 = (uint16_t)((PWM_PERIOD * duty_percent) / 100u);
}

static float encoder_speed_rad_s(void) {
    uint32_t now, delta;
    __disable_interrupt();
    now = encoder_edges;
    delta = now - last_sample_edges;
    last_sample_edges = now;
    __enable_interrupt();
    if (ENCODER_CPR == 0u) return 0.0f;
    return ((float)delta * 6.28318530718f / (float)ENCODER_CPR) /
           ((float)SAMPLE_PERIOD_MS / 1000.0f) * (float)motor_direction;
}

#pragma vector=PORT2_VECTOR
__interrupt void port2_isr(void) {
    if (P2IFG & BIT0) {
        ++encoder_edges;
        P2IFG &= ~BIT0;
    }
}

int main(void) {
    char line[80];
    uint16_t k;
    float command_v, speed;

    WDTCTL = WDTPW | WDTHOLD;
    clock_init_1mhz();
    uart_init();
    pwm_motor_init();
    encoder_init();
    __enable_interrupt();

    uart_puts("time_s,input_v,speed_rad_s\r\n");
    for (k = 0; k < LOG_SAMPLES; ++k) {
        if (k < 25u) {
            motor_set(1, 0u);
            command_v = 0.0f;
        } else if (k < 200u) {
            motor_set(1, STEP_DUTY);
            command_v = MOTOR_SUPPLY_V * ((float)STEP_DUTY / 100.0f);
        } else {
            motor_set(-1, REVERSE_DUTY);
            command_v = -MOTOR_SUPPLY_V * ((float)REVERSE_DUTY / 100.0f);
        }

        __delay_cycles((SMCLK_HZ / 1000UL) * SAMPLE_PERIOD_MS);
        speed = encoder_speed_rad_s();
        (void)snprintf(line, sizeof(line), "%0.3f,%0.3f,%0.5f\r\n",
                       ((float)(k + 1u) * SAMPLE_PERIOD_MS) / 1000.0f,
                       command_v, speed);
        uart_puts(line);
    }
    motor_set(1, 0u);
    uart_puts("# acquisition_complete\r\n");
    for (;;) { }
}
