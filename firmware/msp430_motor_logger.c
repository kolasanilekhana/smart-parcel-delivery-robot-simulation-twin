/*
 * MSP430 motor step-response data acquisition firmware.
 *
 * Captures a commanded motor voltage and encoder-derived angular velocity,
 * then streams CSV over UART for the Python identification pipeline.
 *
 * IMPORTANT: This source defines the acquisition/control sequence, while
 * board_* functions are hardware-abstraction hooks. Their implementation
 * depends on the exact MSP430 part, clock tree, timer peripherals, encoder
 * interface, motor driver and pin mapping. Do not treat generated demo CSV
 * as physical measurements.
 *
 * UART CSV schema: time_s,input_v,speed_rad_s
 */
#include <stdint.h>
#include <stdio.h>

#define SAMPLE_PERIOD_MS 5u
#define LOG_SAMPLES      800u
#define UART_BAUD        115200u
#define STEP_START_V     3.0f
#define REVERSE_STEP_V  -2.0f

typedef struct {
    uint32_t timestamp_ms;
    float commanded_voltage_v;
    float measured_speed_rad_s;
} motor_sample_t;

/* Board-specific functions to implement using the selected MSP430 headers. */
extern void board_clock_init(void);
extern void board_uart_init(uint32_t baud);
extern void board_motor_pwm_init(void);
extern void board_encoder_init(void);
extern void board_delay_ms(uint16_t ms);
extern void motor_set_voltage(float volts);
extern float encoder_get_speed_rad_s(void);
extern void uart_write_line(const char *line);

int main(void) {
    char line[96];
    uint32_t k;
    float command_v;

    board_clock_init();
    board_uart_init(UART_BAUD);
    board_motor_pwm_init();
    board_encoder_init();

    uart_write_line("time_s,input_v,speed_rad_s\r\n");
    for (k = 0; k < LOG_SAMPLES; ++k) {
        if (k < 30u) command_v = 0.0f;
        else if (k < 420u) command_v = STEP_START_V;
        else command_v = REVERSE_STEP_V;

        motor_set_voltage(command_v);
        board_delay_ms(SAMPLE_PERIOD_MS);
        (void)snprintf(line, sizeof(line), "%0.3f,%0.3f,%0.6f\r\n",
                       (float)(k + 1u) * SAMPLE_PERIOD_MS / 1000.0f,
                       command_v, encoder_get_speed_rad_s());
        uart_write_line(line);
    }
    motor_set_voltage(0.0f);
    for (;;) { /* safe idle */ }
}
