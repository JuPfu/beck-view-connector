/**
 * @file beck-view-connector.cpp
 * @brief Super 8 projector connector using Raspberry Pi Pico and C++.
 */

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/time.h"
#include "pico/util/queue.h"
#include <cstdio>
#include <cstring>
#include <cstdint>

#include "pt_v1_3.h"
#include "frame_timing.h"
#include "display.h"
#include "frame_signal.pio.h"

// Forward declaration
void init_signals(void);

// Define GPIO pins
constexpr uint MOTOR_PIN = 0; //< GPIO pin set permantly high on EOF to stop projector motor.
constexpr uint RESET_PIN = 1; ///< GPIO pin set high on button press.

constexpr uint PASS_ON_FRAME_ADVANCE_PIN = 2; //< GPIO pin to propagate frame advance signal.
constexpr uint PASS_ON_END_OF_FILM_PIN = 3;   ///< GPIO pin to propagate end-of-film signal.

constexpr uint ADVANCE_FRAME_PIN = 4;
constexpr uint END_OF_FILM_PIN = 5;

// Signal durations
constexpr uint32_t FRAME_ADVANCE_DURATION_US = 10000; ///< Duration in microseconds to maintain frame advance signal.
constexpr uint32_t END_OF_FILM_DURATION_US = 1000000; ///< Duration in microseconds to maintain end-of-film signal.

constexpr uint ADVANCE_FRAME_LED = 25;
constexpr uint END_OF_FILM_LED = 25;

// The projector shutter has a single blade of about 70 degrees. The maximum speed of the shutter is
// 24 frames per second. The time for a single frame is 1/24 = 41.67 ms. The shutter blade covers the
// projector lens for about 70 degrees of the 360 degrees area. The time for the shutter blade
// to cover the lens is 41.67 ms * 70 / 360 = 8.10 ms.
// The shutter blade begins to cover the lens (the optocoupler). This is when the rising edge of the frame
// advance signal is emitted. During the EDGE_RISE_DEBOUNCE_DELAY_US time (2000 us) rising edge interrupts
// are disabled.
// As soon as the lens is uncovered by the shutter blade, the falling edge of the frame advance signal is
// emitted and the frame advance signal is passed on to the FT232H chip (see https://github.com/JuPfu/beck-view-digitalize).
// The signal to the FT232H chip is held high for FRAME_ADVANCE_DURATION_US (5000 us). The FT232H chip sends
// the frame advance signal to the PC.
// There shall be no further edge fall interrupts while the frame advance signal is emitted to the FT232H chip.
// Therefore the debounce delay for the falling edge (EDGE_FALL_DEBOUNCE_DELAY_US) must be greater than
// FRAME_ADVANCE_DURATION_US.
//
constexpr uint EDGE_FALL_DEBOUNCE_DELAY_US = 12000; ///< Debounce duration for falling edge.
constexpr uint EDGE_RISE_DEBOUNCE_DELAY_US = 2000;  ///< Debounce duration for rising edge.

// Commands for the queue to manage updates and events
constexpr uint UPDATE_CMD = 1; ///< Command for updating display.
constexpr uint EOF_CMD = 2;    ///< Command for end-of-film handling.

constexpr uint ADVANCE_FRAME_PIN_PIO = 0; ///< Signal for frame advance.
constexpr uint END_OF_FILM_PIN_PIO = 1;   ///< Signal for end-of-film.
constexpr uint ADVANCE_FRAME_LED_PIO = 2; ///< Signal for frame advance.
constexpr uint END_OF_FILM_LED_PIO = 3;   ///< Signal for frame advance.

// PIO (Programmable I/O) setup for signal handling
static PIO pio[4];     ///< Array of PIO instances.
static uint sm[4];     ///< Array of state machines for PIO.
static uint offset[4]; ///< Offset addresses for PIO programs.

static uint32_t frame_signal_duration = 0; ///< Frame advance signal duration in system clock cycles.
static uint32_t eof_signal_duration = 0;   ///< End-of-film signal duration in system clock cycles.

static uint frame_counter = 0; ///< Frame counter to track total frames processed.

static volatile uint irq_status = 0; ///< Stores IRQ status for frame advance signal.

static int lock_num;        /// Lock number for critical section.
static queue_t frame_queue; ///< Queue for frame timing data and command exchange between cores.

static volatile uint32_t alarm_failures = 0; // written in ISR (core 0), read on core 1

static uint32_t shown_failures = 0;
static bool got;

static struct pt pt; ///< Protothread control structure.

critical_section_t cs1; ///< Critical section to protect shared resources.

static constexpr int RISE = 0;
static constexpr int FALL = 1;

/**
 * @brief Protothread for updating the display with frame timing and status information.
 *
 * @param pt Pointer to the protothread control structure.
 * @return Protothread state.
 */
static PT_THREAD(update_display(struct pt *pt))
{
    PT_BEGIN(pt);

    static queue_entry_t queue_entry;

    while (1)
    {
        // Wait for an entry to be available in the queue
        PT_WAIT_UNTIL(pt, (got = queue_try_remove(&frame_queue, &queue_entry)) ||
                              alarm_failures != shown_failures);

        if (alarm_failures != shown_failures)
        {
            shown_failures = alarm_failures;
            display_error_info("alarm", shown_failures);
        }
        if (!got)
            continue;

        if (queue_entry.cmd == UPDATE_CMD)
        {
            // Calculate FPS and duration for the frame
            int64_t time_diff_us = absolute_time_diff_us(queue_entry.frame_start, queue_entry.frame_end);
            float fps = 1.0e6 / time_diff_us;
            float duration = time_diff_us / 1.0e6;

            // Display frame information
            display_frame_info(queue_entry.frame_counter, fps, duration);
        }
        else if (queue_entry.cmd == EOF_CMD)
        {
            // Calculate average FPS and total duration for end-of-film
            int64_t time_diff = absolute_time_diff_us(queue_entry.start_time, queue_entry.frame_end);
            float avg_fps = (1.0e6 / time_diff) * queue_entry.frame_counter;
            float duration = time_diff / 1.0e6;

            // Display end-of-film information
            display_eof_info(queue_entry.frame_counter, avg_fps, duration);
        }
        else
        {
            // Handle invalid commands
            printf("Invalid command %u\n", queue_entry.cmd);
        }
    }

    PT_END(pt);
}

/**
 * @brief Secondary core entry point for display-related tasks.
 */
void core1_entry()
{
    display_init();                // Initialize the display
    display_start_info();          // Display startup information
    PT_INIT(&pt);                  // Initialize the protothread
    pt_add_thread(update_display); // Add the display update thread
    pt_schedule_start;             // Start protothread scheduling
}

/**
 * @brief Initialize the LED pin and provide a blinking status.
 *
 * @return int Returns PICO_OK on successful initialization.
 */
int led_init(void)
{
    gpio_init(PICO_DEFAULT_LED_PIN);              // Initialize default LED pin
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT); // Set as output

    for (int i = 0; i < 5; i++)
    {
        gpio_put(PICO_DEFAULT_LED_PIN, true);  // Turn LED on
        sleep_ms(500);                         // Wait 500ms
        gpio_put(PICO_DEFAULT_LED_PIN, false); // Turn LED off
        sleep_ms(500);                         // Wait 500ms
    }
    return PICO_OK;
}

/**
 * @brief Initialize a GPIO pin with specified pull and direction.
 *
 * @param gpio Pin number to initialize.
 * @param pull_up Set to true to enable pull-up; false for pull-down.
 * @param is_output Set to true to configure as output; false for input.
 */
void init_gpio_pin(uint gpio, bool pull_up, bool is_output)
{
    gpio_init(gpio);                                    // Initialize the GPIO pin
    gpio_set_dir(gpio, is_output ? GPIO_OUT : GPIO_IN); // Configure as input or output
    gpio_set_pulls(gpio, pull_up, !pull_up);
    if (is_output && gpio != MOTOR_PIN)
    {
        gpio_put(gpio, 1); // Set output level to high if output
    }
}

/**
 * @brief Initialize the GPIO pins for frame advance and end-of-film signals.
 */
void init_pins()
{
    init_gpio_pin(ADVANCE_FRAME_PIN, false, false);       // Configure frame advance pin as input
    init_gpio_pin(END_OF_FILM_PIN, false, false);         // Configure end-of-film pin as input
    init_gpio_pin(PASS_ON_FRAME_ADVANCE_PIN, true, true); // Configure pass-on frame advance pin as output
    init_gpio_pin(PASS_ON_END_OF_FILM_PIN, true, true);   // Configure pass-on end-of-film pin as output
    init_gpio_pin(RESET_PIN, false, false);               // Configure reset pin as input
    init_gpio_pin(MOTOR_PIN, false, true);                // Configure motor pin as output
    init_gpio_pin(ADVANCE_FRAME_LED, true, true);         // Configure frame advance LED as output
    init_gpio_pin(END_OF_FILM_LED, true, true);           // Configure end of film LED pin as output
}

/**
 * @brief Configures a PIO instance and state machine for signal generation.
 *
 * @param program Pointer to the PIO program.
 * @param pio Pointer to the PIO instance.
 * @param sm Pointer to the state machine.
 * @param offset Pointer to the program offset.
 * @param gpio_base Base GPIO pin for the PIO program.
 */
void pio_setup(const pio_program_t *program, PIO *pio, uint *sm, uint *offset, uint gpio_base)
{
    // Claim a free PIO and state machine, and load the program for the specified GPIO range
    bool rc = pio_claim_free_sm_and_add_program_for_gpio_range(program, pio, sm, offset, gpio_base, 1, true);
    hard_assert(rc);                                          // Ensure PIO program setup succeeded
    frame_signal_program_init(*pio, *sm, *offset, gpio_base); // Initialize the PIO program
    pio_sm_set_enabled(*pio, *sm, true);                      // Enable the state machine
}

// Arms the OPPOSITE edge of the one that was just handled (no locking inside)
static void __not_in_flash_func(arm_opposite_edge)(int handled_edge)
{
    const bool next_is_fall = (handled_edge == RISE);
    irq_status = next_is_fall ? 1 : 0;
    gpio_set_irq_enabled(ADVANCE_FRAME_PIN, next_is_fall ? GPIO_IRQ_EDGE_FALL : GPIO_IRQ_EDGE_RISE, true);
}

/**
 * @brief Enables edge interrupt for frame advance signal after debounce delay.
 *
 * @param id Alarm ID (unused).
 * @param user_data Additional user data.
 * @return int64_t Always returns 0.
 */
int64_t __not_in_flash_func(enable_frame_advance_edge_irq)(alarm_id_t id, void *user_data)
{
    critical_section_enter_blocking(&cs1);
    arm_opposite_edge(static_cast<int>(reinterpret_cast<uintptr_t>(user_data)));
    critical_section_exit(&cs1);
    return 0;
}

static void __not_in_flash_func(arm_edge_irq)(uint32_t delay_us, int handled_edge)
{
    void *ud = reinterpret_cast<void *>(static_cast<uintptr_t>(handled_edge));
    if (add_alarm_in_us(delay_us, enable_frame_advance_edge_irq, ud, false) <= 0)
    {
        arm_opposite_edge(handled_edge); // fallback; the ISR already holds cs1
        alarm_failures = alarm_failures + 1;
    }
}

/**
 * @brief GPIO interrupt service routine to handle signal events.
 *
 * Handles frame advance and end-of-film signals, processes timing data,
 * and queues updates for the display.
 *
 * @param gpio GPIO pin triggering the interrupt.
 * @param event_mask Mask indicating the type of event (rise/fall).
 */
void __not_in_flash_func(gpio_irq_callback_isr)(uint gpio, uint32_t event_mask)
{
    if (gpio == ADVANCE_FRAME_PIN)
    {
        critical_section_enter_blocking(&cs1);

        gpio_set_irq_enabled(ADVANCE_FRAME_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
        if (event_mask & GPIO_IRQ_EDGE_FALL)
        {
            if (irq_status == 1) // If a valid signal is detected
            {
                irq_status = 3; // Update IRQ status
                if (frame_counter == 0)
                {
                    init_frame_timing(); // Initialize frame timing at the start
                    // Enable end-of-film detection
                    gpio_set_irq_enabled(END_OF_FILM_PIN, GPIO_IRQ_EDGE_RISE, true);
                }

                // Trigger PIO for frame advance signal and light LED
                pio[ADVANCE_FRAME_PIN_PIO]->txf[sm[ADVANCE_FRAME_PIN_PIO]] = frame_signal_duration;
                pio[ADVANCE_FRAME_LED_PIO]->txf[sm[ADVANCE_FRAME_LED_PIO]] = frame_signal_duration;

                queue_entry_t entry = {0};                               // Initialize queue entry
                process_frame_timing(&entry, frame_counter, UPDATE_CMD); // Process frame timing data

                queue_add_blocking(&frame_queue, &entry); // Add processed data to the queue

                // Re-enable IRQ after debounce delay
                arm_edge_irq(EDGE_FALL_DEBOUNCE_DELAY_US, FALL);

                frame_counter++; // Increment the frame counter
            }
        }
        else if (event_mask & GPIO_IRQ_EDGE_RISE)
        {
            if (irq_status == 0) // Detect valid rising edge
            {
                irq_status = 2; // Update IRQ status

                // Re-enable IRQ after debounce delay
                arm_edge_irq(EDGE_FALL_DEBOUNCE_DELAY_US, RISE);
            }
        }

        critical_section_exit(&cs1); // Exit critical section
    }
    else if (gpio == END_OF_FILM_PIN)
    {
        if (event_mask & GPIO_IRQ_EDGE_RISE)
        {
            // Disable further end-of-film interrupts
            gpio_set_irq_enabled(END_OF_FILM_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);

            critical_section_enter_blocking(&cs1);
            gpio_set_irq_enabled(ADVANCE_FRAME_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
            critical_section_exit(&cs1); // Exit critical section

            // Trigger PIO for end-of-film signal and light LED
            pio[END_OF_FILM_PIN_PIO]->txf[sm[END_OF_FILM_PIN_PIO]] = eof_signal_duration;
            pio[END_OF_FILM_LED_PIO]->txf[sm[END_OF_FILM_LED_PIO]] = eof_signal_duration;

            queue_entry_t entry;
            process_frame_timing(&entry, frame_counter, EOF_CMD); // Process end-of-film timing data

            queue_add_blocking(&frame_queue, &entry); // Add processed data to the queue

            gpio_put(MOTOR_PIN, 1); // stop motor of projector

            frame_counter = 0; // Reset frame counter
        }
    }
    else if (gpio == RESET_PIN)
    {
        if (event_mask & GPIO_IRQ_EDGE_FALL)
        {
            // Temporarily disable reset interrupts
            gpio_set_irq_enabled(RESET_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);

            for (int i = 0; i < count_of(pio); i++)
            {
                if (pio_sm_is_claimed(pio[i], sm[i]))
                {
                    pio_sm_drain_tx_fifo(pio[i], sm[i]);
                }
            }

            frame_counter = 0; // Reset frame counter

            // Do not call gpio_init() on pins 2, 3 and 25. That resets their function to SIO and disconnects them from the PIO.
            // Reset motor pin should be suffcient
            gpio_put(MOTOR_PIN, 0);

            init_signals(); // Initialize signals and their interrupts

            display_start_info(); // Display startup information
        }
    }
    else
    {
        printf("Unhandled GPIO interrupt on pin %u\n", gpio);
    }
}

/**
 * @brief Initializes the frame advance signal GPIO and ISR.
 *
 * Configures interrupts on ADVANCE_FRAME_PIN and initializes state.
 */
void init_signals(void)
{
    gpio_set_irq_callback(gpio_irq_callback_isr); // Set GPIO ISR callback

    // Initialize IRQ status and configure edge detection
    irq_status = gpio_get(ADVANCE_FRAME_PIN);
    gpio_set_irq_enabled(ADVANCE_FRAME_PIN, irq_status ? GPIO_IRQ_EDGE_FALL : GPIO_IRQ_EDGE_RISE, true);

    gpio_set_irq_enabled(RESET_PIN, GPIO_IRQ_EDGE_FALL, true);

    // Enable IRQ for the bank if not already enabled
    if (!irq_is_enabled(IO_IRQ_BANK0))
    {
        irq_set_enabled(IO_IRQ_BANK0, true);
    }
}

/**
 * @brief Main function for initialization and running of threads and interrupts.
 *
 * Initializes GPIO, interrupts, and launches secondary core for display updates.
 *
 * @return int Returns PICO_OK on successful execution.
 */
int main()
{
    // Overclock Pico to 200 MHz
    if (!set_sys_clock_khz(200000, true))
    {
        panic("Failed to set system clock to 200 MHz");
    }

    stdio_init_all(); // Initialize standard I/O

    critical_section_init(&cs1); // Initialize critical section

    // Initialize frame queue with a spinlock
    lock_num = spin_lock_claim_unused(true);
    queue_init_with_spinlock(&frame_queue, sizeof(queue_entry_t), 1, lock_num);

    multicore_reset_core1();             // Reset core 1
    multicore_launch_core1(core1_entry); // Launch core 1 entry function

    // led_init(); // Initialize and blink LED as a status indicator

    hard_assert(EDGE_FALL_DEBOUNCE_DELAY_US > FRAME_ADVANCE_DURATION_US);
    // Calculate signal durations in clock cycles
    const uint32_t sys_clock = clock_get_hz(clk_sys);
    frame_signal_duration = (sys_clock * (FRAME_ADVANCE_DURATION_US / 1.0e6)) - 2;
    eof_signal_duration = (sys_clock * (END_OF_FILM_DURATION_US / 1.0e6)) - 2;

    // Initialize GPIO pins
    init_pins();

    // Setup PIO for signal generation
    pio_setup(&frame_signal_program, &pio[ADVANCE_FRAME_PIN_PIO], &sm[ADVANCE_FRAME_PIN_PIO], &offset[ADVANCE_FRAME_PIN_PIO], PASS_ON_FRAME_ADVANCE_PIN);
    pio_setup(&frame_signal_program, &pio[END_OF_FILM_PIN_PIO], &sm[END_OF_FILM_PIN_PIO], &offset[END_OF_FILM_PIN_PIO], PASS_ON_END_OF_FILM_PIN);
    pio_setup(&frame_signal_program, &pio[ADVANCE_FRAME_LED_PIO], &sm[ADVANCE_FRAME_LED_PIO], &offset[ADVANCE_FRAME_LED_PIO], ADVANCE_FRAME_LED);
    pio_setup(&frame_signal_program, &pio[END_OF_FILM_LED_PIO], &sm[END_OF_FILM_LED_PIO], &offset[END_OF_FILM_LED_PIO], END_OF_FILM_LED);

    // Initialize signals and their interrupts
    init_signals();

    // Main loop (as all work is done in interrupt handlers this loop is empty and could be removed)
    while (true)
    {
        tight_loop_contents();
    }

    return 0;
}
