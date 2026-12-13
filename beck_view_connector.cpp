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
constexpr uint32_t FRAME_ADVANCE_DURATION_US = 14000;  ///< Duration in microseconds to maintain frame advance signal.
constexpr uint32_t END_OF_FILM_DURATION_US = 1000000; ///< Duration in microseconds to maintain end-of-film signal.

constexpr uint ADVANCE_FRAME_LED = 25;
constexpr uint END_OF_FILM_LED = 25;

// The projector shutter has a single blade of about 70 degrees. The maximum speed of the shutter is
// 24 frames per second. The time for a single frame is 1/24 = 41.67 ms. The shutter blade covers the
// projector lens for about 70 degrees of the 360 degrees area. The time for the shutter blade
// to cover the lens is 41.67 ms * 70 / 360 = 8.10 ms.
// The shutter blade begins to cover the lens (the optocoupler). This is when the rising edge of the frame
// advance signal is emitted.
// As soon as the lens is uncovered by the shutter blade, the falling edge of the frame advance signal is
// emitted and the frame advance signal is passed on to the FT232H chip (see https://github.com/JuPfu/beck-view-digitalize).
// The signal to the FT232H chip is held high for FRAME_ADVANCE_DURATION_US (5000 us). The FT232H chip sends
// the frame advance signal to the PC.
//
// Debouncing is done by time stamps (no edge interrupt is ever disabled, so no edge can get lost):
//  - A falling edge is only accepted as frame advance if a valid rising edge has been seen before and
//    at least EDGE_RISE_DEBOUNCE_DELAY_US have passed since that rising edge (suppresses chatter on the
//    rising edge and keeps the minimum cover time short, so even 30 fps are possible).
//  - A rising edge is only accepted if at least EDGE_FALL_DEBOUNCE_DELAY_US have passed since the last
//    accepted frame advance. This must be greater than FRAME_ADVANCE_DURATION_US, so that
//    crosstalk from the pass-on pulse (end of the FRAME_ADVANCE_DURATION_US us pulse) can not be taken for a new edge.
constexpr uint EDGE_FALL_DEBOUNCE_DELAY_US = 16000; ///< Min. time between accepted frame advance and next rising edge.
constexpr uint EDGE_RISE_DEBOUNCE_DELAY_US = 2000; ///< Min. time between accepted rising edge and falling edge.

// Commands for the queue to manage updates and events
constexpr uint UPDATE_CMD = 1; ///< Command for updating display.
constexpr uint EOF_CMD = 2;    ///< Command for end-of-film handling.

constexpr uint FRAME_QUEUE_DEPTH = 8; ///< Queue depth between core 0 (ISR) and core 1 (display).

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

static int lock_num;        /// Lock number for the queue spinlock.
static queue_t frame_queue; ///< Queue for frame timing data and command exchange between cores.

// State of the frame advance edge detection (only touched by the GPIO ISR on core 0)
static volatile bool rise_seen = false;     ///< A valid rising edge has been seen, waiting for the falling edge.
static volatile uint32_t last_rise_us = 0;  ///< Time stamp of the last accepted rising edge.
static volatile uint32_t last_frame_us = 0; ///< Time stamp of the last accepted frame advance (falling edge).

static struct pt pt; ///< Protothread control structure.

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
    static queue_entry_t newest_update;
    static queue_entry_t eof_entry;
    static bool have_update;
    static bool have_eof;

    while (1)
    {
        // Wait for an entry to be available in the queue
        PT_WAIT_UNTIL(pt, queue_try_remove(&frame_queue, &queue_entry));

        // Redrawing the display takes longer than one frame period (up to 30 fps). Therefore everything that
        // has piled up in the meantime is drained and only the newest frame update is shown.
        // The end-of-film entry is never skipped.
        have_update = false;
        have_eof = false;
        do
        {
            if (queue_entry.cmd == UPDATE_CMD)
            {
                newest_update = queue_entry;
                have_update = true;
            }
            else if (queue_entry.cmd == EOF_CMD)
            {
                eof_entry = queue_entry;
                have_eof = true;
            }
            else
            {
                // Handle invalid commands
                printf("Invalid command %u\n", queue_entry.cmd);
            }
        } while (queue_try_remove(&frame_queue, &queue_entry));

        if (have_update)
        {
            // Calculate FPS and duration for the frame
            int64_t time_diff_us = absolute_time_diff_us(newest_update.frame_start, newest_update.frame_end);
            float fps = 1.0e6 / time_diff_us;
            float duration = time_diff_us / 1.0e6;

            // Display frame information
            display_frame_info(newest_update.frame_counter, fps, duration);
        }
        if (have_eof)
        {
            // Calculate average FPS and total duration for end-of-film
            int64_t time_diff = absolute_time_diff_us(eof_entry.start_time, eof_entry.frame_end);
            float avg_fps = (1.0e6 / time_diff) * eof_entry.frame_counter;
            float duration = time_diff / 1.0e6;

            // Display end-of-film information
            display_eof_info(eof_entry.frame_counter, avg_fps, duration);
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

/**
 * @brief Puts an entry into the queue without ever blocking.
 *
 * If core 1 is busy drawing and the queue is full, the oldest entries are discarded. They are
 * display updates only; the signals to the FT232H are generated by the PIO and do not depend on the queue.
 */
static void __not_in_flash_func(enqueue_newest)(queue_entry_t *entry)
{
    queue_entry_t discarded;
    while (!queue_try_add(&frame_queue, entry))
    {
        queue_try_remove(&frame_queue, &discarded);
    }
}

/**
 * @brief Handles a rising edge of the frame advance signal (shutter blade starts to cover the optocoupler).
 *
 * Called from the GPIO ISR on core 0 only.
 *
 * @param now Time stamp of the edge in microseconds (time_us_32()).
 */
static void __not_in_flash_func(on_frame_rise)(uint32_t now)
{
    // Accept only if the last frame advance is long enough ago. This also suppresses crosstalk
    // caused by the end of the pass-on pulse on the neighbouring pins.
    if (!rise_seen && (now - last_frame_us) >= EDGE_FALL_DEBOUNCE_DELAY_US)
    {
        rise_seen = true;
        last_rise_us = now;
    }
}

/**
 * @brief Handles a falling edge of the frame advance signal (shutter blade uncovers the optocoupler).
 *
 * This is the actual frame advance event. Called from the GPIO ISR on core 0 only.
 *
 * @param now Time stamp of the edge in microseconds (time_us_32()).
 */
static void __not_in_flash_func(on_frame_fall)(uint32_t now)
{
    if (rise_seen && (now - last_rise_us) >= EDGE_RISE_DEBOUNCE_DELAY_US)
    {
        rise_seen = false;
        last_frame_us = now;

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

        enqueue_newest(&entry); // never blocks inside the ISR

        frame_counter++; // Increment the frame counter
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
        const uint32_t now = time_us_32();
        const bool has_rise = event_mask & GPIO_IRQ_EDGE_RISE;
        const bool has_fall = event_mask & GPIO_IRQ_EDGE_FALL;

        if (has_rise && has_fall)
        {
            // ISR was delayed and both edges are latched: use the current level to find the order
            if (gpio_get(ADVANCE_FRAME_PIN))
            {
                on_frame_fall(now); // last edge was rising
                on_frame_rise(now);
            }
            else
            {
                on_frame_rise(now); // last edge was falling
                on_frame_fall(now);
            }
        }
        else if (has_rise)
        {
            on_frame_rise(now);
        }
        else if (has_fall)
        {
            on_frame_fall(now);
        }
    }
    else if (gpio == END_OF_FILM_PIN)
    {
        if (event_mask & GPIO_IRQ_EDGE_RISE)
        {
            // Disable further end-of-film interrupts
            gpio_set_irq_enabled(END_OF_FILM_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);

            // Disable frame advance interrupts (nothing re-enables them until reset)
            gpio_set_irq_enabled(ADVANCE_FRAME_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
            rise_seen = false;

            // Trigger PIO for end-of-film signal and light LED
            pio[END_OF_FILM_PIN_PIO]->txf[sm[END_OF_FILM_PIN_PIO]] = eof_signal_duration;
            pio[END_OF_FILM_LED_PIO]->txf[sm[END_OF_FILM_LED_PIO]] = eof_signal_duration;

            queue_entry_t entry;
            process_frame_timing(&entry, frame_counter, EOF_CMD); // Process end-of-film timing data

            enqueue_newest(&entry); // never blocks, the EOF entry is not lost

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
 * Both edges stay enabled permanently, debouncing is done by time stamps in the ISR.
 */
void init_signals(void)
{
    gpio_set_irq_callback(gpio_irq_callback_isr); // Set GPIO ISR callback

    // Initialize edge detection state. If the optocoupler is covered right now, a rising edge has already happened.
    const uint32_t now = time_us_32();
    rise_seen = gpio_get(ADVANCE_FRAME_PIN);
    last_rise_us = now - EDGE_RISE_DEBOUNCE_DELAY_US;
    last_frame_us = now - EDGE_FALL_DEBOUNCE_DELAY_US;

    gpio_set_irq_enabled(ADVANCE_FRAME_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);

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

    // Initialize frame queue with a spinlock
    lock_num = spin_lock_claim_unused(true);
    queue_init_with_spinlock(&frame_queue, sizeof(queue_entry_t), FRAME_QUEUE_DEPTH, lock_num);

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