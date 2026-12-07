#include "display.h"

#include <cstdio>
#include <cstring>

#include "../include/st7789/ST7789_TFT.hpp"

// GND     Ground connection for the module. Connect to the GND pin of the Arduino.
// VCC     Provides power for the module. Connect to the 5V pin of the Arduino.
// D0/CLK  SPI Clock pin. Used for providing clock pulse for SPI Communication.
// D1/MOSI Serial Data In pin. Used for sending data to the display.
// RESET   Reset pin to reset the internal buffer of the display.
// DC      Data/ Command Pin. Used to control the type of data sent to the display.
// CS      Chip select pin. Used as the chip select input for the display controller.

namespace
{
    constexpr uint8_t PIN_CS = 17;
    constexpr uint8_t PIN_SCK = 18;
    constexpr uint8_t PIN_MOSI = 19;
    constexpr uint8_t PIN_RST = 20;
    constexpr uint8_t PIN_DC = 21;

    constexpr uint32_t TFT_SPI_FREQ_KHZ = 30000;

    constexpr uint16_t TFT_WIDTH = 135;  // Screen width in pixels
    constexpr uint16_t TFT_HEIGHT = 240; // Screen height in pixels

    constexpr uint16_t OFFSET_COL = 0;
    constexpr uint16_t OFFSET_ROW = 0;

    // Horizontal distance in pixels from one character cell to the next for font TFTFont_ArialRound.
    // Must match the cursor advance of the library, otherwise single redrawn characters do not line up
    // with their neighbours (gap or overlap). Adjust here if that happens.
    constexpr uint16_t CHAR_ADVANCE = 16;

    constexpr size_t FIELD_MAX = 16; // Maximum number of characters of a value field

    /**
     * A value field on the display (fixed x/y position) that remembers which characters are currently
     * shown, so that only characters that really changed have to be redrawn.
     */
    struct TextField
    {
        uint16_t x;
        uint16_t y;
        size_t len;              // number of characters drawn last time
        char shown[FIELD_MAX];   // characters on the display, '\0' = unknown (forces a redraw)
    };

    // All three values are 8 characters wide and start at the same x position, so they are right aligned.
    constexpr uint16_t VALUE_X = 90;

    TextField field_frame{VALUE_X, 46, 0, {}};
    TextField field_fps{VALUE_X, 76, 0, {}};
    TextField field_dur{VALUE_X, 104, 0, {}};

    ST7789_TFT myTFT;

    void invalidate(TextField &f)
    {
        f.len = 0;
        memset(f.shown, 0, sizeof(f.shown));
    }

    void invalidate_all()
    {
        invalidate(field_frame);
        invalidate(field_fps);
        invalidate(field_dur);
    }

    inline char char_at(const char *text, size_t n, size_t i)
    {
        return i < n ? text[i] : ' ';
    }

    /**
     * Draws a value into its field, but only the characters that differ from what is on the display.
     * Neighbouring changed characters are drawn in one go. If the new text is shorter than the previous
     * one, the leftover characters are overwritten with blanks.
     */
    void __not_in_flash_func(draw_field)(TextField &f, const char *text)
    {
        const size_t n = strnlen(text, FIELD_MAX);
        const size_t len = (n > f.len) ? n : f.len;

        size_t i = 0;
        while (i < len)
        {
            if (char_at(text, n, i) == f.shown[i])
            {
                ++i;
                continue;
            }

            // Collect a run of consecutive changed characters
            const size_t start = i;
            char run[FIELD_MAX + 1];
            size_t r = 0;
            while (i < len && char_at(text, n, i) != f.shown[i])
            {
                const char c = char_at(text, n, i);
                run[r++] = c;
                f.shown[i] = c;
                ++i;
            }
            run[r] = '\0';

            myTFT.TFTsetCursor(static_cast<uint16_t>(f.x + start * CHAR_ADVANCE), f.y);
            myTFT.print(run);
        }
        f.len = n;
    }

    void __not_in_flash_func(draw_labels)()
    {
        myTFT.TFTFontNum(myTFT.TFTFont_ArialRound);

        myTFT.TFTsetCursor(0, 46);
        myTFT.print("frame:");

        myTFT.TFTsetCursor(0, 76);
        myTFT.print("fps:");

        myTFT.TFTsetCursor(0, 104);
        myTFT.print("dur:");
    };
}

static constexpr char *beck_view_connector = (char *)"Beck-View-Connector";
static constexpr char *run = (char *)"run";
static constexpr char *eof = (char *)"eof";

void display_init()
{
    //*************** SPI_SPEED + TYPE ***********
    myTFT.TFTInitSPIType(TFT_SPI_FREQ_KHZ, spi0);

    // ******** USER OPTION 1 GPIO *********
    // NOTE if using Hardware SPI clock and data pins will be tied to the chosen interface eg Spi0 CLK=18 DIN=19)

    myTFT.TFTSetupGPIO(PIN_RST, PIN_DC, PIN_CS, PIN_SCK, PIN_MOSI);

    // ****** Screen Setup ******
    myTFT.TFTInitScreenSize(OFFSET_COL, OFFSET_ROW, TFT_WIDTH, TFT_HEIGHT);

    myTFT.TFTST7789Initialize();

    // Rotate display 270 degrees
    myTFT.TFTsetRotation(ST7789_TFT::TFT_rotate_e::TFT_Degrees_270);
}

void DisplayReset(void)
{
    myTFT.TFTfillScreen(ST7789_BLACK);
    invalidate_all(); // nothing is on the display any more
}

void display_start_info(void)
{
    DisplayReset();

    myTFT.TFTFontNum(myTFT.TFTFont_Mia);
    myTFT.TFTdrawText(0, 12, beck_view_connector, ST7789_YELLOW, ST7789_RED);
    myTFT.TFTdrawText(192, 12, run, ST7789_WHITE, ST7789_BLUE);

    draw_labels();
    myTFT.setTextColor(ST7789_WHITE, ST7789_BLACK);
}

void __not_in_flash_func(display_frame_info)(uint32_t frame_counter, float fps, float duration)
{
    char buf[20];

    // Only characters that changed since the last update are redrawn
    snprintf(buf, sizeof(buf), "%8lu", static_cast<unsigned long>(frame_counter));
    draw_field(field_frame, buf);

    snprintf(buf, sizeof(buf), "%8.3f", frame_counter > 0 ? fps : 0.0f);
    draw_field(field_fps, buf);

    snprintf(buf, sizeof(buf), "%8.3f", duration);
    draw_field(field_dur, buf);
}

void __not_in_flash_func(display_error_info)(const char *what, uint32_t count)
{
    char buf[24];
    snprintf(buf, sizeof(buf), "%s err:%lu", what, static_cast<unsigned long>(count));
    myTFT.setTextColor(ST7789_RED, ST7789_BLACK);
    myTFT.TFTsetCursor(0, 126); // look for a proper place toemit error!
    myTFT.print(buf);
    myTFT.setTextColor(ST7789_WHITE, ST7789_BLACK);
}

void __not_in_flash_func(display_eof_info)(uint32_t frame_counter, float avg_fps, float duration)
{
    char buf[20];

    myTFT.TFTFontNum(myTFT.TFTFont_Mia);
    myTFT.TFTdrawText(0, 12, beck_view_connector, ST7789_YELLOW, ST7789_RED);
    myTFT.TFTdrawText(192, 12, eof, ST7789_RED, ST7789_NAVY);

    draw_labels();

    // The values are shown in red, so everything has to be redrawn once
    invalidate_all();
    myTFT.setTextColor(ST7789_RED, ST7789_BLACK);

    snprintf(buf, sizeof(buf), "%8lu", static_cast<unsigned long>(frame_counter));
    draw_field(field_frame, buf);

    snprintf(buf, sizeof(buf), "%8.3f", avg_fps);
    draw_field(field_fps, buf);

    snprintf(buf, sizeof(buf), "%8.3f", duration);
    draw_field(field_dur, buf);

    myTFT.setTextColor(ST7789_WHITE, ST7789_BLACK);
}