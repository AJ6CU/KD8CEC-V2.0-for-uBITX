/**************************************************************************
  2.0: a write-only status display on a character LCD with an I2C
  backpack (PCF8574), beside the Nextion protocol (uBITX CEC Desktop).
  The other choice to the 2.8" TFT (ubitx_tft_status.ino): one or the other.

  It shows the dial frequency, the mode, the VFO and RX/TX. Nothing is
  read from the display, so the Nextion (or uBITX CEC Desktop) stays the
  radio's real user interface.

  Sizes: 16 x 2 (LCD_STATUS_1602) or 20 x 4 (LCD_STATUS_2004), set in
  ubitx.h. The address is the Settings Editor's I2C LCD address (EEPROM
  190, I2C_LCD_MASTER); 0x27 when it isn't set. The LCD shares the I2C
  bus with the Si5351 (and the EEPROM): A4/A5 on a Nano, GP20/GP21 on
  the Pico. On the Pico the bus runs at 400 kHz; the LCD is written at
  100 kHz (a PCF8574's limit) and the bus put back after.

  PICO: RP2040 PINS ARE NOT 5 V TOLERANT. Most backpacks pull SDA/SCL up
  to their own supply, usually 5 V: use one powered from 3.3 V, remove
  its pull-ups, or put a level shifter between it and the Pico.

  With no LCD on the bus (no answer at start-up) nothing more is sent.
  Turned on by USE_LCD_STATUS in ubitx.h.
**************************************************************************/
#ifdef USE_LCD_STATUS

#ifndef UBITX_DISPLAY_NEXTION
  #error USE_LCD_STATUS is a status display beside the Nextion protocol: UBITX_DISPLAY_NEXTION is needed
#endif
#ifdef USE_TFT_STATUS
  #error USE_LCD_STATUS and USE_TFT_STATUS: select only one status display
#endif
#if defined(LCD_STATUS_1602) && defined(LCD_STATUS_2004)
  #error Select only one of LCD_STATUS_1602 and LCD_STATUS_2004
#endif

#ifdef LCD_STATUS_2004
  #define LCDS_COLS 20
  #define LCDS_ROWS 4
#else
  #define LCDS_COLS 16
  #define LCDS_ROWS 2
#endif

//PCF8574 backpack bits: P0 RS, P1 RW, P2 EN, P3 backlight, P4-P7 data
#define LCDS_RS        0x01
#define LCDS_EN        0x04
#define LCDS_BACKLIGHT 0x08
#define LCDS_POLL_MS   100

//The Pico's bus runs at 400 kHz for the Si5351 (Wire.setClock in setup)
#ifdef RASPBERRYPIPICO
  #define LCDS_SLOW()   Wire.setClock(100000)
  #define LCDS_FAST()   Wire.setClock(400000)
#else
  #define LCDS_SLOW()
  #define LCDS_FAST()
#endif

char lcdsPresent = 0;
unsigned long lcdsShownFreq = 0xFFFFFFFF;
char lcdsShownMode = -1;
char lcdsShownVfo = -1;
char lcdsShownTx = -1;
unsigned long lcdsLastPoll = 0;

static void lcdsExpander(uint8_t data)
{
  Wire.beginTransmission(I2C_LCD_MASTER_ADDRESS);
  Wire.write(data | LCDS_BACKLIGHT);
  Wire.endTransmission();
}

//The data and RS settle first with EN low, then EN is pulsed: the HD44780
//needs RS set before EN rises (as KD8CEC's own I2C LCD code does it)
static void lcdsNibble(uint8_t data)
{
  lcdsExpander(data & ~LCDS_EN);
  lcdsExpander(data | LCDS_EN);
  delayMicroseconds(1);
  lcdsExpander(data & ~LCDS_EN);
  delayMicroseconds(50);
}

static void lcdsSend(uint8_t value, uint8_t mode)
{
  lcdsNibble((value & 0xF0) | mode);
  lcdsNibble(((value << 4) & 0xF0) | mode);
}

static void lcdsAt(uint8_t col, uint8_t row)
{
  static const uint8_t rowStart[4] = {0x00, 0x40, 0x14, 0x54};
  lcdsSend(0x80 | (rowStart[row] + col), 0);
}

static void lcdsPrint(const char *s)
{
  while (*s)
    lcdsSend(*s++, LCDS_RS);
}

//e.g. "14.074.000" or " 7.074.000"
static void lcdsDrawFrequency(unsigned long f)
{
  char buf[11];
  char *p = buf + 10;
  *p = 0;
  for (uint8_t i = 0; i < 7; i++)
  {
    if (i == 3 || i == 6)
      *--p = '.';
    *--p = '0' + (f % 10);
    f /= 10;
  }
  *--p = f ? '0' + (f % 10) : ' ';
#ifdef LCD_STATUS_2004
  lcdsAt(2, 1);
  lcdsPrint(buf);
  lcdsPrint(" MHz");
#else
  lcdsAt(0, 0);
  lcdsPrint(buf);
#endif
}

//Mode as one number, so a change of either cwMode or isUSB is noticed
static char lcdsModeCode(void)
{
  return (cwMode * 2) + (isUSB ? 1 : 0);
}

static void lcdsDrawModeAndVfo(void)
{
  static const char names[] = "LSBUSBCWLCWUCW ";
  char mode[4];
  uint8_t i = (cwMode == 0 ? (isUSB ? 1 : 0) : (cwMode < 3 ? cwMode + 1 : 4)) * 3;
  mode[0] = names[i];
  mode[1] = names[i + 1];
  mode[2] = names[i + 2];
  mode[3] = 0;
#ifdef LCD_STATUS_2004
  lcdsAt(0, 2);
#else
  lcdsAt(LCDS_COLS - 3, 0);
#endif
  lcdsPrint(mode);
#ifdef LCD_STATUS_2004
  lcdsAt(LCDS_COLS - 5, 2);
#else
  lcdsAt(0, 1);
#endif
  lcdsPrint(vfoActive == VFO_B ? "VFO B" : "VFO A");
}

static void lcdsDrawTx(char tx)
{
  lcdsAt(LCDS_COLS - 2, LCDS_ROWS - 1);
  lcdsPrint(tx ? "TX" : "RX");
}

//Called at the end of setup(): the Si5351's start-up has already begun Wire.
void lcdStatusBegin(void)
{
  //setup() reads the I2C LCD address only for KD8CEC's own LCD display types
  //(USE_I2C_LCD), so with the Nextion it is read here
  EEPROMTYPE.get(I2C_LCD_MASTER, I2C_LCD_MASTER_ADDRESS);
  if (I2C_LCD_MASTER_ADDRESS < 0x10 || I2C_LCD_MASTER_ADDRESS > 0xF0)
    I2C_LCD_MASTER_ADDRESS = I2C_LCD_MASTER_ADDRESS_DEFAULT;

  LCDS_SLOW();
  Wire.beginTransmission(I2C_LCD_MASTER_ADDRESS);
  lcdsPresent = (Wire.endTransmission() == 0);
  if (!lcdsPresent)
  {
    LCDS_FAST();
    return;
  }

  //HD44780 into 4-bit mode (datasheet figure 24)
  delay(50);
  lcdsExpander(0);
  lcdsNibble(0x30);
  delay(5);
  lcdsNibble(0x30);
  delay(5);
  lcdsNibble(0x30);
  delayMicroseconds(150);
  lcdsNibble(0x20);
  lcdsSend(0x28, 0);       //4 bits, 2 lines (4-line panels are 2 lines inside), 5x8
  lcdsSend(0x0C, 0);       //display on, no cursor, no blink
  lcdsSend(0x01, 0);       //clear
  delay(2);
  lcdsSend(0x06, 0);       //left to right, no shift

#ifdef LCD_STATUS_2004
  lcdsAt(0, 0);
  lcdsPrint("KD8CEC ");
  {
    //FIRMWARE_VERSION_INFO is in flash
    const char *v = (const char *)FIRMWARE_VERSION_INFO;
    char c;
    while ((c = pgm_read_byte(v++)) != 0)
      lcdsSend(c, LCDS_RS);
  }
#endif

  lcdsShownFreq = 0xFFFFFFFF;
  lcdsShownMode = -1;
  lcdsShownVfo = -1;
  lcdsShownTx = -1;
  LCDS_FAST();
  lcdStatusUpdate();
}

//Called from loop(). Draws only what changed. While transmitting only RX/TX
//is redrawn, so the I2C traffic doesn't upset CW keying timing.
void lcdStatusUpdate(void)
{
  if (!lcdsPresent || millis() - lcdsLastPoll < LCDS_POLL_MS)
    return;
  lcdsLastPoll = millis();
  if (inTx == lcdsShownTx && (inTx || (frequency == lcdsShownFreq
      && lcdsModeCode() == lcdsShownMode && vfoActive == lcdsShownVfo)))
    return;                         //nothing changed: the bus left at its speed

  LCDS_SLOW();
  if (inTx != lcdsShownTx)
  {
    lcdsShownTx = inTx;
    lcdsDrawTx(inTx);
  }
  if (inTx)
  {
    LCDS_FAST();
    return;
  }

  if (frequency != lcdsShownFreq)
  {
    lcdsShownFreq = frequency;
    lcdsDrawFrequency(frequency);
  }
  if (lcdsModeCode() != lcdsShownMode || vfoActive != lcdsShownVfo)
  {
    lcdsShownMode = lcdsModeCode();
    lcdsShownVfo = vfoActive;
    lcdsDrawModeAndVfo();
  }
  LCDS_FAST();
}

#endif
