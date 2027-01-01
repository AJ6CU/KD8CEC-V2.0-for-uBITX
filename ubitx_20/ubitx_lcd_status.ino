/**************************************************************************
  1.21: a write-only status display on a character LCD with an I2C
  backpack (PCF8574), beside the Nextion protocol (uBITX CEC Desktop).

  Nothing is read from the display, so the Nextion (or uBITX CEC Desktop)
  stays the radio's real user interface.

    16 x 2:  14.074.000   USB      20 x 4:  RX  RIT +120   SPLIT
             VFO A         RX               A 14.074.000      USB  (tuned)
                                            B 14.150.000      USB  (the other)
                                            STEP 10 Hz    TX OFF
                                in split:   B 14.150.800 TX  CWU  (where it transmits)

  20 x 4: the RIT offset (receive from transmit) and SPLIT only when on; the
  knob step; TX OFF when the radio would refuse to transmit -- TX inhibit,
  or the TX lock with where it would transmit outside every band.

  Sizes: 16 x 2 (LCD_STATUS_1602) or 20 x 4 (LCD_STATUS_2004), set in
  ubitx.h. The address is the Settings Editor's I2C LCD address (EEPROM
  190, I2C_LCD_MASTER); 0x27 when it isn't set. The LCD shares the I2C
  bus (A4/A5) with the Si5351.

  With no LCD on the bus (no answer at start-up) nothing more is sent.
  Turned on by USE_LCD_STATUS in ubitx.h.
**************************************************************************/
#ifdef USE_LCD_STATUS

#ifndef UBITX_DISPLAY_NEXTION
  #error USE_LCD_STATUS is a status display beside the Nextion protocol: UBITX_DISPLAY_NEXTION is needed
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

#ifndef EEPROMTYPE
  #define EEPROMTYPE EEPROM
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

//What is on the screen, so only what changed is redrawn
char lcdsPresent = 0;
unsigned long lcdsShownFreq;
char lcdsShownMode;
char lcdsShownVfo;
char lcdsShownTx;
#ifdef LCD_STATUS_2004
unsigned long lcdsShownOtherFreq;
char lcdsShownOtherMode;
char lcdsShownFlags;
char lcdsShownRit[10];
long lcdsShownStep;
char lcdsShownTxOff;
#endif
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

static void lcdsSpaces(uint8_t n)
{
  while (n--)
    lcdsSend(' ', LCDS_RS);
}

//e.g. "14.074.000" or " 7.074.000"
static void lcdsPrintFrequency(unsigned long f)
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
  lcdsPrint(buf);
}

//Modes as 0 LSB, 1 USB, 2 CWL, 3 CWU, 4 CW (cwMode 3), 5 none
static void lcdsPrintMode(uint8_t m)
{
  static const char names[] = "LSBUSBCWLCWUCW    ";
  char mode[4];
  m *= 3;
  mode[0] = names[m];
  mode[1] = names[m + 1];
  mode[2] = names[m + 2];
  mode[3] = 0;
  lcdsPrint(mode);
}

//The dial's mode, from cwMode and isUSB
static char lcdsActiveMode(void)
{
  if (cwMode == 0)
    return isUSB ? 1 : 0;
  return cwMode < 3 ? cwMode + 1 : 4;
}

#ifdef LCD_STATUS_2004
//A VFO's stored mode (vfoA_mode, vfoB_mode): 2 LSB, 3 USB, 4 CWL, 5 CWU
static char lcdsStoredMode(byte stored)
{
  return (stored >= 2 && stored <= 5) ? stored - 2 : 5;
}

//One VFO on a whole line: "A 14.074.000      USB", or with tx "B 14.150.800 TX  CWU"
static void lcdsDrawVfoLine(uint8_t row, char letter, unsigned long f, char mode, char tx)
{
  char l[2] = {letter, 0};
  lcdsAt(0, row);
  lcdsPrint(l);
  lcdsSpaces(1);
  lcdsPrintFrequency(f);
  lcdsPrint(tx ? " TX  " : "     ");
  lcdsSpaces(LCDS_COLS - 12 - 5 - 3);
  lcdsPrintMode(mode);
}

//Where a VFO transmits: in CW the carrier is the sidetone away from the dial,
//above it in CWU and below it in CWL (setFrequency; checked on the air
//2026-12-30: CWU, dial 14.005.000, sidetone 800, carrier at 14.005.800)
static unsigned long lcdsTxFrequency(unsigned long f, char mode)
{
  if (mode == 3)
    return f + sideTone;
  if (mode == 2)
    return f - sideTone;
  return f;
}

//Text built by hand, not sprintf, for the Nano's flash
static char *lcdsPut(char *p, const char *s)
{
  while (*s)
    *p++ = *s++;
  *p = 0;
  return p;
}

static char *lcdsPutNumber(char *p, unsigned long v)
{
  char digits[11];
  byte n = 0;
  do
  {
    digits[n++] = '0' + (v % 10);
    v /= 10;
  } while (v);
  while (n)
    *p++ = digits[--n];
  *p = 0;
  return p;
}

//The RIT offset, receive from where it transmits: "RIT +120", "RIT -1500",
//"RIT +12k" past 9999 Hz; "" with RIT off. buf: 10 characters at least.
static void lcdsRitText(char *buf)
{
  buf[0] = 0;
  if (!ritOn)
    return;
  long off = (long)frequency - (long)ritTxFrequency;
  char *p = lcdsPut(buf, off < 0 ? "RIT -" : "RIT +");
  unsigned long mag = off < 0 ? -off : off;
  if (mag > 999999)
    mag = 999999;                   //never wider than "RIT +999k"
  if (mag > 9999)
    lcdsPut(lcdsPutNumber(p, mag / 1000), "k");
  else
    lcdsPutNumber(p, mag);
}

//The knob's step: "STEP 10 Hz", "STEP 1 kHz", "STEP 2.5 kHz". buf: 13 at least.
static void lcdsStepText(char *buf, unsigned long hz)
{
  char *p = lcdsPut(buf, "STEP ");
  if (hz < 1000)
    lcdsPut(lcdsPutNumber(p, hz), " Hz");
  else
  {
    p = lcdsPutNumber(p, hz / 1000);
    if (hz % 1000)
    {
      *p++ = '.';
      *p++ = '0' + (hz % 1000) / 100;
    }
    lcdsPut(p, " kHz");
  }
}

//Would the radio refuse to transmit now? TX inhibit (isTxType bit 0), or the
//TX lock (tuneTXType 100 and over) with where it would transmit outside every
//band -- startTx's own test (txLockFrequency)
static char lcdsTxDisabled(void)
{
  if (isTxType & 0x01)
    return 1;
  return tuneTXType >= 100 && getIndexHambanBbyFreq(txLockFrequency()) == -1;
}

//Line 1: RX/TX on the left, then the RIT offset and SPLIT when on
static void lcdsDrawFlags(const char *rit, char split)
{
  lcdsAt(4, 0);
  lcdsPrint(rit);
  lcdsSpaces(9 - strlen(rit));
  lcdsAt(LCDS_COLS - 5, 0);
  lcdsPrint(split ? "SPLIT" : "     ");
}

//Line 4: the knob step, and TX OFF when the radio would refuse to transmit
static void lcdsDrawLine4(const char *step, char txOff)
{
  lcdsAt(0, 3);
  lcdsPrint(step);
  lcdsSpaces(LCDS_COLS - 6 - strlen(step));
  lcdsPrint(txOff ? "TX OFF" : "      ");
}
#endif

static void lcdsDrawTx(char tx)
{
#ifdef LCD_STATUS_2004
  lcdsAt(0, 0);
#else
  lcdsAt(LCDS_COLS - 2, 1);
#endif
  lcdsPrint(tx ? "TX" : "RX");
}

//The VFO being tuned: 20 x 4, a whole line (line 2); 16 x 2, the frequency
//and mode on line 1 and "VFO A" on line 2
static void lcdsDrawActive(void)
{
#ifdef LCD_STATUS_2004
  lcdsDrawVfoLine(1, vfoActive == VFO_B ? 'B' : 'A', frequency, lcdsActiveMode(), 0);
#else
  lcdsAt(0, 0);
  lcdsPrintFrequency(frequency);
  lcdsSpaces(LCDS_COLS - 10 - 3);
  lcdsPrintMode(lcdsActiveMode());
  lcdsAt(0, 1);
  lcdsPrint(vfoActive == VFO_B ? "VFO B" : "VFO A");
#endif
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
  LCDS_FAST();

  lcdsShownFreq = 0xFFFFFFFF;
  lcdsShownMode = -1;
  lcdsShownVfo = -1;
  lcdsShownTx = -1;
#ifdef LCD_STATUS_2004
  lcdsShownOtherFreq = 0xFFFFFFFF;
  lcdsShownOtherMode = -1;
  lcdsShownFlags = -1;
  lcdsShownRit[0] = '?';
  lcdsShownRit[1] = 0;
  lcdsShownStep = -1;
  lcdsShownTxOff = -1;
#endif
  lcdStatusUpdate();
}

//Called from loop(). Draws only what changed. While transmitting only RX/TX
//is redrawn, so the I2C traffic doesn't upset CW keying timing.
void lcdStatusUpdate(void)
{
  if (!lcdsPresent || millis() - lcdsLastPoll < LCDS_POLL_MS)
    return;
  lcdsLastPoll = millis();

  char mode = lcdsActiveMode();
  char active = (frequency != lcdsShownFreq || mode != lcdsShownMode || vfoActive != lcdsShownVfo);
#ifdef LCD_STATUS_2004
  //In split the other VFO is where the radio transmits: shown at its transmit
  //frequency (the CW offset included) and marked TX
  char otherMode = lcdsStoredMode((vfoActive == VFO_B) ? vfoA_mode : vfoB_mode);
  unsigned long otherFreq = (vfoActive == VFO_B) ? vfoA : vfoB;
  if (splitOn)
    otherFreq = lcdsTxFrequency(otherFreq, otherMode);
  char flags = (ritOn ? 1 : 0) | (splitOn ? 2 : 0);
  char other = (otherFreq != lcdsShownOtherFreq || otherMode != lcdsShownOtherMode
                || vfoActive != lcdsShownVfo || flags != lcdsShownFlags);
  char rit[10];
  lcdsRitText(rit);
  char flagsChanged = (flags != lcdsShownFlags || strcmp(rit, lcdsShownRit) != 0);
  long step = arTuneStep[((tuneStepIndex >= 1 && tuneStepIndex <= 5) ? tuneStepIndex : 1) - 1];
  char txOff = lcdsTxDisabled();
  char line4 = (step != lcdsShownStep || txOff != lcdsShownTxOff);
#else
  char other = 0, flagsChanged = 0, line4 = 0;
#endif
  if (inTx == lcdsShownTx && (inTx || !(active || other || flagsChanged || line4)))
    return;                         //nothing to redraw (and on the Pico, the bus left at its speed)

  LCDS_SLOW();
  if (inTx != lcdsShownTx)
  {
    lcdsShownTx = inTx;
    lcdsDrawTx(inTx);
  }
  if (!inTx)
  {
#ifdef LCD_STATUS_2004
    if (other)
    {
      lcdsShownOtherFreq = otherFreq;
      lcdsShownOtherMode = otherMode;
      lcdsDrawVfoLine(2, vfoActive == VFO_B ? 'A' : 'B', otherFreq, otherMode, splitOn);
    }
    if (flagsChanged)
    {
      lcdsShownFlags = flags;
      strcpy(lcdsShownRit, rit);
      lcdsDrawFlags(rit, splitOn);
    }
    if (line4)
    {
      char text[14];
      lcdsShownStep = step;
      lcdsShownTxOff = txOff;
      lcdsStepText(text, step);
      lcdsDrawLine4(text, txOff);
    }
#endif
    if (active)
    {
      lcdsShownFreq = frequency;
      lcdsShownMode = mode;
      lcdsShownVfo = vfoActive;
      lcdsDrawActive();
    }
  }
  LCDS_FAST();
}

#endif
