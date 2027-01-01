/**************************************************************************
  2.0: a write-only status display on the uBITX V6's
  2.8" SPI TFT (ILI9341), as on the Pico Raduino Rev 10's J1 connector.

  The same as the 20 x 4 character LCD (ubitx_lcd_status.ino), larger:

      [RX]          RIT +120            SPLIT
      A  14.074.000                     USB     the VFO being tuned
      B  14.150.000                     USB     the other one
      STEP 10 Hz                     [TX OFF]
  in split:
      B  14.150.800            TX       CWU     where it transmits

  RX/TX is a green or red box; the RIT offset (receive from transmit) and
  SPLIT show only when on. In split the other VFO is shown at its transmit
  frequency (the CW offset included) and marked TX, as uBITX CEC Desktop
  shows it. The bottom line has the knob step, and a red TX OFF when the
  radio would refuse to transmit: TX inhibit, or the TX lock with where it
  would transmit outside every band.

  Nothing is read from the display and the touch chip is not used, so the
  Nextion (or uBITX CEC Desktop) stays the radio's real user interface.

  Pins (Rev 10, J1): SPI0 -- SCK GP18, MOSI GP19, MISO GP16; CS GP17,
  D/C GP8, touch CS GP9 (held high), reset tied to 3.3 V.

  Needs the Adafruit ILI9341 and Adafruit GFX libraries.
  Turned on by USE_TFT_STATUS in ubitx.h.
**************************************************************************/
#ifdef USE_TFT_STATUS

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

//The pins are set in ubitx.h (Pico section), where the Settings Editor's build info reads them too
#define TFTS_DC        TFT_STATUS_DC
#define TFTS_CS        TFT_STATUS_CS
#define TFTS_TOUCH_CS  TFT_STATUS_TOUCH_CS
#define TFTS_SCK       TFT_STATUS_SCK
#define TFTS_MOSI      TFT_STATUS_MOSI
#define TFTS_MISO      TFT_STATUS_MISO
#define TFTS_SPI_HZ    16000000UL   //slower than the panel allows, kinder to the receiver
#define TFTS_POLL_MS   100

//The layout, landscape 320 x 240. Text size n is 6n x 8n pixels a character,
//so the tuned frequency (size 4, 10 characters) is 240 wide: letter, frequency
//and mode (size 2) just fit across.
#define TFTS_BAR_Y      6           //RX/TX, RIT, SPLIT
#define TFTS_ACTIVE_Y   64          //the VFO being tuned: frequency at size 4
#define TFTS_OTHER_Y    134         //the other VFO: frequency at size 3
#define TFTS_LETTER_X   4
#define TFTS_FREQ_X     30
#define TFTS_TXMARK_X   228
#define TFTS_MODE_X     282
#define TFTS_RIT_X      84          //"RIT +9999", 9 characters at size 2
#define TFTS_SPLIT_X    248
#define TFTS_BOTTOM_Y   196         //the knob step and TX OFF
#define TFTS_TXOFF_X    226

Adafruit_ILI9341 tftStatus = Adafruit_ILI9341(&SPI, TFTS_DC, TFTS_CS, -1);

//What is on the screen, so only what changed is redrawn
unsigned long tftsShownFreq = 0xFFFFFFFF;
char tftsShownMode = -1;
char tftsShownVfo = -1;
char tftsShownTx = -1;
unsigned long tftsShownOtherFreq = 0xFFFFFFFF;
char tftsShownOtherMode = -1;
char tftsShownFlags = -1;
char tftsShownRit[10] = "?";
long tftsShownStep = -1;
char tftsShownTxOff = -1;
unsigned long tftsLastPoll = 0;

//e.g. "14.074.000" or " 7.074.000"
static void tftsFormatFrequency(char *buf, unsigned long f)
{
  sprintf(buf, "%2lu.%03lu.%03lu", f / 1000000UL, (f / 1000UL) % 1000UL, f % 1000UL);
}

//One VFO on a line: its letter, the frequency (size 4 for the one being tuned,
//3 for the other), "TX" when it is where the radio transmits, and the mode
static void tftsDrawVfo(int y, char letter, unsigned long f, char mode, char tx, char tuned)
{
  char buf[16];
  int high = tuned ? 32 : 24;                 //the frequency's height

  tftStatus.setTextSize(3);
  tftStatus.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tftStatus.setCursor(TFTS_LETTER_X, y + (high - 24) / 2);
  tftStatus.print(letter);

  tftsFormatFrequency(buf, f);
  tftStatus.setTextSize(tuned ? 4 : 3);
  tftStatus.setTextColor(tuned ? ILI9341_YELLOW : ILI9341_LIGHTGREY, ILI9341_BLACK);
  tftStatus.setCursor(TFTS_FREQ_X, y);
  tftStatus.print(buf);

  tftStatus.setTextSize(2);
  if (!tuned)
  {
    tftStatus.setTextColor(ILI9341_RED, ILI9341_BLACK);
    tftStatus.setCursor(TFTS_TXMARK_X, y + (high - 16) / 2);
    tftStatus.print(tx ? "TX" : "  ");
  }
  tftStatus.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tftStatus.setCursor(TFTS_MODE_X, y + (high - 16) / 2);
  tftStatus.print(statusModeName(mode));
}

//The RIT offset and SPLIT, in the top bar, shown only when on
static void tftsDrawFlags(const char *rit, char split)
{
  char buf[10];
  byte n = strlen(rit);
  strcpy(buf, rit);                           //padded, so a shorter one clears the last
  while (n < 9)
    buf[n++] = ' ';
  buf[9] = 0;
  tftStatus.setTextSize(2);
  tftStatus.setTextColor(ILI9341_ORANGE, ILI9341_BLACK);
  tftStatus.setCursor(TFTS_RIT_X, TFTS_BAR_Y + 8);
  tftStatus.print(buf);
  tftStatus.setCursor(TFTS_SPLIT_X, TFTS_BAR_Y + 8);
  tftStatus.print(split ? "SPLIT" : "     ");
}

//The bottom line: the knob step, and TX OFF in a red box when the radio
//would refuse to transmit
static void tftsDrawBottom(const char *step, char txOff)
{
  char buf[14];
  byte n = strlen(step);
  strcpy(buf, step);
  while (n < 12)
    buf[n++] = ' ';
  buf[12] = 0;
  tftStatus.setTextSize(2);
  tftStatus.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
  tftStatus.setCursor(TFTS_LETTER_X, TFTS_BOTTOM_Y + 8);
  tftStatus.print(buf);
  tftStatus.fillRect(TFTS_TXOFF_X, TFTS_BOTTOM_Y, 90, 32, txOff ? ILI9341_RED : ILI9341_BLACK);
  if (txOff)
  {
    tftStatus.setTextColor(ILI9341_WHITE);
    tftStatus.setCursor(TFTS_TXOFF_X + 9, TFTS_BOTTOM_Y + 8);
    tftStatus.print("TX OFF");
  }
}

//RX/TX, a box at the left of the top bar
static void tftsDrawTx(char tx)
{
  tftStatus.fillRect(TFTS_LETTER_X, TFTS_BAR_Y, 64, 32, tx ? ILI9341_RED : ILI9341_DARKGREEN);
  tftStatus.setTextSize(3);
  tftStatus.setTextColor(ILI9341_WHITE);
  tftStatus.setCursor(TFTS_LETTER_X + 14, TFTS_BAR_Y + 5);
  tftStatus.print(tx ? "TX" : "RX");
}

void tftStatusBegin(void)
{
  pinMode(TFTS_TOUCH_CS, OUTPUT);     //keep the touch chip off the shared bus
  digitalWrite(TFTS_TOUCH_CS, HIGH);

  SPI.setRX(TFTS_MISO);
  SPI.setSCK(TFTS_SCK);
  SPI.setTX(TFTS_MOSI);

  tftStatus.begin(TFTS_SPI_HZ);
  tftStatus.setRotation(1);           //landscape, 320 x 240
  tftStatus.fillScreen(ILI9341_BLACK);
  //a rule under the top bar
  tftStatus.drawFastHLine(0, TFTS_BAR_Y + 40, 320, ILI9341_DARKGREY);
  tftStatus.drawFastHLine(0, TFTS_BOTTOM_Y - 10, 320, ILI9341_DARKGREY);

  tftsShownFreq = 0xFFFFFFFF;
  tftsShownMode = -1;
  tftsShownVfo = -1;
  tftsShownTx = -1;
  tftsShownOtherFreq = 0xFFFFFFFF;
  tftsShownOtherMode = -1;
  tftsShownFlags = -1;
  strcpy(tftsShownRit, "?");
  tftsShownStep = -1;
  tftsShownTxOff = -1;
  tftStatusUpdate();
}

//Called from loop(). Draws only what changed. While transmitting only the
//RX/TX box is redrawn, so SPI traffic doesn't upset CW keying timing.
void tftStatusUpdate(void)
{
  if (millis() - tftsLastPoll < TFTS_POLL_MS)
    return;
  tftsLastPoll = millis();

  if (inTx != tftsShownTx)
  {
    tftsShownTx = inTx;
    tftsDrawTx(inTx);
  }
  if (inTx)
    return;

  char mode = statusActiveMode();
  //In split the other VFO is where the radio transmits: shown at its transmit
  //frequency (the CW offset included) and marked TX
  char otherMode = statusStoredMode((vfoActive == VFO_B) ? vfoA_mode : vfoB_mode);
  unsigned long otherFreq = (vfoActive == VFO_B) ? vfoA : vfoB;
  if (splitOn)
    otherFreq = statusTxFrequency(otherFreq, otherMode);
  char flags = (ritOn ? 1 : 0) | (splitOn ? 2 : 0);

  if (otherFreq != tftsShownOtherFreq || otherMode != tftsShownOtherMode
      || vfoActive != tftsShownVfo || flags != tftsShownFlags)
  {
    tftsShownOtherFreq = otherFreq;
    tftsShownOtherMode = otherMode;
    tftsDrawVfo(TFTS_OTHER_Y, vfoActive == VFO_B ? 'A' : 'B', otherFreq, otherMode, splitOn, 0);
  }
  char rit[10];
  statusRitText(rit);
  if (flags != tftsShownFlags || strcmp(rit, tftsShownRit) != 0)
  {
    tftsShownFlags = flags;
    strcpy(tftsShownRit, rit);
    tftsDrawFlags(rit, splitOn);
  }
  long step = arTuneStep[((tuneStepIndex >= 1 && tuneStepIndex <= 5) ? tuneStepIndex : 1) - 1];
  char txOff = statusTxDisabled();
  if (step != tftsShownStep || txOff != tftsShownTxOff)
  {
    char text[14];
    tftsShownStep = step;
    tftsShownTxOff = txOff;
    statusStepText(text);
    tftsDrawBottom(text, txOff);
  }
  if (frequency != tftsShownFreq || mode != tftsShownMode || vfoActive != tftsShownVfo)
  {
    tftsShownFreq = frequency;
    tftsShownMode = mode;
    tftsShownVfo = vfoActive;
    tftsDrawVfo(TFTS_ACTIVE_Y, vfoActive == VFO_B ? 'B' : 'A', frequency, mode, 0, 1);
  }
}

#endif
