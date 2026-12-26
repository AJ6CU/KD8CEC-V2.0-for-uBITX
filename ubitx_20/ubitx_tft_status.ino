/**************************************************************************
  2.0: a write-only status display on the uBITX V6's
  2.8" SPI TFT (ILI9341), as on the Pico Raduino Rev 10's J1 connector.

  It shows a hello line, the dial frequency, the mode, the VFO and RX/TX.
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

Adafruit_ILI9341 tftStatus = Adafruit_ILI9341(&SPI, TFTS_DC, TFTS_CS, -1);

unsigned long tftsShownFreq = 0xFFFFFFFF;
char tftsShownMode = -1;
char tftsShownVfo = -1;
char tftsShownTx = -1;
unsigned long tftsLastPoll = 0;

static const char *tftsModeName(void)
{
  if (cwMode == 0)
    return isUSB ? "USB" : "LSB";
  if (cwMode == 1)
    return "CWL";
  if (cwMode == 2)
    return "CWU";
  return "CW ";
}

//Mode as one number, so a change of either cwMode or isUSB is noticed
static char tftsModeCode(void)
{
  return (cwMode * 2) + (isUSB ? 1 : 0);
}

static void tftsDrawFrequency(unsigned long f)
{
  char buf[16];
  //e.g. 14.074.000 or  7.074.000
  sprintf(buf, "%2lu.%03lu.%03lu", f / 1000000UL, (f / 1000UL) % 1000UL, f % 1000UL);
  tftStatus.setTextSize(5);
  tftStatus.setTextColor(ILI9341_YELLOW, ILI9341_BLACK);
  tftStatus.setCursor(10, 80);
  tftStatus.print(buf);
}

static void tftsDrawModeAndVfo(void)
{
  tftStatus.setTextSize(3);
  tftStatus.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
  tftStatus.setCursor(10, 150);
  tftStatus.print(tftsModeName());
  tftStatus.print("   VFO ");
  tftStatus.print(vfoActive == VFO_B ? "B" : "A");
}

static void tftsDrawTx(char tx)
{
  tftStatus.fillRect(230, 190, 80, 40, tx ? ILI9341_RED : ILI9341_DARKGREEN);
  tftStatus.setTextSize(3);
  tftStatus.setTextColor(ILI9341_WHITE);
  tftStatus.setCursor(252, 199);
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

  tftStatus.setTextSize(2);
  tftStatus.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tftStatus.setCursor(10, 10);
  tftStatus.print("Hello from KD8CEC 2.0");
  tftStatus.setCursor(10, 35);
  tftStatus.print("TFT status test (Pico)");

  tftsShownFreq = 0xFFFFFFFF;
  tftsShownMode = -1;
  tftsShownVfo = -1;
  tftsShownTx = -1;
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

  if (frequency != tftsShownFreq)
  {
    tftsShownFreq = frequency;
    tftsDrawFrequency(frequency);
  }
  if (tftsModeCode() != tftsShownMode || vfoActive != tftsShownVfo)
  {
    tftsShownMode = tftsModeCode();
    tftsShownVfo = vfoActive;
    tftsDrawModeAndVfo();
  }
}

#endif
