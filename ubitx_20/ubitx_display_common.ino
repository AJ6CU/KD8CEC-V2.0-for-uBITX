/**************************************************************************
  2.0: what the status displays (the 2.8" TFT, ubitx_tft_status.ino, and
  the character LCD, ubitx_lcd_status.ino) both show, worked out once:
  the dial's mode, a VFO's stored mode, where a VFO transmits, the RIT
  offset, the knob step, and whether the radio would refuse to transmit.
  Named so it comes before both in the build.
**************************************************************************/
#if defined(USE_LCD_STATUS) || defined(USE_TFT_STATUS)

//Modes as 0 LSB, 1 USB, 2 CWL, 3 CWU, 4 CW (cwMode 3), 5 none
const char *statusModeName(char m)
{
  static const char *const names[] = {"LSB", "USB", "CWL", "CWU", "CW ", "   "};
  return names[(m >= 0 && m <= 5) ? m : 5];
}

//The dial's mode, from cwMode and isUSB
char statusActiveMode(void)
{
  if (cwMode == 0)
    return isUSB ? 1 : 0;
  return cwMode < 3 ? cwMode + 1 : 4;
}

//A VFO's stored mode (vfoA_mode, vfoB_mode): 2 LSB, 3 USB, 4 CWL, 5 CWU
char statusStoredMode(byte stored)
{
  return (stored >= 2 && stored <= 5) ? stored - 2 : 5;
}

//Where a VFO transmits: in CW the carrier is the sidetone away from the dial,
//above it in CWU and below it in CWL (setFrequency; checked on the air
//2026-12-30: CWU, dial 14.005.000, sidetone 800, carrier at 14.005.800)
unsigned long statusTxFrequency(unsigned long f, char mode)
{
  if (mode == 3)
    return f + sideTone;
  if (mode == 2)
    return f - sideTone;
  return f;
}

//Text built by hand, not sprintf: on the Nano R4 sprintf with longs pulled in
//about 10 kB of printf, and 1.21's Nano has no room for it at all
static char *statusPut(char *p, const char *s)
{
  while (*s)
    *p++ = *s++;
  *p = 0;
  return p;
}

static char *statusPutNumber(char *p, unsigned long v)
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
void statusRitText(char *buf)
{
  buf[0] = 0;
  if (!ritOn)
    return;
  long off = (long)frequency - (long)ritTxFrequency;
  char *p = statusPut(buf, off < 0 ? "RIT -" : "RIT +");
  unsigned long mag = off < 0 ? -off : off;
  if (mag > 999999)
    mag = 999999;                   //never wider than "RIT +999k"
  if (mag > 9999)
    statusPut(statusPutNumber(p, mag / 1000), "k");
  else
    statusPutNumber(p, mag);
}

//The knob's step: "STEP 10 Hz", "STEP 1 kHz", "STEP 2.5 kHz". buf: 13 at least.
void statusStepText(char *buf)
{
  byte i = (tuneStepIndex >= 1 && tuneStepIndex <= 5) ? tuneStepIndex : 1;
  unsigned long hz = arTuneStep[i - 1];
  char *p = statusPut(buf, "STEP ");
  if (hz < 1000)
    statusPut(statusPutNumber(p, hz), " Hz");
  else
  {
    p = statusPutNumber(p, hz / 1000);
    if (hz % 1000)
    {
      *p++ = '.';
      *p++ = '0' + (hz % 1000) / 100;
    }
    statusPut(p, " kHz");
  }
}

//Would the radio refuse to transmit now? With transmit stopped (TX inhibit,
//isTxType bit 0), or with the TX lock on (tuneTXType 100 and over) and where it
//would transmit outside every band -- startTx's own test (txLockFrequency).
char statusTxDisabled(void)
{
  if (isTxType & 0x01)
    return 1;
  return tuneTXType >= 100 && getIndexHambanBbyFreq(txLockFrequency()) == -1;
}

#endif
