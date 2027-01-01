/**************************************************************************
  2.0: what the status displays (the 2.8" TFT, ubitx_tft_status.ino, and
  the character LCD, ubitx_lcd_status.ino) both show, worked out once:
  the dial's mode, a VFO's stored mode, and where a VFO transmits.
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

#endif
