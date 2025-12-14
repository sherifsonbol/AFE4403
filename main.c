/*
 * main.c
 * Clean, linker-safe firmware for AFE4403 + MSP430F5529 USB CDC
 * CHF-focused: RED-AMB + IR-AMB streaming with frame counter
 *
 * FIXES (critical):
 *  1) Read CDC RX only in main loop (single source of truth)
 *  2) handleUSBCommand() never calls cdcReceiveDataInBuffer() (prevents FIFO double-drain)
 *  3) Support raw binary commands from Python:
 *       0x01 = START_READ_ADC_REG_CMD
 *       0x06 = STOP_READ_ADC_REG_CMD
 *  4) Optional legacy ASCII parser with CR/LF (kept but isolated)
 */

#include "types.h"
#include "usb.h"                 // must be before UsbCdc.h
#include "UsbCdc.h"
#include "usbConstructs.h"
#include "main.h"

#include <string.h>
#include <intrinsics.h>

#include "device.h"
#include "descriptors.h"
#include "HAL_UCS.h"
#include "HAL_PMM.h"

#include "AFE4403/AFE4403.h"
#include "AFE4403/CalibrationRoutine.h"

/* ============================================================
 * Prototypes
 * ============================================================ */
VOID Init_Ports(VOID);
VOID Init_Clock(VOID);
VOID Init_TimerA1(VOID);

static void resetCapture(void);
static void readAFEData(void);
static void sendUSBPacket(void);
static void handleUSBCommand(void);

BYTE retInString(char *str);
unsigned char ascii2uint8(unsigned char v);

/* ============================================================
 * Globals
 * ============================================================ */
#define MAX_STR_LENGTH 64

// CDC RX buffer + length (filled only in main loop)
BYTE cdcRxBuf[64];
volatile WORD g_cdcRxLen = 0;

volatile BYTE bCDCDataReceived_event = FALSE;
volatile BYTE readDataFlag = 0;
volatile BYTE sendDataFlag = 0;

static ULONG gBytesSent = 0;

static char wholeString[MAX_STR_LENGTH] = {0};
static BYTE txString[MAX_STR_LENGTH]    = {0};

// AFE registers
static unsigned long adcBuf[6];

// Frame counter for drop detection (we transmit 16 LSBs)
static volatile unsigned long frameCounter = 0;

enum CAP_MODE { FINITE, CONTINUOUS };
static enum CAP_MODE captureMode = FINITE;

static unsigned long totalCount  = 1;
static unsigned long sampleCount = 0;
static BYTE captureActive = 0;

/* ============================================================
 * Helper Functions
 * ============================================================ */
static void resetCapture(void)
{
    Disable_AFE44xx_DRDY_Interrupt();

    captureActive = 0;
    captureMode   = FINITE;
    sampleCount   = 0;
    totalCount    = 1;

    readDataFlag  = 0;
    sendDataFlag  = 0;
}

static void readAFEData(void)
{
    // Raw reads (kept for completeness / future debug)
    adcBuf[0] = AFE44xx_Reg_Read(42); // RED
    adcBuf[1] = AFE44xx_Reg_Read(43); // AMB
    adcBuf[2] = AFE44xx_Reg_Read(44); // IR
    adcBuf[3] = AFE44xx_Reg_Read(45); // AMB
    adcBuf[4] = AFE44xx_Reg_Read(46); // RED-AMB
    adcBuf[5] = AFE44xx_Reg_Read(47); // IR-AMB

    frameCounter++;

    if (captureMode == FINITE)
    {
        sampleCount++;
        if (sampleCount >= totalCount)
            resetCapture();
    }

    sendDataFlag = 1;
}

static void sendUSBPacket(void)
{
    /*
     * CHF-focused payload:
     *  [0]  START_READ_ADC_REG_CMD
     *  [1]  SOT
     *  [2..4]  RED-AMB (24-bit LSB first)
     *  [5..7]  IR-AMB  (24-bit LSB first)
     *  [8..9]  frameCounter (16-bit LSB first)
     *  [10] EOT
     *  [11] CR
     */
    unsigned long red = adcBuf[4];
    unsigned long ir  = adcBuf[5];

    txString[0] = START_READ_ADC_REG_CMD;
    txString[1] = SOT;

    // RED-AMB
    txString[2] = (BYTE)( red        & 0xFF);
    txString[3] = (BYTE)((red >> 8)  & 0xFF);
    txString[4] = (BYTE)((red >> 16) & 0xFF);

    // IR-AMB
    txString[5] = (BYTE)( ir        & 0xFF);
    txString[6] = (BYTE)((ir >> 8)  & 0xFF);
    txString[7] = (BYTE)((ir >> 16) & 0xFF);

    // frameCounter (16-bit LSB first)
    txString[8] = (BYTE)( frameCounter        & 0xFF);
    txString[9] = (BYTE)((frameCounter >> 8)  & 0xFF);

    txString[10] = EOT;
    txString[11] = CR;

    cdcSendDataInBackground(
        (BYTE*)txString,
        12,
        CDC0_INTFNUM,
        &gBytesSent
    );
}

/* ============================================================
 * USB Command Parser (binary + optional ASCII)
 *
 * IMPORTANT: This function MUST NOT call cdcReceiveDataInBuffer().
 * The main loop is the only place that reads CDC RX.
 * ============================================================ */
static void handleUSBCommand(void)
{
    // ---------------------------
    // 1) Binary command path
    // ---------------------------
    if (g_cdcRxLen >= 1)
    {
        BYTE cmd = (BYTE)cdcRxBuf[0];

        if (cmd == START_READ_ADC_REG_CMD)
        {
            // Start streaming immediately (continuous)
            captureActive = 1;
            captureMode   = CONTINUOUS;
            sampleCount   = 0;
            totalCount    = 0;          // semantic: 0 => continuous
            frameCounter  = 0;

            Enable_AFE44xx_DRDY_Interrupt();
            return;
        }

        if (cmd == STOP_READ_ADC_REG_CMD)
        {
            resetCapture();
            return;
        }
    }

    // ---------------------------
    // 2) Optional legacy ASCII path
    //    Supports old GUI behavior where a full line ends with CR/LF.
    //    If you don't need ASCII anymore, you can delete this block.
    // ---------------------------
    if (g_cdcRxLen > 0)
    {
        // Append received bytes to wholeString as characters (bounded).
        // This preserves your old retInString() gating.
        unsigned int curLen = (unsigned int)strlen(wholeString);
        unsigned int i;

        for (i = 0; i < g_cdcRxLen && curLen < (MAX_STR_LENGTH - 1); i++)
        {
            char ch = (char)cdcRxBuf[i];
            wholeString[curLen++] = ch;
            wholeString[curLen] = 0;
        }

        // Wait until CR/LF arrives
        if (!retInString(wholeString))
            return;

        // Legacy ASCII START format expected by original code:
        // wholeString[0] == START_READ_ADC_REG_CMD (binary), plus ASCII hex count in [2..9]
        // NOTE: This is kept to match your existing parsing idea, but most users will
        // just use binary START/STOP from Python.
        if (wholeString[0] == START_READ_ADC_REG_CMD && !captureActive)
        {
            captureActive = 1;

            // Convert ASCII hex to binary bytes
            // Guard for short strings
            if (strlen(wholeString) >= 10)
            {
                wholeString[2] = (ascii2uint8(wholeString[2]) << 4) | ascii2uint8(wholeString[3]);
                wholeString[3] = (ascii2uint8(wholeString[4]) << 4) | ascii2uint8(wholeString[5]);
                wholeString[4] = (ascii2uint8(wholeString[6]) << 4) | ascii2uint8(wholeString[7]);
                wholeString[5] = (ascii2uint8(wholeString[8]) << 4) | ascii2uint8(wholeString[9]);

                totalCount =
                    ((unsigned long)(BYTE)wholeString[2] << 24) |
                    ((unsigned long)(BYTE)wholeString[3] << 16) |
                    ((unsigned long)(BYTE)wholeString[4] << 8)  |
                    ((unsigned long)(BYTE)wholeString[5]);

                captureMode = (totalCount == 0) ? CONTINUOUS : FINITE;
            }
            else
            {
                // If malformed, default to continuous
                totalCount  = 0;
                captureMode = CONTINUOUS;
            }

            sampleCount  = 0;
            frameCounter = 0;

            Enable_AFE44xx_DRDY_Interrupt();
        }

        if (wholeString[0] == STOP_READ_ADC_REG_CMD)
        {
            resetCapture();
        }

        // Clear command buffer after processing
        memset(wholeString, 0, MAX_STR_LENGTH);
    }
}

/* ============================================================
 * main()
 * ============================================================ */
VOID main(VOID)
{
    WDTCTL = WDTPW | WDTHOLD;

    Init_Ports();
    SetVCore(3);
    Init_Clock();

    AFE44xx_PowerOn_Init();
    USB_init();
    Init_TimerA1();

    USB_setEnabledEvents(
        kUSB_VbusOnEvent |
        kUSB_VbusOffEvent |
        kUSB_receiveCompletedEvent |
        kUSB_dataReceivedEvent
    );

    if (USB_connectionInfo() & kUSB_vbusPresent)
        USB_handleVbusOnEvent();

    __enable_interrupt();

    // Prime CDC RX once after enumeration
    static BYTE cdcPrimed = 0;

    while (1)
    {
        if (readDataFlag)
        {
            readDataFlag = 0;
            readAFEData();
        }

        if (sendDataFlag && USB_connectionState() == ST_ENUM_ACTIVE)
        {
            sendDataFlag = 0;
            sendUSBPacket();
        }

        // CDC RX handling (READ USB ONLY HERE)
        if (USB_connectionState() == ST_ENUM_ACTIVE)
        {
            if (!cdcPrimed)
            {
                cdcPrimed = 1;
                cdcReceiveDataInBuffer(cdcRxBuf, sizeof(cdcRxBuf), CDC0_INTFNUM);
            }

            if (bCDCDataReceived_event)
            {
                bCDCDataReceived_event = FALSE;

                WORD rxLen = cdcReceiveDataInBuffer(
                                cdcRxBuf,
                                sizeof(cdcRxBuf),
                                CDC0_INTFNUM
                             );

                g_cdcRxLen = rxLen;

                if (rxLen > 0)
                {
                    handleUSBCommand();
                }

                // Re-arm CDC RX every time
                cdcReceiveDataInBuffer(cdcRxBuf, sizeof(cdcRxBuf), CDC0_INTFNUM);
            }
        }
        else
        {
            // When disconnected / not enumerated, reset priming state
            cdcPrimed = 0;
        }
    }
}

/* ============================================================
 * Hardware Init
 * ============================================================ */
VOID Init_Clock(VOID)
{
    UCSCTL3 = SELREF__REFOCLK;
    UCSCTL4 = (UCSCTL4 & ~(SELA_7)) | SELA__REFOCLK;

    // 8MHz target (as in your current file)
    Init_FLL_Settle(8000, 244);
    XT1_Start(XT1DRIVE_0);
}

VOID Init_Ports(VOID)
{
    P1DIR = P2DIR = P3DIR = P4DIR = 0xFF;
    P5DIR = P6DIR = P7DIR = P8DIR = 0xFF;

    P1OUT = P2OUT = P3OUT = P4OUT = 0;
    P5OUT = P6OUT = P7OUT = P8OUT = 0;
}

VOID Init_TimerA1(VOID)
{
    // If you later want timed sampling rather than DRDY-triggered,
    // implement TimerA1 here. For now, DRDY ISR drives readDataFlag.
}

/* ============================================================
 * ISRs
 * ============================================================ */
#pragma vector=PORT2_VECTOR
__interrupt void Port2_ISR(void)
{
    if (P2IFG & BIT3)
    {
        P2IFG &= ~BIT3;

        // Optional DRDY sanity indicator
        // P5OUT ^= BIT0;

        readDataFlag = 1;
    }
}

/* ============================================================
 * Utils
 * ============================================================ */
BYTE retInString(char *s)
{
    BYTE i;
    for (i = 0; i < MAX_STR_LENGTH; i++)
    {
        if (s[i] == '\r' || s[i] == '\n')
        {
            s[i] = 0;
            return TRUE;
        }
        if (s[i] == 0)
            break;
    }
    return FALSE;
}

unsigned char ascii2uint8(unsigned char v)
{
    if (v >= '0' && v <= '9') return (unsigned char)(v - '0');
    if (v >= 'A' && v <= 'F') return (unsigned char)(v - 'A' + 10);
    if (v >= 'a' && v <= 'f') return (unsigned char)(v - 'a' + 10);
    return 0;
}
