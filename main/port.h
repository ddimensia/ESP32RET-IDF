#pragma once

#include "esp_err.h"

/* The host-facing port: one byte stream shared by GVRET (binary), slcan
 * (ASCII, bus 0 only) and a small text console, plus the task that forwards
 * received CAN frames in whichever format is active.
 *
 * Mode selection (same idea as the original ESP32RET):
 *   - 0xF1 starts a GVRET command; 0xE7 switches frame output to GVRET binary.
 *   - Text lines (CR or LF terminated) are console commands if they are
 *     h/H/?, contain '=', or are STATUS/FACTORYRESET/REBOOT; anything else is
 *     slcan. slcan O/L switches frame output to slcan until C.
 *   - Otherwise frames are only shown as text if CONSOLECAN=1. */
esp_err_t port_start(void);
