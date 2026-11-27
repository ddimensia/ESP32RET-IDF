# ESP32RET for the ESP32-CAN-X2 (ESP-IDF)

A rewrite of [ESP32RET](https://github.com/collin80/ESP32RET) for the
[Autosport Labs ESP32-CAN-X2](https://wiki.autosportlabs.com/ESP32-CAN-X2), using
plain ESP-IDF v5.5 (no Arduino, no PlatformIO).

- **Both CAN channels**: on-chip TWAI (`CAN0`) and MCP2515 (`CAN1`), both driven through the
  `esp_twai` node API. The MCP2515 uses [`espressif/esp_twai_mcp2515`](https://components.espressif.com/components/espressif/esp_twai_mcp2515).
- **GVRET** (SavvyCAN's native protocol) on both buses.
- **slcan / LAWICEL** on `CAN0` only (works with Linux `slcand`, python-can, SavvyCAN's LAWICEL mode).
- Small text console for configuration, saved to NVS.
- Everything runs over the ESP32-S3's built-in **USB-Serial-JTAG** port.

## Build and flash

Needs [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/index.html) v5.5
on any OS it supports. Developed against v5.5.6. `dependencies.lock` records the IDF version, so another
5.5.x builds fine but updates that file.

```sh
. $IDF_PATH/export.sh            # or get_idf, or open an ESP-IDF shell
idf.py build
idf.py -p /dev/ttyACM0 flash     # macOS: /dev/cu.usbmodem*, Windows: COMx
```

The target (`esp32s3`) and flash size come from `sdkconfig.defaults`.

- **Windows:** `build.ps1` loads an EIM-installed v5.5.6 environment and passes its arguments to `idf.py`,
  e.g. `.\build.ps1 -p COM5 flash`. If your IDF is installed somewhere else, change the profile path at the
  top of the script.
- **Linux:** to open the port, your user needs to be in the `dialout` group (`sudo usermod -aG dialout $USER`,
  then log in again). If ModemManager is installed it may probe the port when the board is plugged in.
  Tell it to ignore the board with a udev rule:
  `ATTRS{idVendor}=="303a", ATTRS{idProduct}=="1001", ENV{ID_MM_DEVICE_IGNORE}="1"`.

> **Logs go to UART0** (GPIO43 TX / GPIO44 RX, 115200), **not USB**. The USB port carries the
> GVRET/slcan byte stream, so `idf.py monitor` on the USB port shows protocol traffic, not logs.

### Host tests

The protocol code (`components/can_proto`) doesn't depend on ESP-IDF, so its tests build with an ordinary C compiler:

```sh
sh test/host/run.sh       # Linux/macOS: cc (or CC=clang), with AddressSanitizer + UBSan
.\test\host\run.ps1       # Windows: MSVC from VS Build Tools
```

## Using it

| Client | Settings |
|---|---|
| SavvyCAN | Connection → *GVRET serial*, select the USB port. Both buses appear. |
| Linux SocketCAN | `sudo slcand -o -s6 -t hw /dev/ttyACM0 can0 && sudo ip link set can0 up` (`-s6` = 500k) |
| python-can | `can.Bus(interface="slcan", channel="/dev/ttyACM0", bitrate=500000)` (Windows: `"COM5"`) |

Console (any serial terminal, line ending CR or LF): `h` for help, `STATUS` for bus state and
counters, `KEY=value` to change settings, e.g. `CANSPEED1=250000`, `CANLISTENONLY0=1`,
`CANSEND0=0x7DF,8,2,1,0xC,0,0,0,0,0`, `CONSOLECAN=1` to print frames as text.

## Layout

```
components/can_proto/  GVRET + slcan parsers/encoders. Pure C, no ESP-IDF deps.
components/canbus/     The two TWAI nodes, RX queue, TX slot pools, bus-off recovery.
                       board.h holds the X2 pin map.
main/                  settings (NVS), link (USB-Serial-JTAG), port (protocol dispatch,
                       console, frame router), app_main.
test/host/             Host-side protocol tests (run.sh: gcc/clang, run.ps1: MSVC)
```

Threads: `can_ctl` (core 1) owns every `twai_node_*` call and the GPIO ISR. `port_rx` and
`router` (core 0) handle the host side. RX frames flow ISR → queue → router → USB, and frames
that arrive together are batched into one write.

## Differences from the original ESP32RET

- Only the ESP32-CAN-X2 is supported. No WiFi, Bluetooth/ELM327, OTA, LEDs or digital/analog I/O yet.
- slcan is plain single-bus LAWICEL on CAN0. The original's "LAWICEL V2" multi-bus extensions (`x`, `B`,
  bus-name arguments) are dropped. `C` restores the bus to its configuration from before `O`/`L`.
- Fixed original bugs: GVRET time-sync swallowed the next byte (SavvyCAN's handshake keepalive);
  slcan `T` sent standard frames; `S` fell through into `s`.
- Factory reset is the `FACTORYRESET` line (the original's single `R` collides with slcan's extended RTR).
- `CONSOLECAN` (text frame dump when no protocol is active) defaults to off, so stray text doesn't confuse slcan clients.
- GVRET `SETUP_CANBUS` changes are applied but not persisted (same as the original). Console changes are persisted.
- GVRET reports build number 700.

## Known issues / things to verify on hardware

- **MCP2515 component race (worked around).** `esp_twai_mcp2515` v0.1.0 does SPI transactions inside its
  GPIO ISR as well as from task context. If the two overlap, its ISR returns without clearing the interrupt,
  and with its edge trigger CAN1 would stop receiving. `canbus.c` prevents this: all node calls run on the
  ISR's core with INT masked, and INT is switched to level-triggered. Worth reporting upstream.
- **MCP2515 throughput.** Only 2 RX buffers, about 4 SPI transactions per frame inside the ISR, and TX uses
  only TXB0. Check `STATUS` → `rx dropped` on CAN1 at high bus load.
- **USB-Serial-JTAG and DTR/RTS.** Toggling DTR/RTS can reset the chip. SavvyCAN clears both on open.
  Check that `slcand`/python-can don't reset the board when they open the port.
- Frames can be lost while NVS is written (console `KEY=value`), because flash writes pause non-IRAM ISRs.

## License

MIT. See [LICENSE](LICENSE).
