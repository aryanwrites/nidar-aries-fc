#!/usr/bin/env python3
"""Native macOS uploader for C-DAC VEGA ARIES v3 (Flash & RAM XMODEM-CRC modes).

Matches the exact protocol of C-DAC's xmodemflasher (115200 8N1):
  - Flash mode (BOOT_SEL / J12 shorted): waits for '<', replies '>', then XMODEM-CRC
    with 128-byte SOH packets starting at block 1, padded with 0xFF, CRC-16 (poly 0x1021).
  - RAM mode (BOOT_SEL / J12 open): waits directly for 'C', then XMODEM-CRC, then sends CR.
"""

import os
import select
import sys
import termios
import time

SOH = 0x01          # Start of 128-byte XMODEM data packet
EOT = 0x04          # End of transmission
ACK = 0x06          # Receiver accepted packet
NAK = 0x15          # Receiver rejected packet (resend)
CAN = 0x18          # Receiver cancelled transfer
CRC_REQ = ord("C")  # Receiver asks for XMODEM-CRC mode
FLASH_HELLO = ord("<")  # Flash bootloader announces readiness after reset
FLASH_ACK = ord(">")    # Host reply to enter Flash upload mode


def crc16_xmodem(data: bytes) -> int:
    """Compute CRC-16/XMODEM (polynomial 0x1021, initial value 0x0000)."""
    crc = 0
    for b in data:
        crc ^= b << 8  # Align next byte with top 8 bits of CRC
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def open_serial(port: str, baud: int = termios.B115200) -> int:
    """Open the USB-serial port in raw 8N1 non-blocking mode (no line buffering)."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag: disable input translations (CR/LF, flow control)
    attrs[1] = 0  # oflag: disable output post-processing
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag: 8-bit, enable RX, ignore modem lines
    attrs[3] = 0  # lflag: disable canonical mode, echo, signals
    attrs[4] = baud  # input baud rate
    attrs[5] = baud  # output baud rate
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)  # Drop stale bytes left in UART buffers
    return fd


def read_byte(fd: int, timeout: float) -> int | None:
    deadline = time.monotonic() + timeout
    while True:
        rem = deadline - time.monotonic()
        if rem <= 0:
            return None
        r, _, _ = select.select([fd], [], [], rem)
        if r:
            chunk = os.read(fd, 1)
            if chunk:
                return chunk[0]


def write_all(fd: int, data: bytes) -> None:
    view = memoryview(data)
    sent = 0
    while sent < len(view):
        try:
            n = os.write(fd, view[sent:])
            sent += n
        except BlockingIOError:
            select.select([], [fd], [], 0.1)


def upload(
    port: str,
    flash_bin: str,
    ram_bin: str | None = None,
    mode: str = "auto",
    wait_timeout: float = 120.0,
) -> int:
    with open(flash_bin, "rb") as f:
        flash_payload = f.read()
    ram_payload = flash_payload
    if ram_bin:
        with open(ram_bin, "rb") as f:
            ram_payload = f.read()

    if len(flash_payload) > 249 * 1024 or len(ram_payload) > 249 * 1024:
        print("ERROR: Binary too large (> 249 KB)", file=sys.stderr)
        return 1

    fd = open_serial(port)
    try:
        print(f"Opened {port} @ 115200 8N1.")
        print(f"  Flash binary: {flash_bin} ({len(flash_payload)} bytes)")
        if ram_bin:
            print(f"  RAM binary:   {ram_bin} ({len(ram_payload)} bytes)")
        print("Waiting for ARIES v3 reset (press the RESET button on the board)...")
        sys.stdout.flush()

        detected_mode = None
        got_c = False
        deadline = time.monotonic() + wait_timeout
        line_buf = bytearray()
        while time.monotonic() < deadline:
            b = read_byte(fd, 0.5)
            if b is None:
                continue

            # Track banner lines cleanly (suppress repeated "Hello World...!")
            if b in (0x0A, 0x0D):
                if line_buf:
                    text = line_buf.decode("utf-8", errors="replace")
                    if "Hello World" not in text:
                        print(f"  [boot] {text}")
                        sys.stdout.flush()
                    line_buf.clear()
            else:
                line_buf.append(b)
                if len(line_buf) > 120:
                    del line_buf[:60]

            if b == FLASH_HELLO and mode in ("auto", "flash"):
                print("\nFlash bootloader detected ('<') -> sending '>' handshake")
                sys.stdout.flush()
                write_all(fd, bytes([FLASH_ACK]))
                detected_mode = "flash"
                break

            if b == CRC_REQ and mode in ("auto", "ram"):
                # Real XMODEM 'C' is sent alone (followed by silence).
                # Ignore 'C' inside ASCII banners like "C-DAC, INDIA".
                nxt = read_byte(fd, 0.08)
                if nxt is None:
                    print("\nUART/RAM bootloader detected (standalone 'C')")
                    sys.stdout.flush()
                    detected_mode = "ram"
                    got_c = True
                    break
                if nxt in (0x0A, 0x0D):
                    text = line_buf.decode("utf-8", errors="replace")
                    if "Hello World" not in text:
                        print(f"  [boot] {text}")
                        sys.stdout.flush()
                    line_buf.clear()
                else:
                    line_buf.append(nxt)

        if detected_mode is None:
            print(
                f"\nERROR: Timed out waiting for bootloader. Last line: {bytes(line_buf)!r}",
                file=sys.stderr,
            )
            return 2

        # Auto-pick the binary matching the detected bootloader (0x202000 flash vs 0x200000 RAM)
        payload = flash_payload if detected_mode == "flash" else ram_payload

        if not got_c:
            # Drain any flasher banner and start IMMEDIATELY on the first 'C'
            # (ARIES v3 spams 'C' continuously faster than 80ms!)
            c_deadline = time.monotonic() + 15.0
            while time.monotonic() < c_deadline:
                b = read_byte(fd, 0.5)
                if b is None:
                    continue
                if b == CRC_REQ:
                    got_c = True
                    break
                if 32 <= b < 127 or b in (10, 13):
                    print(chr(b), end="", flush=True)
            print()
            if not got_c:
                print("\nERROR: Did not receive 'C' XMODEM start byte.", file=sys.stderr)
                return 3

        blocks = [payload[i : i + 128] for i in range(0, len(payload), 128)] or [b""]
        total = len(blocks)
        print(f"Uploading {total} blocks ({total * 128} bytes padded) in {detected_mode.upper()} mode...")
        sys.stdout.flush()

        for idx, raw in enumerate(blocks):
            blk = (idx + 1) & 0xFF  # ARIES v3 XMODEM block numbering starts at 1 (wraps mod 256)
            data = raw + bytes([0xFF]) * (128 - len(raw))  # Pad final block with 0xFF (matches xmodemflasher)
            crc = crc16_xmodem(data)
            # Frame: [SOH, block_num, ~block_num] + 128-byte payload + 2-byte big-endian CRC16
            packet = bytes([SOH, blk, (~blk) & 0xFF]) + data + bytes([crc >> 8, crc & 0xFF])

            for attempt in range(1, 11):
                write_all(fd, packet)
                resp = None
                wait_ack = time.monotonic() + 3.0
                while time.monotonic() < wait_ack:
                    rb = read_byte(fd, max(0.05, wait_ack - time.monotonic()))
                    if rb is None:
                        break
                    if rb in (ACK, NAK, CAN):
                        resp = rb
                        break
                    # Skip stray banner/echo bytes (e.g. "C-DAC, INDIA" or repeated 'C')
                if resp == ACK:
                    break
                if resp == CAN:
                    print("\nERROR: Transfer cancelled by target (CAN).", file=sys.stderr)
                    return 4
                print(f"\nRetry block {idx + 1} (attempt {attempt}, resp={resp!r})")
            else:
                print(f"\nERROR: Failed to send block {idx + 1} after 10 attempts.", file=sys.stderr)
                return 5

            if (idx + 1) % 8 == 0 or (idx + 1) == total:
                print(f"  Sent {idx + 1}/{total} blocks")
                sys.stdout.flush()

        # Send EOT
        for _ in range(5):
            write_all(fd, bytes([EOT]))
            resp = read_byte(fd, 2.0)
            if resp == ACK:
                break

        if detected_mode == "ram":
            write_all(fd, b"\r")

        print("Upload complete! Reading serial output for 6 seconds...")
        sys.stdout.flush()
        end = time.monotonic() + 6.0
        out = bytearray()
        while time.monotonic() < end:
            r, _, _ = select.select([fd], [], [], 0.2)
            if r:
                out.extend(os.read(fd, 1024))
        if out:
            print("--- Serial output ---")
            print(out.decode("utf-8", errors="replace"))
        else:
            print("(No serial output received yet)")
        return 0
    finally:
        os.close(fd)


def main() -> int:
    if len(sys.argv) < 3:
        print(f"Usage: {sys.argv[0]} <port> <flash.bin> [ram.bin] [timeout_sec]")
        return 1
    port = sys.argv[1]
    flash_bin = sys.argv[2]
    ram_bin = sys.argv[3] if len(sys.argv) > 3 else None
    timeout = float(sys.argv[4]) if len(sys.argv) > 4 else 120.0
    return upload(port, flash_bin, ram_bin=ram_bin, mode="auto", wait_timeout=timeout)


if __name__ == "__main__":
    raise SystemExit(main())
