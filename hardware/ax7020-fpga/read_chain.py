"""Shift a marker through the default ID registers via Digilent FT232H."""
from ctypes import CDLL, c_void_p, create_string_buffer

ft = CDLL("libftdi1.so.2")
ft.ftdi_new.restype = c_void_p
ctx = c_void_p(ft.ftdi_new())
if not ctx:
    raise SystemExit("FTDI context allocation failed")

def check(rc):
    if rc < 0:
        raise RuntimeError("FTDI error %d" % rc)
    return rc

try:
    check(ft.ftdi_usb_open_desc(ctx, 0x403, 0x6014, None, b"210512180081"))
    try:
        check(ft.ftdi_set_bitmode(ctx, 0, 0))
        check(ft.ftdi_set_bitmode(ctx, 0, 2))
        check(ft.ftdi_set_latency_timer(ctx, 2))
        check(ft.ftdi_usb_purge_buffers(ctx))
        # SMT2-NC, 500 kHz, disable MPSSE loopback.
        setup = bytes.fromhex("80 e8 eb 82 00 60 85 8a 97 8d 86 3b 00")
        # TAP reset -> idle -> select DR -> capture DR -> shift DR.
        enter = bytes.fromhex("4b 05 1f 4b 02 01")
        leave = bytes.fromhex("4b 04 1f 4b 00 00 87")
        marker = bytes.fromhex("a5 5a 63 96") + bytes(16)
        packet = setup + enter + bytes([0x39,len(marker)-1,0]) + marker + leave
        if check(ft.ftdi_write_data(ctx,packet,len(packet))) != len(packet):
            raise RuntimeError("Short USB write")
        buf = create_string_buffer(len(marker))
        n = check(ft.ftdi_read_data(ctx,buf,len(marker)))
        data = buf.raw[:n]
        print("DR:", data.hex(" "))
        if n != len(marker) or data[8:12] != marker[:4]:
            raise SystemExit("Expected 64-bit chain marker missing")
        print("64-bit chain verified")
    finally:
        ft.ftdi_set_bitmode(ctx,0,0)
        ft.ftdi_usb_close(ctx)
finally:
    ft.ftdi_free(ctx)
