"""Read-only probe of the UVC extension units (2026-11-27): for every
selector GET_INFO and GET_LEN, and GET_CUR where the control is readable."""
import ctypes
import fcntl
import os
import sys

UVCIOC_CTRL_QUERY = 0xC0107521   # _IOWR('u', 0x21, struct uvc_xu_control_query), 16 bytes on arm64
GET_CUR, GET_LEN, GET_INFO = 0x81, 0x85, 0x86


class Query(ctypes.Structure):
    _fields_ = [("unit", ctypes.c_uint8), ("selector", ctypes.c_uint8), ("query", ctypes.c_uint8),
                ("size", ctypes.c_uint16), ("data", ctypes.c_void_p)]


assert ctypes.sizeof(Query) == 16


def query(fd, unit, sel, q, size):
    buf = (ctypes.c_uint8 * max(size, 1))()
    qq = Query(unit, sel, q, size, ctypes.cast(buf, ctypes.c_void_p))
    fcntl.ioctl(fd, UVCIOC_CTRL_QUERY, qq)
    return bytes(buf[:size])


def main(dev):
    fd = os.open(dev, os.O_RDWR)
    try:
        for unit, n in ((3, 24), (4, 32)):
            for sel in range(1, n + 1):
                try:
                    info = query(fd, unit, sel, GET_INFO, 1)[0]
                    ln = int.from_bytes(query(fd, unit, sel, GET_LEN, 2), "little")
                except OSError as e:
                    continue
                cur = ""
                if info & 1 and 0 < ln <= 64:
                    try:
                        cur = query(fd, unit, sel, GET_CUR, ln).hex()
                    except OSError as e:
                        cur = "GET_CUR err %d" % e.errno
                print("%s unit %d sel %2d info 0x%02x (%s%s) len %3d  cur %s" % (
                    dev, unit, sel, info, "get " if info & 1 else "", "set" if info & 2 else "", ln, cur))
    finally:
        os.close(fd)


if __name__ == "__main__":
    for d in sys.argv[1:]:
        main(d)
