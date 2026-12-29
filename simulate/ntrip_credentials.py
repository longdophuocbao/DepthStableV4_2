"""Windows DPAPI, current user only. No secrets in the HTTP interface."""
import ctypes as c
from ctypes import wintypes as w
from pathlib import Path
import getpass

FILE = Path(__file__).with_name(".ntrip.dpapi")


class Blob(c.Structure):
    _fields_ = [("size", w.DWORD), ("data", c.c_void_p)]


def transform(payload, protect):
    buf = c.create_string_buffer(payload)
    src, dst = Blob(len(payload), c.addressof(buf)), Blob()
    crypt = c.windll.crypt32
    fn = crypt.CryptProtectData if protect else crypt.CryptUnprotectData
    if not fn(c.byref(src), None, None, None, None, 1, c.byref(dst)):
        raise c.WinError()
    try:
        return c.string_at(dst.data, dst.size)
    finally:
        c.windll.kernel32.LocalFree(c.c_void_p(dst.data))


def save(user, password):
    if not user or not password or ":" in user:
        raise ValueError("Invalid credentials")
    payload = (user + ":" + password).encode()
    encrypted = transform(payload, True)
    if transform(encrypted, False) != payload:
        raise ValueError("DPAPI validation failed")
    FILE.write_bytes(encrypted)


def load():
    return transform(FILE.read_bytes(), False)


if __name__ == "__main__":
    save(input("NTRIP user: ").strip(), getpass.getpass("NTRIP password: "))
