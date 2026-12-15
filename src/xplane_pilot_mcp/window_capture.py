"""Opt-in capture of the X-Plane Windows client area by its window handle."""

from __future__ import annotations

import ctypes
import sys
from ctypes import wintypes
from pathlib import PureWindowsPath



_TITLE = "X-Plane"
_EXE_NAME = "x-plane.exe"
_PROCESS_QUERY_LIMITED_INFORMATION = 0x1000


def _find_xplane_window():
    if sys.platform != "win32":
        raise RuntimeError("X-Plane window capture requires Windows")
    user = ctypes.WinDLL("user32", use_last_error=True)
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    user.FindWindowW.argtypes = (wintypes.LPCWSTR, wintypes.LPCWSTR)
    user.FindWindowW.restype = wintypes.HWND
    user.GetWindowThreadProcessId.argtypes = (wintypes.HWND, ctypes.POINTER(wintypes.DWORD))
    user.GetWindowThreadProcessId.restype = wintypes.DWORD
    user.IsIconic.argtypes = (wintypes.HWND,)
    user.IsIconic.restype = wintypes.BOOL
    kernel.OpenProcess.argtypes = (wintypes.DWORD, wintypes.BOOL, wintypes.DWORD)
    kernel.OpenProcess.restype = wintypes.HANDLE
    kernel.QueryFullProcessImageNameW.argtypes = (
        wintypes.HANDLE, wintypes.DWORD, wintypes.LPWSTR, ctypes.POINTER(wintypes.DWORD))
    kernel.QueryFullProcessImageNameW.restype = wintypes.BOOL
    kernel.CloseHandle.argtypes = (wintypes.HANDLE,)
    kernel.CloseHandle.restype = wintypes.BOOL

    hwnd = user.FindWindowW(None, _TITLE)
    if not hwnd:
        raise RuntimeError("Open the X-Plane window before starting capture")
    owner = wintypes.DWORD()
    if not user.GetWindowThreadProcessId(hwnd, ctypes.byref(owner)):
        raise ctypes.WinError(ctypes.get_last_error())
    process = kernel.OpenProcess(_PROCESS_QUERY_LIMITED_INFORMATION, False, owner.value)
    if not process:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        image_name = ctypes.create_unicode_buffer(32768)
        capacity = wintypes.DWORD(len(image_name))
        if not kernel.QueryFullProcessImageNameW(process, 0, image_name, ctypes.byref(capacity)):
            raise ctypes.WinError(ctypes.get_last_error())
    finally:
        kernel.CloseHandle(process)
    if PureWindowsPath(image_name.value).name.casefold() != _EXE_NAME:
        raise RuntimeError("The window titled X-Plane does not belong to X-Plane.exe")
    return user, hwnd, owner.value


class XPlaneWindowBackend:
    """Capture only the simulator client area using Pillow."""

    def __init__(self) -> None:
        from PIL import ImageGrab

        self._grab = ImageGrab.grab
        self._user, self.hwnd, self.pid = _find_xplane_window()
        self._owner = wintypes.DWORD()

    def _check_owner(self) -> None:
        if (not self._user.GetWindowThreadProcessId(self.hwnd, ctypes.byref(self._owner))
                or self._owner.value != self.pid):
            raise RuntimeError("The captured X-Plane window was closed or replaced")

    def grab(self):
        import numpy as np

        self._check_owner()
        if self._user.IsIconic(self.hwnd):
            return None
        try:
            frame = self._grab(window=self.hwnd)
        except TypeError as exc:
            raise RuntimeError("X-Plane window capture requires Pillow 11.2.1 or newer") from exc
        self._check_owner()
        return np.asarray(frame)[:, :, ::-1]

    def close(self) -> None:
        pass
