#!/usr/bin/env python3
"""Blue point tracker using Hikvision MVS SDK.

It detects the largest blue blob in the Hikvision camera stream and sends its
normalized position to the lower controller using the existing CDC serial frame:
  0xFF | fire | float pitch | float yaw | 0xFE

Coordinate convention:
  yaw   = horizontal offset, right positive, range about [-1, 1]
  pitch = vertical offset,   up positive,    range about [-1, 1]
"""

from __future__ import annotations

import argparse
import importlib
import os
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple
import tkinter as tk
from tkinter import ttk

import cv2
import numpy as np
import serial
from ctypes import POINTER, c_ubyte, cast
from serial.tools import list_ports

FRAME_HEAD = 0xFF
FRAME_TAIL = 0xFE
DEFAULT_BAUD = 115200
DEFAULT_SDK_ROOT = r"C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64"

PIXEL_TYPE_MONO8 = 0x01080001
PIXEL_TYPE_BAYER_RG8 = 0x01080009
PIXEL_TYPE_BAYER_GR8 = 0x0108000A
PIXEL_TYPE_BAYER_GB8 = 0x0108000B
PIXEL_TYPE_BAYER_BG8 = 0x0108000C
PIXEL_TYPE_RGB8_PACKED = 0x02180014
PIXEL_TYPE_BGR8_PACKED = 0x02180015
PIXEL_TYPE_YUV422_PACKED = 0x0210001F


@dataclass
class Detection:
    found: bool
    x: float = 0.0
    y: float = 0.0
    area: float = 0.0
    bbox: Tuple[int, int, int, int] | None = None


def pack_frame(fire: int, pitch: float, yaw: float) -> bytes:
    return struct.pack("<BBffB", FRAME_HEAD, 1 if fire else 0, float(pitch), float(yaw), FRAME_TAIL)


def list_serial_port_names() -> list[str]:
    return [port.device for port in list_ports.comports()]


def launch_config_ui(args: argparse.Namespace) -> argparse.Namespace | None:
    root = tk.Tk()
    root.title("Blue Point Tracker Launcher")
    root.geometry("520x330")
    root.resizable(False, False)

    selected: dict[str, object] = {"ok": False}

    sdk_var = tk.StringVar(value=args.sdk_root)
    dev_var = tk.IntVar(value=args.device_index)
    port_var = tk.StringVar(value=args.port)
    baud_var = tk.IntVar(value=args.baud)
    fps_var = tk.DoubleVar(value=args.fps)
    min_area_var = tk.DoubleVar(value=args.min_area)
    swap_rb_var = tk.IntVar(value=1 if getattr(args, "swap_rb", True) else 0)

    frame = ttk.Frame(root, padding=12)
    frame.pack(fill="both", expand=True)
    frame.columnconfigure(1, weight=1)

    ttk.Label(frame, text="SDK Root").grid(row=0, column=0, sticky="w", pady=(0, 8))
    ttk.Entry(frame, textvariable=sdk_var).grid(row=0, column=1, sticky="ew", padx=(8, 0), pady=(0, 8))

    ttk.Label(frame, text="Device Index").grid(row=1, column=0, sticky="w", pady=(0, 8))
    ttk.Entry(frame, textvariable=dev_var, width=10).grid(row=1, column=1, sticky="w", padx=(8, 0), pady=(0, 8))

    ttk.Label(frame, text="Serial Port").grid(row=2, column=0, sticky="w", pady=(0, 8))
    port_combo = ttk.Combobox(frame, textvariable=port_var, state="normal")
    port_combo.grid(row=2, column=1, sticky="ew", padx=(8, 0), pady=(0, 8))

    def refresh_ports() -> None:
        ports = list_serial_port_names()
        port_combo["values"] = ports
        if ports and not port_var.get().strip():
            port_var.set(ports[0])

    ttk.Button(frame, text="Refresh Ports", command=refresh_ports).grid(row=2, column=2, sticky="w", padx=(8, 0), pady=(0, 8))

    ttk.Label(frame, text="Baud").grid(row=3, column=0, sticky="w", pady=(0, 8))
    ttk.Entry(frame, textvariable=baud_var, width=12).grid(row=3, column=1, sticky="w", padx=(8, 0), pady=(0, 8))

    ttk.Label(frame, text="FPS").grid(row=4, column=0, sticky="w", pady=(0, 8))
    ttk.Entry(frame, textvariable=fps_var, width=12).grid(row=4, column=1, sticky="w", padx=(8, 0), pady=(0, 8))

    ttk.Label(frame, text="Min Area").grid(row=5, column=0, sticky="w", pady=(0, 8))
    ttk.Entry(frame, textvariable=min_area_var, width=12).grid(row=5, column=1, sticky="w", padx=(8, 0), pady=(0, 8))

    ttk.Checkbutton(frame, text="Swap R/B Channels", variable=swap_rb_var).grid(row=6, column=0, columnspan=2, sticky="w", pady=(0, 8))

    hint = (
        "Tips:\n"
        "1) Serial Port can be empty to run camera-only mode.\n"
        "2) Device Index starts from 0.\n"
        "3) SDK Root can be left empty if auto-detection works."
    )
    ttk.Label(frame, text=hint, justify="left").grid(row=7, column=0, columnspan=3, sticky="w", pady=(8, 10))

    btn_row = ttk.Frame(frame)
    btn_row.grid(row=8, column=0, columnspan=3, sticky="e")

    def on_start() -> None:
        args.sdk_root = sdk_var.get().strip()
        args.device_index = int(dev_var.get())
        args.port = port_var.get().strip()
        args.baud = int(baud_var.get())
        args.fps = float(fps_var.get())
        args.min_area = float(min_area_var.get())
        args.swap_rb = bool(swap_rb_var.get())
        selected["ok"] = True
        root.destroy()

    def on_cancel() -> None:
        selected["ok"] = False
        root.destroy()

    ttk.Button(btn_row, text="Cancel", command=on_cancel).pack(side="right")
    ttk.Button(btn_row, text="Start", command=on_start).pack(side="right", padx=(0, 8))

    refresh_ports()
    root.mainloop()

    if not selected["ok"]:
        return None
    return args


def _candidate_sdk_roots(explicit_root: str | None) -> list[Path]:
    roots: list[Path] = []
    seen: set[str] = set()

    def add_root(path_like: str | Path | None) -> None:
        if not path_like:
            return
        path = Path(path_like)
        key = str(path.resolve()) if path.exists() else str(path)
        if key not in seen:
            seen.add(key)
            roots.append(path)

    add_root(explicit_root)
    for env_name in ("MVSDK_ROOT", "MVS_ROOT", "HIKROBOT_MVS_ROOT", "HIKVISION_MVS_ROOT"):
        add_root(os.environ.get(env_name))

    for default_root in (
        r"C:\Program Files\MVS",
        r"C:\Program Files (x86)\MVS",
        r"D:\Program Files\MVS",
        r"C:\MVS",
        r"D:\MVS",
    ):
        add_root(default_root)

    return roots


def _candidate_runtime_dirs() -> list[Path]:
    dirs: list[Path] = []
    seen: set[str] = set()

    def add_dir(path_like: str | Path | None) -> None:
        if not path_like:
            return
        p = Path(path_like)
        key = str(p)
        if key in seen:
            return
        seen.add(key)
        if p.is_dir():
            dirs.append(p)

    # User-confirmed runtime path and common defaults.
    add_dir(r"C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64")
    add_dir(r"C:\Program Files\Common Files\MVS\Runtime\Win64_x64")
    add_dir(r"D:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64")
    add_dir(r"D:\Program Files\Common Files\MVS\Runtime\Win64_x64")

    # Linux SDK uses this env var; on Windows some installations also set it.
    add_dir(os.environ.get("MVCAM_COMMON_RUNENV"))
    return dirs


def _bootstrap_hikvision_sdk(explicit_root: str | None) -> object:
    """Add likely SDK folders to sys.path and import the Hikvision wrapper module."""

    roots = _candidate_sdk_roots(explicit_root)
    search_dirs: list[Path] = []

    for root in roots:
        for rel in (
            Path("Development") / "Samples" / "Python",
            Path("Development") / "Samples" / "Python" / "MvImport",
            Path("Development") / "Samples" / "Python" / "MvCameraControl_class.py",
            Path("Development") / "Libraries" / "Win64" / "x64",
            Path("Development") / "Libraries" / "Win32" / "x86",
            Path("Runtime"),
        ):
            candidate = root / rel
            if candidate.is_file() and candidate.suffix.lower() == ".py":
                search_dirs.append(candidate.parent)
            elif candidate.is_dir():
                search_dirs.append(candidate)

        for dll_path in root.rglob("MvCameraControl.dll"):
            search_dirs.append(dll_path.parent)

    for directory in search_dirs + _candidate_runtime_dirs():
        directory_str = str(directory)
        if directory_str not in sys.path:
            sys.path.insert(0, directory_str)
        if hasattr(os, "add_dll_directory"):
            try:
                os.add_dll_directory(directory_str)
            except OSError:
                pass

        # Keep PATH in sync for wrappers that call WinDLL by bare file name.
        path_env = os.environ.get("PATH", "")
        if directory_str.lower() not in path_env.lower():
            os.environ["PATH"] = directory_str + os.pathsep + path_env

    import_errors: list[str] = []
    for mod_name in ("MvCameraControl_class", "MvImport.MvCameraControl_class"):
        try:
            return importlib.import_module(mod_name)
        except Exception as exc:  # pragma: no cover
            import_errors.append(f"{mod_name}: {type(exc).__name__}: {exc}")

    has_wrapper = any((root / "Development" / "Samples" / "Python" / "MvImport" / "MvCameraControl_class.py").exists() for root in roots)
    has_native_dll = any((root / "MvCameraControl.dll").exists() for root in roots)

    extra_hint = ""
    if has_wrapper and not has_native_dll:
        extra_hint = (
            "Detected Python wrapper in MVS, but native 'MvCameraControl.dll' was not found under the SDK root. "
            "Please confirm MVS C runtime/SDK components are installed, or add the DLL directory to PATH."
        )

    detail = "\n".join(import_errors)
    raise SystemExit(
        "Cannot import Hikvision MVS Python wrapper.\n"
        f"Tried roots: {[str(r) for r in roots]}\n"
        f"Import details:\n{detail}\n"
        f"{extra_hint}"
    )


class SerialLink:
    def __init__(self, port: Optional[str], baud: int = DEFAULT_BAUD) -> None:
        self.port_name = port.strip() if port else ""
        self.baud = int(baud)
        self.serial_port: serial.Serial | None = None

    def open(self) -> bool:
        if not self.port_name:
            return False
        self.serial_port = serial.Serial(self.port_name, baudrate=self.baud, timeout=0.1)
        return True

    def close(self) -> None:
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            finally:
                self.serial_port = None

    def send(self, fire: int, pitch: float, yaw: float) -> None:
        if self.serial_port is None or not self.serial_port.is_open:
            return
        self.serial_port.write(pack_frame(fire, pitch, yaw))
        self.serial_port.flush()


class HikvisionCamera:
    def __init__(self, device_index: int = 0, sdk_root: str | None = None, swap_rb: bool = True) -> None:
        self.device_index = device_index
        self.sdk_root = sdk_root
        self.swap_rb = bool(swap_rb)
        self.sdk = None
        self.cam = None
        self.device_list = None

    def _const(self, name: str, fallback: int) -> int:
        if self.sdk is not None and hasattr(self.sdk, name):
            return int(getattr(self.sdk, name))
        return int(fallback)

    def open(self) -> None:
        self.sdk = _bootstrap_hikvision_sdk(self.sdk_root)

        self.device_list = self.sdk.MV_CC_DEVICE_INFO_LIST()
        layer_type = self._const("MV_GIGE_DEVICE", 0x00000001) | self._const("MV_USB_DEVICE", 0x00000002)
        ret = self.sdk.MvCamera.MV_CC_EnumDevices(layer_type, self.device_list)
        if ret != 0:
            raise RuntimeError(f"MV_CC_EnumDevices failed: 0x{ret:08X}")
        if int(self.device_list.nDeviceNum) == 0:
            raise RuntimeError("No Hikvision camera found")

        index = max(0, min(int(self.device_index), int(self.device_list.nDeviceNum) - 1))
        device_info = cast(self.device_list.pDeviceInfo[index], POINTER(self.sdk.MV_CC_DEVICE_INFO)).contents

        self.cam = self.sdk.MvCamera()
        ret = self.cam.MV_CC_CreateHandle(device_info)
        if ret != 0:
            raise RuntimeError(f"MV_CC_CreateHandle failed: 0x{ret:08X}")

        access_mode = self._const("MV_ACCESS_Exclusive", 0)
        ret = self.cam.MV_CC_OpenDevice(access_mode, 0)
        if ret != 0:
            raise RuntimeError(f"MV_CC_OpenDevice failed: 0x{ret:08X}")

        for name, value in (("TriggerMode", 0), ("AcquisitionMode", 2)):
            try:
                self.cam.MV_CC_SetEnumValue(name, int(value))
            except Exception:
                pass

        ret = self.cam.MV_CC_StartGrabbing()
        if ret != 0:
            raise RuntimeError(f"MV_CC_StartGrabbing failed: 0x{ret:08X}")

    def close(self) -> None:
        if self.cam is not None:
            try:
                try:
                    self.cam.MV_CC_StopGrabbing()
                except Exception:
                    pass
                try:
                    self.cam.MV_CC_CloseDevice()
                except Exception:
                    pass
                try:
                    self.cam.MV_CC_DestroyHandle()
                except Exception:
                    pass
            finally:
                self.cam = None

    def grab_frame(self, timeout_ms: int = 1000) -> Optional[np.ndarray]:
        if self.cam is None:
            return None

        st_frame = self.sdk.MV_FRAME_OUT()
        ret = self.cam.MV_CC_GetImageBuffer(st_frame, int(timeout_ms))
        if ret != 0:
            return None

        try:
            width = int(st_frame.stFrameInfo.nWidth)
            height = int(st_frame.stFrameInfo.nHeight)
            pixel_type = int(st_frame.stFrameInfo.enPixelType)
            frame_len = int(st_frame.stFrameInfo.nFrameLen)
            if frame_len <= 0 or not bool(st_frame.pBufAddr):
                return None

            # Copy SDK-managed frame before releasing the image buffer.
            raw = np.ctypeslib.as_array(st_frame.pBufAddr, shape=(frame_len,)).copy()
            return self._convert_to_bgr(raw, width, height, pixel_type)
        finally:
            try:
                self.cam.MV_CC_FreeImageBuffer(st_frame)
            except Exception:
                pass

    def _convert_to_bgr(self, raw: np.ndarray, width: int, height: int, pixel_type: int) -> np.ndarray:
        frame_bgr: Optional[np.ndarray]
        if pixel_type == self._const("PixelType_Gvsp_BGR8_Packed", PIXEL_TYPE_BGR8_PACKED):
            frame_bgr = raw.reshape((height, width, 3)).copy()

        elif pixel_type == self._const("PixelType_Gvsp_RGB8_Packed", PIXEL_TYPE_RGB8_PACKED):
            frame_bgr = cv2.cvtColor(raw.reshape((height, width, 3)), cv2.COLOR_RGB2BGR)

        elif pixel_type == self._const("PixelType_Gvsp_Mono8", PIXEL_TYPE_MONO8):
            frame_bgr = cv2.cvtColor(raw.reshape((height, width)), cv2.COLOR_GRAY2BGR)

        else:
            bayer_map = {
                self._const("PixelType_Gvsp_BayerRG8", PIXEL_TYPE_BAYER_RG8): cv2.COLOR_BAYER_RG2BGR,
                self._const("PixelType_Gvsp_BayerGR8", PIXEL_TYPE_BAYER_GR8): cv2.COLOR_BAYER_GR2BGR,
                self._const("PixelType_Gvsp_BayerGB8", PIXEL_TYPE_BAYER_GB8): cv2.COLOR_BAYER_GB2BGR,
                self._const("PixelType_Gvsp_BayerBG8", PIXEL_TYPE_BAYER_BG8): cv2.COLOR_BAYER_BG2BGR,
            }
            if pixel_type in bayer_map:
                frame_bgr = cv2.cvtColor(raw.reshape((height, width)), bayer_map[pixel_type])

            elif pixel_type == self._const("PixelType_Gvsp_YUV422_Packed", PIXEL_TYPE_YUV422_PACKED):
                frame_bgr = cv2.cvtColor(raw.reshape((height, width, 2)), cv2.COLOR_YUV2BGR_YUYV)

            else:
                gray = raw[: width * height].reshape((height, width))
                frame_bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        if self.swap_rb:
            frame_bgr = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)

        return frame_bgr


class BluePointTracker:
    def __init__(
        self,
        device_index: int = 0,
        sdk_root: str | None = None,
        port: str = "",
        baud: int = DEFAULT_BAUD,
        min_area: float = 80.0,
        blur_size: int = 5,
        morphology_size: int = 5,
        fps_limit: float = 30.0,
        swap_rb: bool = True,
        display_max_width: int = 0,
        display_max_height: int = 0,
        min_component_ratio: float = 0.2,
        single_component_min_area: float = 0.0,
        hsv_low: Tuple[int, int, int] = (95, 100, 60),
        hsv_high: Tuple[int, int, int] = (135, 255, 255),
    ) -> None:
        self.device_index = device_index
        self.sdk_root = sdk_root
        self.min_area = float(min_area)
        self.blur_size = blur_size | 1
        self.morphology_size = morphology_size | 1
        self.fps_limit = max(float(fps_limit), 1.0)
        self.swap_rb = bool(swap_rb)
        self.display_max_width = int(display_max_width)
        self.display_max_height = int(display_max_height)
        self.min_component_ratio = max(0.0, min(float(min_component_ratio), 1.0))
        self.single_component_min_area = max(float(single_component_min_area), 0.0)
        self.hsv_low = np.array(hsv_low, dtype=np.uint8)
        self.hsv_high = np.array(hsv_high, dtype=np.uint8)
        self.serial_link = SerialLink(port, baud)
        self.camera = HikvisionCamera(device_index=device_index, sdk_root=sdk_root, swap_rb=self.swap_rb)
        self.last_detection = Detection(False)
        self.last_frame_shape: Tuple[int, int] | None = None

    def _get_display_limits(self) -> Tuple[int, int]:
        if self.display_max_width > 0 and self.display_max_height > 0:
            return self.display_max_width, self.display_max_height

        try:
            root = tk.Tk()
            root.withdraw()
            sw = int(root.winfo_screenwidth())
            sh = int(root.winfo_screenheight())
            root.destroy()
            # Reserve some margin for taskbar/window decorations.
            return max(int(sw * 0.9), 320), max(int(sh * 0.85), 240)
        except Exception:
            return 1280, 720

    def _fit_for_display(self, frame: np.ndarray) -> np.ndarray:
        h, w = frame.shape[:2]
        max_w, max_h = self._get_display_limits()
        if w <= max_w and h <= max_h:
            return frame

        scale = min(max_w / float(w), max_h / float(h))
        new_w = max(1, int(round(w * scale)))
        new_h = max(1, int(round(h * scale)))
        return cv2.resize(frame, (new_w, new_h), interpolation=cv2.INTER_AREA)

    def close(self) -> None:
        self.camera.close()
        self.serial_link.close()
        cv2.destroyAllWindows()

    def _detect_blue_blob(self, frame: np.ndarray) -> Detection:
        blurred = cv2.GaussianBlur(frame, (self.blur_size, self.blur_size), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_low, self.hsv_high)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (self.morphology_size, self.morphology_size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        largest_area = 0.0
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area > largest_area:
                largest_area = area

        if not contours or largest_area < self.min_area:
            # Fallback for far/dark targets: relax S and V lower bounds while keeping H range.
            relaxed_low = np.array(
                [
                    int(self.hsv_low[0]),
                    max(45, int(self.hsv_low[1]) - 40),
                    max(15, int(self.hsv_low[2]) - 45),
                ],
                dtype=np.uint8,
            )
            relaxed_mask = cv2.inRange(hsv, relaxed_low, self.hsv_high)
            relaxed_mask = cv2.morphologyEx(relaxed_mask, cv2.MORPH_OPEN, kernel)
            relaxed_mask = cv2.morphologyEx(relaxed_mask, cv2.MORPH_CLOSE, kernel)

            if cv2.countNonZero(relaxed_mask) > cv2.countNonZero(mask):
                mask = relaxed_mask
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                largest_area = 0.0
                for contour in contours:
                    area = float(cv2.contourArea(contour))
                    if area > largest_area:
                        largest_area = area

        if not contours:
            return Detection(False, area=0.0)

        if largest_area < self.min_area:
            return Detection(False, area=largest_area)

        area_threshold = max(self.min_area, largest_area * self.min_component_ratio)
        filtered_mask = np.zeros_like(mask)
        kept_areas: list[float] = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area >= area_threshold:
                kept_areas.append(area)
                cv2.drawContours(filtered_mask, [contour], -1, 255, thickness=-1)

        if self.single_component_min_area > 0.0 and len(kept_areas) == 1 and kept_areas[0] < self.single_component_min_area:
            return Detection(False, area=kept_areas[0])

        mask = filtered_mask

        area = float(cv2.countNonZero(mask))
        if area < self.min_area:
            return Detection(False, area=area)

        m = cv2.moments(mask, binaryImage=True)
        if m["m00"] == 0.0:
            return Detection(False, area=area)

        cx = float(m["m10"] / m["m00"])
        cy = float(m["m01"] / m["m00"])

        ys, xs = np.where(mask > 0)
        if xs.size == 0 or ys.size == 0:
            return Detection(False, area=area)
        x_min = int(xs.min())
        x_max = int(xs.max())
        y_min = int(ys.min())
        y_max = int(ys.max())
        bbox = (x_min, y_min, x_max - x_min + 1, y_max - y_min + 1)

        return Detection(True, x=cx, y=cy, area=area, bbox=bbox)

    def _normalize_point(self, frame: np.ndarray, detection: Detection) -> Tuple[float, float]:
        h, w = frame.shape[:2]
        self.last_frame_shape = (h, w)

        center_x = w * 0.5
        center_y = h * 0.5
        half_w = max(center_x, 1.0)
        half_h = max(center_y, 1.0)

        yaw = (detection.x - center_x) / half_w
        pitch = (center_y - detection.y) / half_h

        yaw = float(max(-1.0, min(1.0, yaw)))
        pitch = float(max(-1.0, min(1.0, pitch)))
        return pitch, yaw

    def _draw_overlay(self, frame: np.ndarray, detection: Detection, pitch: float, yaw: float) -> np.ndarray:
        overlay = frame.copy()
        h, w = overlay.shape[:2]
        cx = int(w * 0.5)
        cy = int(h * 0.5)

        cv2.drawMarker(overlay, (cx, cy), (160, 160, 160), markerType=cv2.MARKER_CROSS, markerSize=24, thickness=1)
        cv2.line(overlay, (cx, 0), (cx, h), (60, 60, 60), 1)
        cv2.line(overlay, (0, cy), (w, cy), (60, 60, 60), 1)

        if detection.found:
            px = int(round(detection.x))
            py = int(round(detection.y))
            cv2.circle(overlay, (px, py), 8, (0, 255, 255), 2)
            if detection.bbox is not None:
                x, y, bw, bh = detection.bbox
                cv2.rectangle(overlay, (x, y), (x + bw, y + bh), (0, 220, 0), 2)
            cv2.putText(
                overlay,
                f"blue x={detection.x:.1f} y={detection.y:.1f} area={detection.area:.0f}",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                overlay,
                f"norm pitch={pitch:+.4f} yaw={yaw:+.4f}",
                (12, 58),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 230, 0),
                2,
                cv2.LINE_AA,
            )
        else:
            cv2.putText(
                overlay,
                "blue point not found",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )

        cv2.putText(
            overlay,
            f"q/ESC quit   r reconnect serial   p pause send   c swapRB({'ON' if self.swap_rb else 'OFF'})",
            (12, h - 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (220, 220, 220),
            1,
            cv2.LINE_AA,
        )
        return overlay

    def run(self) -> int:
        try:
            self.camera.open()
        except Exception as exc:
            print(f"Camera open failed: {exc}")
            return 1

        cv2.namedWindow("Blue Point Tracker (Hikvision SDK)", cv2.WINDOW_NORMAL)

        try:
            try:
                if self.serial_link.open():
                    print(f"Serial connected: {self.serial_link.port_name} @ {self.serial_link.baud}")
                else:
                    print("Serial disabled: no port selected")
            except Exception as exc:
                print(f"Serial open failed: {exc}")

            paused = False
            frame_period = 1.0 / self.fps_limit
            last_frame_time = 0.0

            while True:
                now = time.monotonic()
                if now - last_frame_time < frame_period:
                    time.sleep(0.001)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q")):
                        break
                    if key == ord("p"):
                        paused = not paused
                    if key == ord("c"):
                        self.swap_rb = not self.swap_rb
                        self.camera.swap_rb = self.swap_rb
                    if key == ord("r"):
                        self.serial_link.close()
                        try:
                            if self.serial_link.open():
                                print(f"Serial reconnected: {self.serial_link.port_name}")
                        except Exception as exc:
                            print(f"Serial reconnect failed: {exc}")
                    continue

                last_frame_time = now
                frame = self.camera.grab_frame(timeout_ms=1000)
                if frame is None:
                    print("Frame grab failed")
                    time.sleep(0.05)
                    continue

                frame = cv2.flip(frame, 1)
                detection = self._detect_blue_blob(frame)
                self.last_detection = detection

                fire = 1 if detection.found else 0
                pitch = 0.0
                yaw = 0.0
                if detection.found:
                    pitch, yaw = self._normalize_point(frame, detection)

                if not paused:
                    try:
                        self.serial_link.send(fire, pitch, yaw)
                    except Exception as exc:
                        print(f"Serial send failed: {exc}")

                overlay = self._draw_overlay(frame, detection, pitch, yaw)
                cv2.imshow("Blue Point Tracker (Hikvision SDK)", self._fit_for_display(overlay))

                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
                if key == ord("p"):
                    paused = not paused
                if key == ord("c"):
                    self.swap_rb = not self.swap_rb
                    self.camera.swap_rb = self.swap_rb
                if key == ord("r"):
                    self.serial_link.close()
                    try:
                        if self.serial_link.open():
                            print(f"Serial reconnected: {self.serial_link.port_name}")
                    except Exception as exc:
                        print(f"Serial reconnect failed: {exc}")
        finally:
            self.close()
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Detect blue point from Hikvision camera and send its position to the lower controller.")
    parser.add_argument("--device-index", "--camera", dest="device_index", type=int, default=0, help="Hikvision device index (default: 0)")
    parser.add_argument("--sdk-root", type=str, default=DEFAULT_SDK_ROOT, help="Hikvision MVS SDK installation root")
    parser.add_argument("--port", type=str, default="", help="Serial port, e.g. COM5")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="Serial baud rate")
    parser.add_argument("--min-area", type=float, default=80.0, help="Minimum blue blob area")
    parser.add_argument("--min-component-ratio", type=float, default=0.2, help="Ignore blue components smaller than this ratio of the largest component")
    parser.add_argument("--single-component-min-area", type=float, default=0.0, help="If only one blue component remains, require at least this area (0 to disable)")
    parser.add_argument("--fps", type=float, default=30.0, help="Send/update rate limit")
    parser.add_argument("--h-low", type=int, default=95, help="HSV H low")
    parser.add_argument("--s-low", type=int, default=100, help="HSV S low")
    parser.add_argument("--v-low", type=int, default=60, help="HSV V low")
    parser.add_argument("--h-high", type=int, default=135, help="HSV H high")
    parser.add_argument("--s-high", type=int, default=255, help="HSV S high")
    parser.add_argument("--v-high", type=int, default=255, help="HSV V high")
    parser.add_argument("--swap-rb", action=argparse.BooleanOptionalAction, default=True, help="Swap red/blue channels after decode")
    parser.add_argument("--display-max-width", type=int, default=0, help="Max display width in pixels (0 = auto)")
    parser.add_argument("--display-max-height", type=int, default=0, help="Max display height in pixels (0 = auto)")
    parser.add_argument("--no-ui", action="store_true", help="Disable launcher UI and use CLI args directly")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not args.no_ui:
        args = launch_config_ui(args)
        if args is None:
            return 0

    tracker = BluePointTracker(
        device_index=args.device_index,
        sdk_root=args.sdk_root or None,
        port=args.port,
        baud=args.baud,
        min_area=args.min_area,
        min_component_ratio=args.min_component_ratio,
        single_component_min_area=args.single_component_min_area,
        fps_limit=args.fps,
        swap_rb=args.swap_rb,
        display_max_width=args.display_max_width,
        display_max_height=args.display_max_height,
        hsv_low=(args.h_low, args.s_low, args.v_low),
        hsv_high=(args.h_high, args.s_high, args.v_high),
    )
    return tracker.run()


if __name__ == "__main__":
    raise SystemExit(main())
