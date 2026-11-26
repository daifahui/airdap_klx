#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""AirDAP USB DFU 后端（标准 DFU 1.1 + DfuSe）。

只负责设备枚举、DFU 协议、镜像分段与校验，不打印任何内容。
CLI 与后续 GUI 都调用这里的函数，前端只负责展示和收集参数。
"""
from __future__ import annotations

import struct
import time
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional, Sequence

try:
    import usb.core
    import usb.util
except ImportError:  # pragma: no cover - 依赖缺失时给出明确提示
    usb = None

VID = 0x1209
PID = 0x572D

FLASH_BASE = 0x00000000
FLASH_END = 0x0003C000
BOOT_END = 0x00002000
HOST_BASE = 0x00010000
BIND_BASE = 0x0001E000
BIND_END = 0x00020000
SECTOR = 4096
TRANSFER = 4096
DFU_SUFFIX_SIZE = 16

# DFU 1.1 类请求
DFU_DETACH = 0
DFU_DNLOAD = 1
DFU_UPLOAD = 2
DFU_GETSTATUS = 3
DFU_CLRSTATUS = 4
DFU_GETSTATE = 5
DFU_ABORT = 6

# DfuSe 命令块
DFUSE_SET_ADDRESS = 0x21
DFUSE_ERASE = 0x41
DFUSE_FIRST_BLOCK = 2

BM_CLASS_OUT_IFACE = 0x21
BM_CLASS_IN_IFACE = 0xA1

STATE_APP_IDLE = 0
STATE_DFU_IDLE = 2
STATE_DFU_DNLOAD_SYNC = 3
STATE_DFU_DNBUSY = 4
STATE_DFU_DNLOAD_IDLE = 5
STATE_DFU_MANIFEST_SYNC = 6
STATE_DFU_MANIFEST = 7
STATE_DFU_UPLOAD_IDLE = 9
STATE_DFU_ERROR = 10

STATE_NAMES = {
    0: "appIDLE",
    1: "appDETACH",
    2: "dfuIDLE",
    3: "dfuDNLOAD_SYNC",
    4: "dfuDNBUSY",
    5: "dfuDNLOAD_IDLE",
    6: "dfuMANIFEST_SYNC",
    7: "dfuMANIFEST",
    8: "dfuMANIFEST_WAIT_RESET",
    9: "dfuUPLOAD_IDLE",
    10: "dfuERROR",
}

ERROR_NAMES = {
    0: "OK",
    1: "errTARGET",
    2: "errFILE",
    3: "errWRITE",
    4: "errERASE",
    5: "errCHECK_ERASED",
    6: "errPROG",
    7: "errVERIFY",
    8: "errADDRESS",
    9: "errNOTDONE",
    10: "errFIRMWARE",
    11: "errVENDOR",
    12: "errUSBR",
    13: "errPOR",
    14: "errUNKNOWN",
    15: "errSTALLEDPKT",
}


class DfuError(Exception):
    """DFU 流程或 USB 通信错误。"""


@dataclass
class DfuStatus:
    status: int
    poll_ms: int
    state: int
    string_index: int


@dataclass
class Segment:
    start: int
    data: bytes


@dataclass
class FlashResult:
    image: str
    scope: str
    bytes_written: int
    sectors: int
    verified: bool
    rebooted: bool
    elapsed: float


def _usb_backend():
    """优先使用 libusb-package 自带的 DLL，方便 Windows 免手工安装 libusb。"""
    try:
        import libusb_package

        backend = libusb_package.get_libusb1_backend()
        if backend is not None:
            return backend
    except Exception:
        pass
    try:
        import usb.backend.libusb1 as libusb1

        return libusb1.get_backend()
    except Exception:
        return None


def _find_usb_devices():
    if usb is None:
        raise DfuError("需要 pyusb：pip install pyusb libusb-package")
    backend = _usb_backend()
    kwargs = {"find_all": True, "idVendor": VID, "idProduct": PID}
    if backend is not None:
        kwargs["backend"] = backend
    try:
        return list(usb.core.find(**kwargs))
    except usb.core.NoBackendError as exc:
        raise DfuError("未找到 libusb 后端：pip install libusb-package") from exc
    except usb.core.USBError as exc:
        raise DfuError(f"USB 枚举失败：{exc}") from exc


def _safe_string(dev, name):
    try:
        value = getattr(dev, name)
        return value if value else None
    except (usb.core.USBError, ValueError, NotImplementedError):
        return None


def _get_config(dev):
    try:
        return dev.get_active_configuration()
    except (usb.core.USBError, ValueError):
        configs = list(dev.configurations())
        if not configs:
            raise
        return configs[0]


def _probe(dev):
    """返回 (接口号, alt 数量, 模式)；不是 AirDAP DFU 设备时返回 None。"""
    config = _get_config(dev)
    settings = list(config)  # pyusb 把每个 alt setting 展开成一个 Interface
    for setting in settings:
        if setting.bInterfaceClass == 0xFE and setting.bInterfaceSubClass == 0x01:
            interface = setting.bInterfaceNumber
            alt_count = sum(1 for item in settings if item.bInterfaceNumber == interface)
            mode = "bootloader" if setting.bInterfaceProtocol == 2 else "runtime"
            return interface, alt_count, mode
    return None


class DfuDevice:
    def __init__(self, dev, interface, alt_count, mode):
        self.dev = dev
        self.interface = interface
        self.alt_count = alt_count
        self.mode = mode
        self.serial = _safe_string(dev, "serial_number")
        self.product = _safe_string(dev, "product")
        self.pointer = 0
        self.opened = False
        self.timeout_ms = 5000

    @classmethod
    def enumerate(cls, serial: Optional[str] = None) -> list["DfuDevice"]:
        devices = []
        for dev in _find_usb_devices():
            try:
                probed = _probe(dev)
            except (usb.core.USBError, ValueError):
                continue
            if probed is None:
                continue
            serial_number = _safe_string(dev, "serial_number")
            if serial and (serial_number or "").lower() != serial.lower():
                continue
            devices.append(cls(dev, *probed))
        return devices

    @property
    def label(self) -> str:
        bus = getattr(self.dev, "bus", 0)
        address = getattr(self.dev, "address", 0)
        return f"{self.mode} {bus:03d}:{address:03d} if{self.interface}"

    @property
    def has_port_numbers(self) -> bool:
        try:
            return bool(self.dev.port_numbers)
        except (AttributeError, ValueError, NotImplementedError):
            return False

    @property
    def port_key(self):
        if self.has_port_numbers:
            return (self.dev.bus, tuple(self.dev.port_numbers))
        return (self.dev.bus, self.dev.address)

    def open(self):
        if self.opened:
            return
        try:
            self.dev.set_configuration()
        except usb.core.USBError:
            pass
        try:
            if self.dev.is_kernel_driver_active(self.interface):
                self.dev.detach_kernel_driver(self.interface)
        except (NotImplementedError, usb.core.USBError, AttributeError):
            pass
        try:
            usb.util.claim_interface(self.dev, self.interface)
        except usb.core.USBError as exc:
            raise DfuError(f"无法占用 DFU 接口 {self.interface}：{exc}") from exc
        if self.mode == "bootloader":
            try:
                self.dev.set_interface_altsetting(interface=self.interface, alternate_setting=1)
            except usb.core.USBError as exc:
                try:
                    usb.util.release_interface(self.dev, self.interface)
                except usb.core.USBError:
                    pass
                raise DfuError(f"无法切换到 DfuSe alt 1：{exc}") from exc
        self.pointer = 0
        self.opened = True

    def close(self):
        if not self.opened:
            return
        try:
            usb.util.release_interface(self.dev, self.interface)
        except (usb.core.USBError, ValueError):
            pass
        try:
            usb.util.dispose_resources(self.dev)
        except (usb.core.USBError, ValueError):
            pass
        self.opened = False

    def _ctrl_out(self, request, value, data=b""):
        try:
            return self.dev.ctrl_transfer(
                BM_CLASS_OUT_IFACE, request, value, self.interface, data, timeout=self.timeout_ms
            )
        except usb.core.USBError as exc:
            raise DfuError(f"USB 控制传输失败（OUT {request}）：{exc}") from exc

    def _ctrl_in(self, request, value, length):
        try:
            data = self.dev.ctrl_transfer(
                BM_CLASS_IN_IFACE, request, value, self.interface, length, timeout=self.timeout_ms
            )
        except usb.core.USBError as exc:
            raise DfuError(f"USB 控制传输失败（IN {request}）：{exc}") from exc
        return bytes(data)

    def status(self) -> DfuStatus:
        raw = self._ctrl_in(DFU_GETSTATUS, 0, 6)
        if len(raw) < 6:
            raise DfuError(f"GETSTATUS 返回长度异常：{len(raw)}")
        return DfuStatus(
            status=raw[0],
            poll_ms=raw[1] | (raw[2] << 8) | (raw[3] << 16),
            state=raw[4],
            string_index=raw[5],
        )

    def wait_idle(self, timeout=8.0):
        deadline = time.monotonic() + timeout
        while True:
            if time.monotonic() > deadline:
                raise DfuError("等待 DFU 空闲超时")
            status = self.status()
            if status.status != 0 or status.state == STATE_DFU_ERROR:
                raise DfuError(
                    f"DFU 错误：{ERROR_NAMES.get(status.status, status.status)}，"
                    f"状态 {STATE_NAMES.get(status.state, status.state)}"
                )
            if status.state in (STATE_DFU_IDLE, STATE_DFU_DNLOAD_IDLE):
                return status
            time.sleep(max(0.001, min(status.poll_ms / 1000.0, 0.25)))

    def detach(self, timeout_ms=1000):
        """运行态 DFU_DETACH；设备在状态阶段完成后跳到 Bootloader。"""
        self._ctrl_out(DFU_DETACH, timeout_ms, b"")

    def _dfuse_command(self, command: int, address: int):
        if not (FLASH_BASE <= address < FLASH_END):
            raise DfuError(f"地址越界：0x{address:05X}")
        self._ctrl_out(DFU_DNLOAD, 0, bytes([command]) + struct.pack("<I", address))
        self.wait_idle()

    def set_address(self, address: int):
        if address % SECTOR:
            raise DfuError(f"SET_ADDRESS 必须 4 KB 对齐：0x{address:05X}")
        self._dfuse_command(DFUSE_SET_ADDRESS, address)
        self.pointer = address

    def erase_sector(self, address: int):
        if address % SECTOR:
            raise DfuError(f"ERASE 必须 4 KB 对齐：0x{address:05X}")
        self._dfuse_command(DFUSE_ERASE, address)

    def _block_number(self, address: int) -> int:
        offset = address - self.pointer
        if offset < 0 or offset % TRANSFER:
            raise DfuError(f"块地址不在当前 SET_ADDRESS 窗口内：0x{address:05X}")
        block = DFUSE_FIRST_BLOCK + offset // TRANSFER
        if block > 0xFFFF:
            raise DfuError(f"块编号越界：{block}")
        return block

    def write_block(self, address: int, data: bytes):
        if len(data) != TRANSFER:
            raise DfuError(f"写入块长度必须为 {TRANSFER}：{len(data)}")
        block = self._block_number(address)
        self._ctrl_out(DFU_DNLOAD, block, data)
        self.wait_idle()

    def read_block(self, address: int, length=TRANSFER) -> bytes:
        block = self._block_number(address)
        return self._ctrl_in(DFU_UPLOAD, block, length)

    def abort(self):
        self._ctrl_out(DFU_ABORT, 0, b"")

    def get_commands(self) -> bytes:
        data = self._ctrl_in(DFU_UPLOAD, 0, 3)
        self.abort()
        return data

    def leave(self, app_timeout=10.0) -> bool:
        """DfuSe Leave：SET_ADDRESS(0) -> 零长度 DNLOAD -> GETSTATUS 触发重启。"""
        status = self.status()
        if status.state == STATE_DFU_UPLOAD_IDLE:
            self.abort()
        if self.pointer:
            self.set_address(0)
        self._ctrl_out(DFU_DNLOAD, 0, b"")
        try:
            self.status()
        except DfuError:
            pass  # 设备在状态阶段后立即复位，IN 失败属于正常现象
        return wait_for_mode("runtime", app_timeout, self.port_key, required=False) is not None


def select_candidates(serial: Optional[str] = None) -> list[DfuDevice]:
    devices = DfuDevice.enumerate(serial)
    if not devices:
        raise DfuError("未发现 AirDAP（VID:PID = 1209:572D），请检查 USB 连接或设备角色")
    if serial:
        return devices
    ports = {device.port_key for device in devices}
    if len(ports) > 1:
        raise DfuError("发现多台 AirDAP，请用 --serial 指定目标")
    return devices


def open_first(devices: Sequence[DfuDevice]) -> DfuDevice:
    errors = []
    for device in devices:
        try:
            device.open()
            return device
        except DfuError as exc:
            errors.append(f"{device.label}：{exc}")
            device.close()
    raise DfuError("无法打开 DFU 接口：\n  " + "\n  ".join(errors))


def wait_for_mode(mode: str, timeout=8.0, port=None, required=True) -> Optional[DfuDevice]:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            devices = [device for device in DfuDevice.enumerate() if device.mode == mode]
        except DfuError:
            devices = []
        if port is None:
            if len(devices) == 1:
                return devices[0]
        else:
            exact = [device for device in devices if device.port_key == port]
            if exact:
                return exact[0]
            if len(devices) == 1 and not devices[0].has_port_numbers:
                return devices[0]
        time.sleep(0.2)
    if required:
        raise DfuError(f"等待 {mode} 设备超时")
    return None


def load_image(path) -> bytes:
    """读取 .bin 或带 DFU 后缀的 .dfu；后缀 CRC 不通过时直接拒绝。"""
    data = Path(path).read_bytes()
    if len(data) >= DFU_SUFFIX_SIZE and data[-8:-5] == b"UFD" and data[-5] == DFU_SUFFIX_SIZE:
        did, pid, vid, spec = struct.unpack("<HHHH", data[-16:-8])
        crc = struct.unpack("<I", data[-4:])[0]
        if vid != VID or pid != PID:
            raise DfuError(f"DFU 文件 VID/PID 不匹配：{vid:04X}:{pid:04X}")
        if crc != (zlib.crc32(data[:-4]) ^ 0xFFFFFFFF):
            raise DfuError("DFU 文件 CRC 校验失败")
        data = data[:-DFU_SUFFIX_SIZE]
    return data


def _segment(start: int, data: bytes) -> Segment:
    if not data:
        raise DfuError(f"空分区：0x{start:05X}")
    if start % SECTOR:
        raise DfuError(f"分区起点未 4 KB 对齐：0x{start:05X}")
    padding = (-len(data)) % SECTOR
    return Segment(start, data + b"\xff" * padding)


def build_segments(image: bytes, scope: str = "app") -> list[Segment]:
    if not image:
        raise DfuError("镜像为空")
    if len(image) > FLASH_END:
        raise DfuError(f"镜像超过 {FLASH_END:#X}：{len(image)} 字节")

    if scope == "full":
        if len(image) < BOOT_END:
            raise DfuError("全片镜像必须包含 0x0~0x2000 的 DFU，拒绝写入")
        return [_segment(FLASH_BASE, image)]

    if scope != "app":
        raise DfuError(f"未知写入范围：{scope}")

    # 应用区镜像必须是从 0x0 开始的 Flat 镜像（FullRole.bin / Dongle.bin），
    # 否则无法判断 Local/Host/Target 的地址。
    if len(image) <= HOST_BASE:
        raise DfuError("app 模式需要从 0x0 开始的 Flat 镜像（FullRole.bin / Dongle.bin）")

    segments = []
    first_end = min(len(image), BIND_BASE)
    if first_end > BOOT_END:
        segments.append(_segment(BOOT_END, image[BOOT_END:first_end]))
    if len(image) > BIND_END:
        segments.append(_segment(BIND_END, image[BIND_END:]))
    if not segments:
        raise DfuError("镜像里没有可写入应用区的数据")
    return segments


def _emit(progress: Optional[Callable[[dict], None]], stage, percent, message, done=0, total=0):
    if progress is None:
        return
    progress(
        {
            "stage": stage,
            "percent": max(0.0, min(100.0, percent)),
            "message": message,
            "done": done,
            "total": total,
        }
    )


def flash_image(
    image_path,
    scope="app",
    verify=True,
    serial=None,
    timeout=8.0,
    progress: Optional[Callable[[dict], None]] = None,
) -> FlashResult:
    started = time.monotonic()
    image = load_image(image_path)
    segments = build_segments(image, scope)
    total = sum(len(segment.data) for segment in segments)

    candidates = select_candidates(serial)
    device = open_first(candidates)
    port = device.port_key
    try:
        if device.mode == "runtime":
            _emit(progress, "detach", 0, "检测到运行态，请求进入 DFU")
            device.detach()
            device.close()
            device = wait_for_mode("bootloader", timeout, port)
            device.open()
        _emit(progress, "connect", 0, "已连接 DFU bootloader")

        written = 0
        for segment in segments:
            device.set_address(segment.start)
            for offset in range(0, len(segment.data), SECTOR):
                address = segment.start + offset
                chunk = segment.data[offset : offset + SECTOR]
                device.erase_sector(address)
                device.write_block(address, chunk)
                written += len(chunk)
                _emit(
                    progress,
                    "write",
                    85.0 * written / total,
                    f"擦除并写入 0x{address:05X}",
                    written,
                    total,
                )

        if verify:
            checked = 0
            for segment in segments:
                device.set_address(segment.start)
                # SET_ADDRESS 完成后设备停在 dfuDNLOAD_IDLE(5)，而 UPLOAD
                # 只接受 dfuIDLE(2)/dfuUPLOAD_IDLE(9)；ABORT 回 IDLE 且保留地址。
                device.abort()
                for offset in range(0, len(segment.data), SECTOR):
                    address = segment.start + offset
                    expected = segment.data[offset : offset + SECTOR]
                    actual = device.read_block(address, len(expected))
                    if actual != expected:
                        diff = next(
                            (
                                index
                                for index, (left, right) in enumerate(zip(actual, expected))
                                if left != right
                            ),
                            min(len(actual), len(expected)),
                        )
                        got = actual[diff] if diff < len(actual) else -1
                        raise DfuError(
                            f"回读校验失败 @0x{address + diff:05X}："
                            f"期望 {expected[diff]:02X}，读到 {got:02X}"
                        )
                    checked += len(expected)
                    _emit(
                        progress,
                        "verify",
                        85.0 + 15.0 * checked / total,
                        f"回读校验 0x{address:05X}",
                        checked,
                        total,
                    )
                device.abort()

        _emit(progress, "leave", 100, "请求设备重启")
        rebooted = device.leave(app_timeout=timeout)
    finally:
        device.close()

    return FlashResult(
        image=str(image_path),
        scope=scope,
        bytes_written=total,
        sectors=total // SECTOR,
        verified=bool(verify),
        rebooted=rebooted,
        elapsed=time.monotonic() - started,
    )


def reboot_device(serial=None, timeout=8.0, progress: Optional[Callable[[dict], None]] = None):
    candidates = select_candidates(serial)
    device = open_first(candidates)
    port = device.port_key
    try:
        if device.mode == "runtime":
            _emit(progress, "detach", 0, "检测到运行态，请求进入 DFU")
            device.detach()
            device.close()
            device = wait_for_mode("bootloader", timeout, port)
            device.open()
        _emit(progress, "leave", 100, "请求设备重启")
        device.leave(app_timeout=timeout)
    finally:
        device.close()
