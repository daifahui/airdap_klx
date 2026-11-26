#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""AirDAP USB DFU 升级 CLI。

用法：
    dfu_cli.py list
    dfu_cli.py info [--serial UID]
    dfu_cli.py flash FullRole.bin [--scope app|full] [--no-verify] [--serial UID]
    dfu_cli.py reboot [--serial UID]

默认 scope=app：保留 0x0~0x2000 的 bootloader 和 0x1E000~0x20000 的绑定记录。
full 会写入 0x0 起的整片镜像，包含 bootloader 本身。
"""
import argparse
import sys
import time

import dfu_core


class Reporter:
    def __init__(self):
        self.last_stage = None
        self.last_percent = -10.0
        self.started = time.monotonic()

    def __call__(self, event):
        stage = event["stage"]
        percent = event["percent"]
        if stage != self.last_stage or percent >= self.last_percent + 10 or percent >= 100:
            elapsed = time.monotonic() - self.started
            print(f"[{elapsed:6.1f}s] {event['message']:<32} {percent:5.1f}%")
            self.last_stage = stage
            self.last_percent = percent


def cmd_list(args):
    try:
        devices = dfu_core.DfuDevice.enumerate()
    except dfu_core.DfuError as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1
    if not devices:
        print("未发现 AirDAP（VID:PID = 1209:572D）")
        return 1
    print(f"{'序号':<5}{'模式':<12}{'总线:地址':<12}{'接口':<6}{'序列号':<18}产品")
    for index, device in enumerate(devices):
        bus = getattr(device.dev, "bus", 0)
        address = getattr(device.dev, "address", 0)
        print(
            f"[{index}]  {device.mode:<10}  {bus:03d}:{address:03d}      "
            f"{device.interface:<4}  {device.serial or '-':<16}  {device.product or '-'}"
        )
    return 0


def cmd_info(args):
    device = dfu_core.open_first(dfu_core.select_candidates(args.serial))
    try:
        status = device.status()
        print(f"设备:   {device.label}")
        print(f"模式:   {device.mode}")
        print(f"状态:   {dfu_core.STATE_NAMES.get(status.state, status.state)}")
        print(f"错误:   {dfu_core.ERROR_NAMES.get(status.status, status.status)}")
        print(f"轮询:   {status.poll_ms} ms")
        if device.mode == "bootloader":
            commands = device.get_commands()
            print("DfuSe:  " + " ".join(f"0x{value:02X}" for value in commands))
    finally:
        device.close()
    return 0


def cmd_flash(args):
    reporter = Reporter()
    result = dfu_core.flash_image(
        args.image,
        scope=args.scope,
        verify=not args.no_verify,
        serial=args.serial,
        timeout=args.timeout,
        progress=reporter,
    )
    print()
    print(f"镜像:   {result.image}")
    print(f"范围:   {result.scope}")
    print(f"写入:   {result.bytes_written:,} 字节 / {result.sectors} 个扇区")
    print(f"校验:   {'通过' if result.verified else '未执行'}")
    print(f"重启:   {'成功' if result.rebooted else '等待超时，请确认设备是否已恢复'}")
    print(f"耗时:   {result.elapsed:.1f} 秒")
    return 0


def cmd_reboot(args):
    dfu_core.reboot_device(args.serial, timeout=args.timeout, progress=Reporter())
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description="AirDAP USB DFU 升级工具")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("list", help="列出当前 AirDAP 设备").set_defaults(func=cmd_list)

    info = sub.add_parser("info", help="查看 DFU 状态")
    info.add_argument("--serial", help="按 USB 序列号选择设备")
    info.set_defaults(func=cmd_info)

    flash = sub.add_parser("flash", help="写入固件")
    flash.add_argument("image", help="FullRole.bin / FullRole.dfu / Dongle.bin")
    flash.add_argument(
        "--scope",
        choices=("app", "full"),
        default="app",
        help="app=保留 bootloader 和绑定记录（默认）；full=写入整片镜像",
    )
    flash.add_argument("--no-verify", action="store_true", help="跳过回读校验")
    flash.add_argument("--serial", help="按 USB 序列号选择设备")
    flash.add_argument("--timeout", type=float, default=8.0, help="切换/重启等待秒数（默认 8）")
    flash.set_defaults(func=cmd_flash)

    reboot = sub.add_parser("reboot", help="让设备复位")
    reboot.add_argument("--serial", help="按 USB 序列号选择设备")
    reboot.add_argument("--timeout", type=float, default=8.0, help="切换/重启等待秒数（默认 8）")
    reboot.set_defaults(func=cmd_reboot)

    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        return args.func(args)
    except dfu_core.DfuError as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n已取消：设备可能停在 bootloader，重新插拔即可恢复", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
