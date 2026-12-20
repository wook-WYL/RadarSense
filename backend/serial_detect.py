"""Select the gimbal MCU serial port on Linux without touching any port.

MATLAB's v4.1 detector ranked Windows COM ports from PnP metadata.  On the
Raspberry Pi we combine udev/sysfs metadata with the project's own wiring
knowledge:

* only USB-serial style TTYs (``ttyUSB*`` / ``ttyACM*``) are candidates;
* ports already configured for the two LD2450 receivers are hard-excluded,
  using their resolved device nodes so both by-path/by-id symlinks work;
* optional ``port_hints`` can identify the MCU by vendor/product/serial text;
* one remaining physical adapter is selected automatically; multiple
  indistinguishable physical adapters are reported as ambiguous instead of
  guessing and writing to the wrong device.

Detection never opens a port and never sends a byte. Opening/probing an
unknown candidate could disturb an LD2450 sitting on another USB-UART.
"""
from __future__ import annotations

import glob
import os
import shutil
import subprocess
from pathlib import Path

_VIRTUAL = (
    "vmware", "virtualbox", "bluetooth", "eltima", "vsbc",
    "vspd", "com0com", "rfcomm",
)
_PHYSICAL_VIRTUAL_COM = ("stm32", "arduino", "esp32", "cdc", "acm")
_USB = (
    "usb", "ch340", "ch341", "cp210", "pl2303", "ft232", "ftdi",
    "silicon labs", "prolific", "arduino", "stm32", "esp32", "cdc", "acm",
)
_DRIVERS = {"usb", "usbserial", "cdc_acm", "ch341", "cp210x", "pl2303", "ftdi_sio"}


def _read_text(path: Path) -> str:
    try:
        return path.read_text(errors="replace").strip()
    except OSError:
        return ""


def _udev_properties(device: str) -> dict:
    """Return ID_* properties from udevadm, or {} when unavailable."""
    exe = shutil.which("udevadm")
    if not exe:
        return {}
    try:
        out = subprocess.run(
            [exe, "info", "--query=property", "--name", device],
            capture_output=True, text=True, timeout=2, check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return {}
    props = {}
    if out.returncode != 0:
        return props
    for line in out.stdout.splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            props[key] = value.strip()
    return props


def _sysfs_properties(device: str) -> dict:
    """Fallback for systems without udevadm: read USB attributes from sysfs."""
    name = os.path.basename(device)
    node = Path("/sys/class/tty") / name
    try:
        actual = (node / "device").resolve(strict=True)
    except OSError:
        return {}
    for path in (actual, *actual.parents):
        vid = _read_text(path / "idVendor")
        if not vid:
            continue
        return {
            "ID_BUS": "usb",
            "ID_VENDOR_ID": vid,
            "ID_MODEL_ID": _read_text(path / "idProduct"),
            "ID_VENDOR": _read_text(path / "manufacturer"),
            "ID_MODEL": _read_text(path / "product"),
            "ID_SERIAL_SHORT": _read_text(path / "serial"),
            "ID_USB_DRIVER": _read_text(path / "uevent").partition("DRIVER=")[2].splitlines()[0]
            if "DRIVER=" in _read_text(path / "uevent") else "",
        }
    return {}


def _linux_usb_tty_devices() -> list[str]:
    devices = set()
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*"):
        for path in glob.glob(pattern):
            if os.path.exists(path):
                devices.add(os.path.realpath(path))
    # A by-id link may still exist where the direct glob did not (unlikely,
    # but cheap to cover). Only USB-style names are accepted.
    for link in glob.glob("/dev/serial/by-id/*"):
        target = os.path.realpath(link)
        if os.path.basename(target).startswith(("ttyUSB", "ttyACM")):
            devices.add(target)
    return sorted(devices)


def _symlink_maps() -> tuple[dict, dict]:
    by_id = {}
    for link in sorted(glob.glob("/dev/serial/by-id/*")):
        by_id.setdefault(os.path.realpath(link), link)
    by_path = {}
    for link in sorted(glob.glob("/dev/serial/by-path/*")):
        by_path.setdefault(os.path.realpath(link), []).append(link)
    return by_id, by_path


def _make_candidate(device: str, by_id: str | None, by_paths: list[str]) -> dict:
    props = _udev_properties(device) or _sysfs_properties(device)
    name = os.path.basename(device)
    return {
        "device": device,
        "by_id": by_id,
        "by_path": by_paths,
        "vendor_id": props.get("ID_VENDOR_ID") or "",
        "product_id": props.get("ID_MODEL_ID") or "",
        "manufacturer": props.get("ID_VENDOR_FROM_DATABASE") or props.get("ID_VENDOR") or "",
        "product": props.get("ID_MODEL_FROM_DATABASE") or props.get("ID_MODEL") or "",
        "serial": props.get("ID_SERIAL_SHORT") or props.get("ID_SERIAL") or "",
        "driver": props.get("ID_USB_DRIVER") or "",
        "bus": props.get("ID_BUS") or ("usb" if name.startswith(("ttyUSB", "ttyACM")) else ""),
        "has_udev_metadata": bool(props),
    }


def _hint_match(candidate: dict, hints: list[str]) -> list[str]:
    text = " ".join(str(candidate.get(k) or "") for k in (
        "device", "by_id", "by_path", "vendor_id", "product_id",
        "manufacturer", "product", "serial", "driver",
    )).lower()
    return [hint for hint in hints if hint.lower() in text]


def rank_serial_ports(candidates: list[dict], exclude_ports=(), hints=()) -> dict:
    """Rank discovered candidates and select only when reasonably unambiguous.

    Pure function: callers may pass synthetic candidates in unit tests.
    """
    excluded = {os.path.realpath(str(p)) for p in exclude_ports if p}
    hints = [str(h).strip() for h in (hints or []) if str(h).strip()]
    details = []
    for raw in candidates:
        c = dict(raw)
        device = os.path.realpath(str(c["device"]))
        c["device"] = device
        aliases = [device]
        if c.get("by_id"):
            aliases.append(str(c["by_id"]))
        aliases.extend(str(p) for p in (c.get("by_path") or []))
        is_excluded = any(os.path.realpath(a) in excluded or a in excluded for a in aliases)
        text = " ".join(str(v or "") for v in (
            c.get("device"), c.get("by_id"), c.get("product"), c.get("manufacturer"),
            c.get("driver"), c.get("product_id"), c.get("vendor_id"),
        )).lower()
        is_virtual = bool(c.get("virtual")) or any(k in text for k in _VIRTUAL)
        # "STM32 Virtual COM Port" is a physical USB CDC device, not a ghost port.
        if "virtual" in text and not any(k in text for k in _PHYSICAL_VIRTUAL_COM):
            is_virtual = True
        is_usb = (
            not is_virtual and (
                str(c.get("bus", "")).lower() == "usb"
                or os.path.basename(device).startswith(("ttyUSB", "ttyACM"))
                or str(c.get("driver", "")).lower() in _DRIVERS
                or any(k in text for k in _USB)
            )
        )
        matched = [] if is_excluded else _hint_match(c, hints)
        if is_virtual:
            classification, base, reason = "virtual", 10, "虚拟/蓝牙/回环类串口，降权"
        elif is_usb:
            classification, base, reason = "usb", 100, "USB 转串口/物理硬件适配器"
        elif c.get("product") or c.get("manufacturer"):
            classification, base, reason = "system", 60, "有描述的串口，未识别为 USB 适配器"
        else:
            classification, base, reason = "unknown", 60, "系统未提供足够的 USB 描述信息"
        acm_bonus = 2 if (not is_virtual and (
            os.path.basename(device).startswith("ttyACM")
            or str(c.get("driver", "")).lower() == "cdc_acm"
        )) else 0
        stable_bonus = 1 if c.get("by_id") else 0
        score = base + acm_bonus + stable_bonus + (40 if matched else 0)
        preferred = str(c.get("by_id") or device)
        if is_excluded:
            reason = "已配置为 LD2450 雷达端口，自动排除"
        if matched:
            reason += f"；命中 port_hints: {', '.join(matched)}"
        details.append({
            "port": preferred, "device": device, "by_id": c.get("by_id"),
            "by_path": c.get("by_path") or [], "score": score,
            "classification": classification, "eligible": not is_excluded,
            "excluded": is_excluded, "hint_matched": matched,
            "vendor_id": c.get("vendor_id") or "", "product_id": c.get("product_id") or "",
            "manufacturer": c.get("manufacturer") or "", "product": c.get("product") or "",
            "serial": c.get("serial") or "", "driver": c.get("driver") or "",
            "reason": reason,
        })
    # Sort eligible first, then score high-to-low, then natural numeric port order
    # descending (ttyUSB10 before ttyUSB2) as a deterministic tie-breaker.
    def natural_key(d):
        import re
        nums = [int(x) for x in re.findall(r"\d+", d["device"])] or [0]
        return (-int(d["eligible"]), -d["score"], [-n for n in nums], d["device"])
    details.sort(key=natural_key)
    eligible = [d for d in details if d["eligible"]]
    hint_matches = [d for d in eligible if d["hint_matched"]]
    physical = [d for d in eligible if d["classification"] == "usb"]
    chosen = None
    confidence = "none"
    if len(hint_matches) == 1:
        chosen, confidence = hint_matches[0], "hint"
    elif len(hint_matches) > 1:
        reason = "多个串口命中 port_hints，无法唯一确定下位机；请提供更精确的 hint 或显式 port"
    elif len(physical) == 1:
        chosen, confidence = physical[0], "single_usb"
    elif len(physical) > 1:
        reason = "存在多个 USB 串口候选，元数据不足以区分下位机；请配置 port_hints 或显式 port"
    else:
        nonvirtual = [d for d in eligible if d["classification"] != "virtual"]
        if len(nonvirtual) == 1:
            chosen, confidence = nonvirtual[0], "single_nonvirtual"
        else:
            reason = ("没有可用的 USB 串口候选" if not nonvirtual
                      else "存在多个无法区分的串口候选；请配置 gimbal.port")
    if chosen is None:
        status = "ambiguous" if eligible else "none"
        selected = None
        selected_device = None
        note = reason
    else:
        status = "selected"
        selected = chosen["port"]
        selected_device = chosen["device"]
        note = f"自动选用 {selected}（{chosen['classification']}，score={chosen['score']}，{confidence}）"
    return {
        "status": status, "selected": selected, "selected_device": selected_device,
        "confidence": confidence, "details": details,
        "ports": [d["port"] for d in eligible],
        "excluded_ports": [d["device"] for d in details if d["excluded"]],
        "hints": hints, "method": "linux-usb-serial-udev-sysfs", "note": note,
    }


def discover_serial_ports(exclude_ports=(), hints=()) -> dict:
    """Inspect the current Linux USB-serial devices and rank them."""
    by_id, by_path = _symlink_maps()
    candidates = [
        _make_candidate(device, by_id.get(device), by_path.get(device, []))
        for device in _linux_usb_tty_devices()
    ]
    result = rank_serial_ports(candidates, exclude_ports=exclude_ports, hints=hints)
    if not result["details"]:
        result["note"] = "未发现 /dev/ttyUSB* 或 /dev/ttyACM*；请检查 USB 转串口连接和驱动，或在 gimbal.port 显式指定端口"
    return result
