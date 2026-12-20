"""
Đọc tay cầm cho robot7 trên Windows, KHÔNG cần cài thêm thư viện.

Hỗ trợ 2 loại:
  1. Xbox thật (XInput)                       -> trục LX/LY/RX/RY, nút A/B/X/Y...
  2. Gamepad HID thường (ESP32-S3 USB-OTG...) -> qua winmm joyGetPosEx,
     trục X/Y/Z/R/U/V, nút B1..B32.

Tự dò: XInput trước, không có thì sang HID. Trục HID được tự "căn giữa"
(đo 10 mẫu lúc khởi động) nên tay cầm bị lệch điểm giữa vẫn dùng được.

Cung cấp:
  - open_pad()            : mở tay cầm phù hợp (hoặc None)
  - load_config/save_config/apply: lưu mapping đã calib ra xbox_config.json
  - XboxMapper            : biến trạng thái tay cầm -> lệnh robot
"""
import ctypes
import json
import os
import time
from ctypes import wintypes

import numpy as np

import os as _os
CONFIG_PATH = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "xbox_config.json")

XINPUT_AXES = ("LX", "LY", "RX", "RY", "LT", "RT")
HID_AXES = ("X", "Y", "Z", "R", "U", "V")
RAW_AXES = tuple(f"A{i}" for i in range(12))
AXES = XINPUT_AXES + HID_AXES + RAW_AXES

DEFAULT_CONFIG = {
    "version": 3,
    "axes": {
        "vx": {"axis": "LY", "sign": 1.0},       # XInput: đẩy lên = tiến
        "yaw": {"axis": "LX", "sign": -1.0},     # sang phải = rẽ phải (yaw âm)
        "h": {"axis": "RY", "sign": 1.0},        # đẩy lên = nâng cao
        "roll": {"axis": "RX", "sign": 1.0},     # sang phải = nghiêng phải
    },
    "buttons": {"jump": "A", "stop": "B",
                "sens_up": "RB", "sens_down": "LB", "sens_cycle": "DUP"},
    # độ nhạy - chỉnh trực tiếp bằng tay cầm trong lúc chạy
    "settings": {"vx_gain": 1.0, "yaw_gain": 1.0, "jump_power": 0.62},
}

SETTING_RANGES = {"vx_gain": (0.3, 1.5, 0.1), "yaw_gain": (0.3, 1.5, 0.1),
                  "jump_power": (0.50, 0.70, 0.02)}
SETTING_LABELS = {"vx_gain": "TIẾN/LÙI", "yaw_gain": "XOAY", "jump_power": "NHẢY"}
SETTING_ORDER = ("vx_gain", "yaw_gain", "jump_power")


def get_settings(cfg):
    st = cfg.setdefault("settings", {})
    for k, (lo, hi, _step) in SETTING_RANGES.items():
        st[k] = float(np.clip(st.get(k, DEFAULT_CONFIG["settings"][k]), lo, hi))
    return st


def adjust_setting(cfg, name, direction):
    st = get_settings(cfg)
    lo, hi, step = SETTING_RANGES[name]
    st[name] = float(np.clip(st[name] + direction * step, lo, hi))
    return st[name]




# ---------------------------------------------------- HID report descriptor
USAGE_AXIS_NAMES = {0x30: "X", 0x31: "Y", 0x32: "Z", 0x33: "Rx",
                    0x34: "Ry", 0x35: "Rz", 0x36: "Slider", 0x37: "Dial"}


def parse_report_descriptor(desc):
    """Đọc HID report descriptor -> {report_id, axes[(tên, byte)], hat_byte, btn_byte, nbtn}."""
    i, n = 0, len(desc)
    usage_page, pending = 0, []
    size, count, report_bytes = 8, 1, 0
    report_id = 0
    axes, hat_byte, btn_byte, nbtn = [], None, None, 0
    while i < n:
        b = desc[i]
        bs = b & 0x03
        if bs == 3:
            bs = 4
        btype = (b >> 2) & 0x03
        tag = b >> 4
        i += 1
        val = 0
        for k in range(bs):
            if i + k < n:
                val |= desc[i + k] << (8 * k)
        i += bs
        if btype == 1:                       # Global
            if tag == 0x0:
                usage_page = val
            elif tag == 0x7:
                size = val
            elif tag == 0x8:
                report_id = val
                report_bytes = 0
            elif tag == 0x9:
                count = val
        elif btype == 2:                     # Local
            if tag == 0x0:                   # Usage
                pending.append((usage_page, val))
        elif btype == 0 and tag == 0x8:      # Main: Input
            field_bytes = (size * count + 7) // 8
            if len(pending) >= count and all(up == 0x01 for up, _ in pending[:count]):
                per = max(1, (size + 7) // 8)
                for up, u in pending[:count]:
                    if u in USAGE_AXIS_NAMES:
                        axes.append((USAGE_AXIS_NAMES[u], report_bytes))
                    elif u == 0x39:
                        hat_byte = report_bytes
                    report_bytes += per
            else:
                up0 = pending[0][0] if pending else usage_page
                if up0 == 0x09 and btn_byte is None:
                    btn_byte = report_bytes
                    nbtn = count
                report_bytes += field_bytes
            pending = []
        elif btype == 0:
            pending = []
    off = 1 if report_id else 0
    return {"report_id": report_id,
            "axes": [(nm, off + b) for nm, b in axes],
            "hat_byte": None if hat_byte is None else off + hat_byte,
            "btn_byte": None if btn_byte is None else off + btn_byte,
            "nbtn": nbtn}


# ------------------------------------------------------------------ XInput
class XINPUT_GAMEPAD(ctypes.Structure):
    _fields_ = [
        ("wButtons", wintypes.WORD),
        ("bLeftTrigger", ctypes.c_ubyte),
        ("bRightTrigger", ctypes.c_ubyte),
        ("sThumbLX", ctypes.c_short),
        ("sThumbLY", ctypes.c_short),
        ("sThumbRX", ctypes.c_short),
        ("sThumbRY", ctypes.c_short),
    ]


class XINPUT_STATE(ctypes.Structure):
    _fields_ = [("dwPacketNumber", wintypes.DWORD), ("Gamepad", XINPUT_GAMEPAD)]


BUTTON_BITS = {
    0x1000: "A", 0x2000: "B", 0x4000: "X", 0x8000: "Y",
    0x0100: "LB", 0x0200: "RB", 0x0040: "LS", 0x0080: "RS",
    0x0010: "START", 0x0020: "BACK",
    0x0001: "DUP", 0x0002: "DDOWN", 0x0004: "DLEFT", 0x0008: "DRIGHT",
}


class XboxController:
    """Tay cầm Xbox / XInput."""

    def __init__(self, deadzone=0.12):
        self.dll = None
        for name in ("XInput1_4.dll", "XInput1_3.dll", "XInput9_1_0.dll"):
            try:
                self.dll = ctypes.WinDLL(name)
                break
            except OSError:
                continue
        self.dz = deadzone
        self.index = None
        if self.dll is not None:
            self.dll.XInputGetState.argtypes = [wintypes.DWORD, ctypes.POINTER(XINPUT_STATE)]
            self.dll.XInputGetState.restype = wintypes.DWORD
            for i in range(4):
                if self._ok(i):
                    self.index = i
                    break

    def _ok(self, i):
        st = XINPUT_STATE()
        return self.dll.XInputGetState(i, ctypes.byref(st)) == 0

    @property
    def connected(self):
        return self.dll is not None and self.index is not None

    @property
    def kind(self):
        return "XInput"

    def poll(self):
        axes = {a: 0.0 for a in XINPUT_AXES}
        buttons = set()
        if not self.connected:
            return axes, buttons
        st = XINPUT_STATE()
        if self.dll.XInputGetState(self.index, ctypes.byref(st)) != 0:
            self.index = None
            return axes, buttons
        g = st.Gamepad
        for k, v in (("LX", g.sThumbLX), ("LY", g.sThumbLY),
                     ("RX", g.sThumbRX), ("RY", g.sThumbRY)):
            x = float(v) / 32767.0
            axes[k] = 0.0 if abs(x) < self.dz else float(np.clip(x, -1.0, 1.0))
        axes["LT"] = g.bLeftTrigger / 255.0
        axes["RT"] = g.bRightTrigger / 255.0
        for bit, name in BUTTON_BITS.items():
            if g.wButtons & bit:
                buttons.add(name)
        return axes, buttons


# ------------------------------------------------------------------ HID (winmm)
class JOYINFOEX(ctypes.Structure):
    _fields_ = [("dwSize", wintypes.DWORD), ("dwFlags", wintypes.DWORD),
                ("dwXpos", wintypes.DWORD), ("dwYpos", wintypes.DWORD),
                ("dwZpos", wintypes.DWORD), ("dwRpos", wintypes.DWORD),
                ("dwUpos", wintypes.DWORD), ("dwVpos", wintypes.DWORD),
                ("dwButtons", wintypes.DWORD), ("dwButtonNumber", wintypes.DWORD),
                ("dwPOV", wintypes.DWORD), ("dwReserved1", wintypes.DWORD),
                ("dwReserved2", wintypes.DWORD)]


class HIDPad:
    """Gamepad HID thường (ESP32-S3 USB-OTG, tay cầm generic...) qua winmm."""

    ALL = 0xFF

    def __init__(self, index=None, deadzone=0.12, center_samples=12):
        self.dz = deadzone
        self.index = None
        try:
            self.winmm = ctypes.WinDLL("winmm")
        except OSError:
            self.winmm = None
        if self.winmm is not None:
            n = int(self.winmm.joyGetNumDevs())
            cand = [index] if index is not None else list(range(min(n, 16)))
            for i in cand:
                if self._ok(i):
                    self.index = i
                    break
        self.center = {a: 32767.0 for a in HID_AXES}
        self.scales = {a: 32767.0 for a in HID_AXES}   # biên độ thực của từng trục
        self.last_raw = {a: 32767 for a in HID_AXES}
        if self.connected:
            self._recenter(center_samples)

    def set_scales(self, scales):
        for k, v in (scales or {}).items():
            if k in self.scales and v:
                self.scales[k] = float(v)

    def _ok(self, i):
        ji = JOYINFOEX()
        ji.dwSize = ctypes.sizeof(JOYINFOEX)
        ji.dwFlags = self.ALL
        return self.winmm.joyGetPosEx(i, ctypes.byref(ji)) == 0

    def _raw(self):
        ji = JOYINFOEX()
        ji.dwSize = ctypes.sizeof(JOYINFOEX)
        ji.dwFlags = self.ALL
        if self.winmm.joyGetPosEx(self.index, ctypes.byref(ji)) != 0:
            self.index = None
            return None
        return ji

    def _recenter(self, samples):
        acc = {a: [] for a in HID_AXES}
        for _ in range(max(1, samples)):
            ji = self._raw()
            if ji is None:
                return
            for k, v in (("X", ji.dwXpos), ("Y", ji.dwYpos), ("Z", ji.dwZpos),
                         ("R", ji.dwRpos), ("U", ji.dwUpos), ("V", ji.dwVpos)):
                acc[k].append(float(v))
                self.last_raw[k] = int(v)
            time.sleep(0.01)
        for k in HID_AXES:
            if acc[k]:
                self.center[k] = float(np.median(acc[k]))

    def recenter(self):
        """Gọi khi cần căn lại điểm giữa (tay cầm bị trôi)."""
        self._recenter(15)

    @property
    def connected(self):
        return self.winmm is not None and self.index is not None

    @property
    def kind(self):
        return "HID"

    def poll(self):
        axes = {a: 0.0 for a in HID_AXES}
        buttons = set()
        if not self.connected:
            return axes, buttons
        ji = self._raw()
        if ji is None:
            return axes, buttons
        for k, v in (("X", ji.dwXpos), ("Y", ji.dwYpos), ("Z", ji.dwZpos),
                     ("R", ji.dwRpos), ("U", ji.dwUpos), ("V", ji.dwVpos)):
            self.last_raw[k] = int(v)
            x = (float(v) - self.center[k]) / max(self.scales[k], 1.0)
            axes[k] = 0.0 if abs(x) < self.dz else float(np.clip(x, -1.0, 1.0))
        b = int(ji.dwButtons)
        for i in range(32):
            if b & (1 << i):
                buttons.add(f"B{i + 1}")
        return axes, buttons



# ------------------------------------------------------------ RAW HID (hidapi)
class RawPad:
    """Gamepad HID tự chế (ESP32...) đọc báo cáo thô qua hidapi.

    Không cần biết report descriptor: coi mỗi byte của báo cáo là một "trục" A0..A11,
    mỗi bit là một nút B<byte>.<bit>. Phần calib sẽ học byte nào ứng với chức năng nào.
    """

    def __init__(self, product="ESP32", vid=None, pid=None, deadzone=0.08):
        self.deadzone = deadzone
        self.dev = None
        self.report = None
        self.index = None
        self.centers = {}
        self.scales = {}
        self.button_bits = {}
        self.layout = None
        self.axis_set = set()
        self.axis_names = {}
        self.btn_bytes = set()
        try:
            import hid  # hidapi
        except Exception:
            import hid as _h  # noqa
            hid = _h
        try:
            for d in hid.enumerate():
                ps = (d.get("product_string") or "").strip()
                match = (vid is not None and d["vendor_id"] == vid and d["pid"] == pid) or \
                        (product and product.lower() in ps.lower())
                if match:
                    self.dev = hid.device()
                    self.dev.open_path(d["path"])
                    self.dev.set_nonblocking(1)
                    self.index = 0
                    self.name = ps or f"{d['vendor_id']:04X}:{d['product_id']:04X}"
                    try:
                        self.layout = parse_report_descriptor(self.dev.get_report_descriptor())
                    except Exception:
                        self.layout = None
                    break
        except Exception:
            self.dev = None
        self._apply_layout()

    def _apply_layout(self):
        lay = self.layout
        if not lay or not lay.get("axes"):
            self.axis_set = set(range(1, 12))
            self.axis_names = {b: f"A{b}" for b in range(1, 12)}
            self.btn_bytes = set(range(8, 12))
            return
        self.axis_set = {b for _, b in lay["axes"]}
        self.axis_names = {b: nm for nm, b in lay["axes"]}
        self.btn_bytes = set()
        if lay.get("btn_byte") is not None:
            nb = max(1, (lay["nbtn"] + 7) // 8)
            self.btn_bytes = set(range(lay["btn_byte"], lay["btn_byte"] + nb))

    @property
    def connected(self):
        return self.dev is not None

    @property
    def kind(self):
        return "RAW"

    def load_layout(self, cfg):
        """Nạp center/scale của từng byte + vị trí bit của nút từ config đã calib."""
        self.centers, self.scales, self.button_bits = {}, {}, {}
        cfg = cfg or {}
        for _func, m in (cfg.get("axes") or {}).items():
            ax = str(m.get("axis", ""))
            if ax.startswith("A") and ax[1:].isdigit():
                self.centers[ax] = float(m.get("center", 128))
                self.scales[ax] = float(m.get("scale", 64))
        for _func, nm in (cfg.get("buttons") or {}).items():
            if isinstance(nm, str) and nm.startswith("B") and "." in nm:
                b, bit = nm[1:].split(".")
                self.button_bits[nm] = (int(b), int(bit))

    def poll_report(self):
        if self.dev is None:
            return None
        latest = None
        for _ in range(16):
            d = self.dev.read(64, 0)
            if not d:
                break
            latest = list(d)
        if latest:
            self.report = latest
        return self.report

    def recenter(self, samples=12):
        pass

    def poll(self):
        rep = self.poll_report() or self.report
        axes = {a: 0.0 for a in RAW_AXES}
        buttons = set()
        if not rep:
            return axes, buttons
        for i in range(min(12, len(rep))):
            if i not in self.axis_set:
                continue
            name = f"A{i}"
            raw = rep[i] - 256 if rep[i] > 127 else rep[i]     # descriptor: int8 -127..127
            if name not in self.centers or name not in self.scales:
                axes[name] = 0.0
                continue
            c, sc = self.centers[name], self.scales[name]
            v = (float(raw) - c) / max(sc, 1.0)
            axes[name] = 0.0 if abs(v) < self.deadzone else float(np.clip(v, -1.0, 1.0))
        for name, (b, bit) in self.button_bits.items():
            if b < len(rep) and (rep[b] >> bit) & 1:
                buttons.add(name)
        return axes, buttons


def open_pad(deadzone=0.08, cfg=None, prefer_raw=True):
    """Mở tay cầm: RAW (ESP32) -> Xbox -> HID cũ -> None."""
    if prefer_raw:
        raw = RawPad(deadzone=deadzone)
        if raw.connected:
            raw.load_layout(cfg)
            return raw
    pad = XboxController(deadzone=deadzone)
    if pad.connected:
        return pad
    pad = HIDPad(deadzone=deadzone)
    if pad.connected:
        if cfg:
            pad.set_scales(cfg.get("axis_scales"))
        return pad
    return None


def _old_open_pad_disabled(deadzone=0.08, cfg=None):
    """Mở tay cầm: ưu tiên Xbox (XInput), sau đó tới HID (ESP32...)."""
    pad = XboxController(deadzone=deadzone)
    if pad.connected:
        return pad
    pad = HIDPad(deadzone=deadzone)
    if pad.connected:
        if cfg:
            pad.set_scales(cfg.get("axis_scales"))
        return pad
    return None


# ---------------------------------------------------------------- config
def load_config(path=CONFIG_PATH):
    if os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                cfg = json.load(f)
            if "axes" in cfg and "buttons" in cfg:
                return cfg
        except Exception:
            pass
    return json.loads(json.dumps(DEFAULT_CONFIG))


def save_config(cfg, path=CONFIG_PATH):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)


# ---------------------------------------------------------------- mapping
class XboxMapper:
    """Biến trạng thái tay cầm thành lệnh robot (có deadzone + kẹp biên)."""

    def __init__(self, cfg=None, vx_max=0.45, yaw_max=0.60, deadzone=0.12):
        self.cfg = cfg or load_config()
        self.vx_max = vx_max
        self.yaw_max = yaw_max
        self.dz = deadzone
        self.prev_buttons = set()

    def _axis(self, name, axes):
        m = self.cfg["axes"].get(name)
        if not m:
            return 0.0
        v = float(axes.get(m["axis"], 0.0)) * float(m.get("sign", 1.0))
        if abs(v) < self.dz:
            return 0.0
        return float(np.clip(v, -1.0, 1.0))

    def pot_gains(self, raw):
        """Đọc 2 biến trở -> (vx_gain, yaw_gain). None nếu chưa calib."""
        pots = (self.cfg or {}).get("pots") or {}
        out = []
        for key in ("vx", "yaw"):
            m = pots.get(key)
            if not m or raw is None:
                out.append(None)
                continue
            b = int(m.get("byte", -1))
            lo, hi = float(m.get("min", 0)), float(m.get("max", 255))
            if b < 0 or b >= len(raw) or hi - lo < 8:
                out.append(None)
                continue
            t = (float(raw[b]) - lo) / (hi - lo)
            out.append(0.3 + 1.2 * float(np.clip(t, 0.0, 1.0)))
        return out

    def update(self, axes, buttons, raw=None):
        st = dict(get_settings(self.cfg))
        g_vx, g_yaw = self.pot_gains(raw)
        if g_vx is not None:
            st["vx_gain"] = g_vx
        if g_yaw is not None:
            st["yaw_gain"] = g_yaw
        vx = self._axis("vx", axes) * self.vx_max * st["vx_gain"]
        yaw = self._axis("yaw", axes) * self.yaw_max * st["yaw_gain"]
        h = 0.5 + 0.5 * self._axis("h", axes)
        roll = self._axis("roll", axes)
        pressed = set(buttons) - self.prev_buttons
        self.prev_buttons = set(buttons)
        b = self.cfg["buttons"]
        return {"vx": float(np.clip(vx, -self.vx_max * 1.5, self.vx_max * 1.5)),
                "yaw": float(np.clip(yaw, -self.yaw_max * 1.5, self.yaw_max * 1.5)),
                "h": float(np.clip(h, 0.0, 1.0)),
                "roll": float(np.clip(roll, -1.0, 1.0)),
                "jump": b.get("jump") in pressed,
                "stop": b.get("stop") in pressed,
                "vx_up": b.get("vx_sens_up") in pressed,
                "vx_down": b.get("vx_sens_down") in pressed,
                "yaw_up": b.get("yaw_sens_up") in pressed,
                "yaw_down": b.get("yaw_sens_down") in pressed,
                "sens_up": b.get("sens_up") in pressed,
                "sens_down": b.get("sens_down") in pressed,
                "sens_cycle": b.get("sens_cycle") in pressed}


# ---------------------------------------------------------------- chẩn đoán
def _diag(seconds=8.0):
    import time as _t
    print("=== CHAN DOAN TAY CAM ===")
    xp = XboxController()
    print(f"XInput: {'co' if xp.connected else 'khong thay'}")
    hp = HIDPad(deadzone=0.0)
    print(f"HID   : {'co, index ' + str(hp.index) if hp.connected else 'khong thay'}")
    if not hp.connected:
        print("-> Khong thay thiet bi nao. Kiem tra: cam day USB / bat tay cam / "
              "Device Manager > Universal Serial Bus devices > ESP32_S3_USB_OTG")
        return
    print(f"center: { {k: int(v) for k, v in hp.center.items()} }")
    print("Hay DAY CAN va BAM NUT trong 8 giay (Ctrl+C de dung)...")
    t0 = _t.time()
    last = time.time()
    while _t.time() - t0 < seconds:
        ax, bt = hp.poll()
        raw = hp.last_raw
        if _t.time() - last > 0.25:
            last = _t.time()
            print(f"\r raw X={raw['X']:5d} Y={raw['Y']:5d} Z={raw['Z']:5d} R={raw['R']:5d} "
                  f"U={raw['U']:5d} V={raw['V']:5d} | chuan hoa "
                  f"X={ax['X']:+.2f} Y={ax['Y']:+.2f} Z={ax['Z']:+.2f} R={ax['R']:+.2f} "
                  f"| nut={sorted(bt)}      ", end="")
        _t.sleep(0.02)
    print()


if __name__ == "__main__":
    import sys
    _diag(float(sys.argv[1]) if len(sys.argv) > 1 else 8.0)

