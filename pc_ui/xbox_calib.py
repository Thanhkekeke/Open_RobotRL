"""
Calib tay cầm THỦ CÔNG: bấm [Chọn] ở chức năng nào thì gán cần/biến trở/nút đó.

  python pc_ui/xbox_calib.py

Cách dùng:
  1. Bấm [Chọn] ở dòng "TIẾN/LÙI"  -> đẩy cần về hướng muốn robot đi tiến  (giữ 0.2s)
  2. Bấm [Chọn] ở "XOAY"           -> đẩy cần về hướng rẽ phải
  3. "CHIỀU CAO"                   -> đẩy cần lên
  4. "NGHIÊNG"                     -> đẩy cần sang phải
  5. "BIẾN TRỞ 1"                  -> quay biến trở 1 hết một vòng
  6. "BIẾN TRỞ 2"                  -> quay biến trở 2 hết một vòng
  7. "NHẢY" / "DỪNG"               -> bấm nút

Mỗi lần gán xong là lưu luôn vào xbox_config.json.
"""
import sys
try:  # console Windows co the la cp1252 -> print(__doc__) bi UnicodeEncodeError
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass
import time
import tkinter as tk
from tkinter import messagebox, ttk

from xbox_ctrl import CONFIG_PATH, load_config, open_pad, save_config

NBYTES = 12

# (key, tên hiển thị, loại, gợi ý)
ROWS = [
    ("vx", "TIẾN / LÙI", "axis", "đẩy cần về hướng TIẾN rồi giữ"),
    ("yaw", "XOAY TRÁI / PHẢI", "axis", "đẩy cần về hướng RẼ PHẢI rồi giữ"),
    ("h", "CHIỀU CAO", "axis", "đẩy cần LÊN (nâng cao) rồi giữ"),
    ("roll", "NGHIÊNG TRÁI / PHẢI", "axis", "đẩy cần sang PHẢI rồi giữ"),
    ("vx_sens_up", "NÚT TĂNG nhạy TIẾN/LÙI", "btn", "bấm nút muốn dùng để TĂNG độ nhạy tiến/lùi"),
    ("vx_sens_down", "NÚT GIẢM nhạy TIẾN/LÙI", "btn", "bấm nút muốn dùng để GIẢM độ nhạy tiến/lùi"),
    ("yaw_sens_up", "NÚT TĂNG nhạy XOAY", "btn", "bấm nút muốn dùng để TĂNG độ nhạy xoay"),
    ("yaw_sens_down", "NÚT GIẢM nhạy XOAY", "btn", "bấm nút muốn dùng để GIẢM độ nhạy xoay"),
    ("jump", "ARM (kích hoạt RL)", "btn", "bấm nút muốn dùng để ARM robot"),
    ("stop", "DỪNG / DISARM", "btn", "bấm nút muốn dùng để dừng khẩn / DISARM"),
]


def s8(v):
    return v - 256 if v > 127 else v


class CalibApp:
    def __init__(self, root):
        self.root = root
        root.title("Calib tay cầm (thủ công) - robot7")
        root.geometry("760x560")
        root.configure(padx=14, pady=10)
        self.cfg = load_config()
        self.pad = None
        self.rest = None
        self.axis_bytes = list(range(1, 7))
        self.btn_bytes = list(range(8, 12))
        self.axis_names = {}
        self.sel = None
        self.state = "idle"
        self.push = None
        self.pot_byte = None
        self.pot_mm = (0, 0)
        self.pot_t = 0.0
        self.btn_cand = None
        self.btn_n = 0

        tk.Label(root, text="CALIB TAY CẦM (thủ công)", font=("Segoe UI", 16, "bold")).pack()
        self.lbl_pad = tk.Label(root, text="", font=("Segoe UI", 9), fg="#555")
        self.lbl_pad.pack()
        self.lbl_live = tk.Label(root, text="", font=("Consolas", 10), fg="#06c")
        self.lbl_live.pack(pady=2)
        self.lbl_hint = tk.Label(root, text="Bấm [Chọn] ở một dòng để gán.", font=("Segoe UI", 11),
                                 fg="#0a6")
        self.lbl_hint.pack(pady=4)

        grid = tk.Frame(root)
        grid.pack(pady=4)
        self.vals = {}
        for i, (key, label, kind, hint) in enumerate(ROWS):
            tk.Label(grid, text=label, font=("Segoe UI", 11), anchor="w", width=30).grid(
                row=i, column=0, sticky="w", pady=1)
            v = tk.Label(grid, text="(chưa)", font=("Consolas", 10), fg="#333", width=26, anchor="w")
            v.grid(row=i, column=1, sticky="w", padx=6)
            self.vals[key] = v
            ttk.Button(grid, text="Chọn",
                       command=lambda k=key, kd=kind, h=hint: self.select(k, kd, h)).grid(
                row=i, column=2, padx=2)
            ttk.Button(grid, text="Xoá", command=lambda k=key: self.clear(k)).grid(row=i, column=3, padx=2)

        row = tk.Frame(root)
        row.pack(pady=8)
        ttk.Button(row, text="Dò lại tay cầm", command=self.retry).pack(side="left", padx=4)
        ttk.Button(row, text="Hỏi lại điểm gốc (nhả tay)", command=self.relearn).pack(side="left", padx=4)
        ttk.Button(row, text="LƯU", command=self.save).pack(side="left", padx=4)
        ttk.Button(row, text="Thoát", command=root.destroy).pack(side="left", padx=4)

        self.retry()
        root.after(25, self.tick)

    # ------------------------------------------------------------- setup
    def retry(self):
        self.pad = open_pad(cfg=self.cfg)
        if self.pad is None:
            self.lbl_pad.config(text="KHÔNG THẤY TAY CẦM — cắm USB rồi bấm 'Dò lại'", fg="#c00")
            return
        if getattr(self.pad, "axis_set", None):
            self.axis_bytes = sorted(self.pad.axis_set)
            self.btn_bytes = sorted(self.pad.btn_bytes) or self.btn_bytes
            self.axis_names = self.pad.axis_names
            # bỏ mapping cũ kiểu Xbox (LX/LY...) vì tay cầm này dùng A1..A11
            for k, m in list(self.cfg.get("axes", {}).items()):
                if not str(m.get("axis", "")).startswith("A"):
                    self.cfg["axes"].pop(k)
            for k, m in list(self.cfg.get("pots", {}).items()):
                if not isinstance(m, dict) or "byte" not in m:
                    self.cfg["pots"].pop(k)
            for k, nm in list(self.cfg.get("buttons", {}).items()):
                if not (isinstance(nm, str) and nm.startswith("B") and "." in nm):
                    self.cfg["buttons"].pop(k)
        self.lbl_pad.config(
            text=f"{self.pad.kind} — {getattr(self.pad, 'name', '')} | trục: " +
                 ", ".join(f"A{b}={self.axis_names.get(b, '?')}" for b in self.axis_bytes),
            fg="#0a6")
        self.relearn()

    def relearn(self):
        if self.pad is None:
            return
        self.lbl_hint.config(text="THẢ TAY RA khỏi tay cầm để lấy điểm gốc...", fg="#c00")
        self.root.update()
        last, since, t0 = None, None, time.time()
        while time.time() - t0 < 4.0:
            r = self.pad.poll_report()
            if r is not None:
                if last is not None and list(r) == last:
                    if since is None:
                        since = time.time()
                    if time.time() - since >= 0.5:
                        break
                else:
                    since = None
                last = list(r)
            time.sleep(0.02)
        self.rest = list(last) if last else None
        self.lbl_hint.config(text="Bấm [Chọn] ở một dòng để gán.", fg="#0a6")
        self.refresh()

    # ------------------------------------------------------------- thao tác
    def select(self, key, kind, hint):
        if self.rest is None:
            messagebox.showwarning("Chưa có điểm gốc", "Bấm 'Hỏi lại điểm gốc' trước.")
            return
        self.sel = key
        self.kind = kind
        self.state = "wait"
        self.push = None
        self.pot_byte = None
        self.btn_cand, self.btn_n = None, 0
        self.lbl_hint.config(text=f"ĐANG CHỜ: {hint} ...", fg="#c00")
        self.refresh()

    def clear(self, key):
        self.cfg.get("axes", {}).pop(key, None)
        self.cfg.get("pots", {}).pop(key, None)
        self.cfg.get("buttons", {}).pop(key, None)
        self.save(silent=True)
        self.refresh()

    def save(self, silent=False):
        save_config(self.cfg)
        if not silent:
            self.lbl_hint.config(text=f"Đã lưu: {CONFIG_PATH}", fg="#0a6")

    # ------------------------------------------------------------- hiển thị
    def describe(self, key, kind):
        if kind == "pot":
            m = self.cfg.get("pots", {}).get(key)
            if not m:
                return "(chưa)", True
            return f"A{m['byte']}({self.axis_names.get(m['byte'], '?')}) {m['min']}..{m['max']}", False
        if kind == "btn":
            nm = self.cfg.get("buttons", {}).get(key)
            return (nm, False) if nm else ("(chưa)", True)
        m = self.cfg.get("axes", {}).get(key)
        if not m:
            return "(chưa)", True
        ax = str(m.get("axis", ""))
        nm = self.axis_names.get(int(ax[1:]), "?") if ax[:1] == "A" and ax[1:].isdigit() else ax
        return f"A{ax[1:]}({nm}) dấu {m.get('sign'):+.0f} ±{m.get('scale')}", False

    def refresh(self):
        for key, label, kind, _h in ROWS:
            txt, empty = self.describe(key, kind)
            self.vals[key].config(text=txt, fg="#999" if empty else "#080",
                                  bg="#ffe9a8" if self.sel == key else self.root.cget("bg"))

    # ------------------------------------------------------------- vòng quét
    def tick(self):
        try:
            if self.pad is not None:
                self.run()
        except Exception as e:
            self.lbl_hint.config(text=f"Lỗi: {e}", fg="#c00")
        self.root.after(25, self.tick)

    def run(self):
        rep = self.pad.poll_report()
        if rep is None or self.rest is None:
            return
        live = " ".join(f"{self.axis_names.get(b, 'A' + str(b))}={s8(rep[b]):+4d}"
                        for b in self.axis_bytes if b < len(rep))
        self.lbl_live.config(text=live)
        if not self.sel or self.state == "idle":
            return
        now = time.time()

        if self.kind == "btn":
            cand = None
            for b in self.btn_bytes:
                if b >= len(rep):
                    continue
                newly = rep[b] & ~self.rest[b]
                if newly and bin(newly).count("1") == 1:
                    cand = (b, (newly & -newly).bit_length() - 1)
                    break
            if cand is None:
                self.btn_cand, self.btn_n = None, 0
                return
            if cand == self.btn_cand:
                self.btn_n += 1
            else:
                self.btn_cand, self.btn_n = cand, 1
            if self.btn_n >= 2:
                b, bit = cand
                self.cfg.setdefault("buttons", {})[self.sel] = f"B{b}.{bit}"
                self.done(f"nút byte {b} bit {bit}")
            return

        best_d, best_b = 0, None
        for b in self.axis_bytes:
            if b >= len(rep):
                continue
            d = abs(s8(rep[b]) - s8(self.rest[b]))
            if d > best_d:
                best_d, best_b = d, b
        if best_b is None or best_d < 25:
            self.push = None
            self.lbl_hint.config(text=f"lệch {best_d}/25 — ĐẨY MẠNH HƠN NỮA (hết biên)", fg="#c00")
            return

        if self.kind == "axis":
            if self.push is None or self.push[0] != best_b:
                self.push = (best_b, now)
                return
            if now - self.push[1] < 0.20:
                return
            b = best_b
            delta = s8(rep[b]) - s8(self.rest[b])
            self.cfg.setdefault("axes", {})[self.sel] = {
                "axis": f"A{b}", "sign": 1.0 if delta > 0 else -1.0,
                "center": int(s8(self.rest[b])), "scale": int(abs(delta) * 1.15) + 2}
            self.done(f"{self.axis_names.get(b, 'A' + str(b))} (byte {b}), "
                      f"lệch {delta:+d}, dấu {1 if delta > 0 else -1:+d}")
            return

        # pot: gom min/max 2.5 s
        if self.pot_byte is None:
            self.pot_byte = best_b
            self.pot_mm = (s8(self.rest[best_b]), s8(self.rest[best_b]))
            self.pot_t = now
        b = self.pot_byte
        v = s8(rep[b])
        self.pot_mm = (min(self.pot_mm[0], v), max(self.pot_mm[1], v))
        self.lbl_hint.config(text=f"biến trở A{b}: {self.pot_mm[0]}..{self.pot_mm[1]} — quay tiếp...",
                             fg="#c00")
        if now - self.pot_t < 2.5:
            return
        lo, hi = self.pot_mm
        if hi - lo < 10:
            self.pot_byte = None
            return
        self.cfg.setdefault("pots", {})[self.sel.replace("pot_", "")] = {
            "byte": b, "min": lo, "max": hi}
        self.done(f"biến trở {self.axis_names.get(b, 'A' + str(b))} (byte {b}), {lo}..{hi}")

    def done(self, note):
        self.lbl_hint.config(text="OK — " + note + "  (bấm [Chọn] dòng khác để gán tiếp)", fg="#0a6")
        self.sel = None
        self.state = "idle"
        self.save(silent=True)
        self.refresh()


def main():
    print(__doc__)
    root = tk.Tk()
    CalibApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()

