"""extract_webui.py — tach WEB_UI_HTML tu web_ui.h (PROGMEM raw string) de check bang node.

  python tests_wsweb/extract_webui.py
  -> tests_wsweb/web_ui_extracted.html / .js + in kich thuoc WEB_UI_HTML + chay node --check neu co.
"""
import os
import re
import subprocess
import sys

import os
BASE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(BASE, "..", "..", "firmware", "Robot8_ESP32_RL", "web_ui.h"))
OUT_DIR = BASE


def main():
    txt = open(SRC, "r", encoding="utf-8").read()
    m = re.search(r'R"rawliteral\((.*)\)rawliteral"', txt, re.S)
    if not m:
        print("Khong tim thay rawliteral trong", SRC)
        sys.exit(1)
    html = m.group(1)
    os.makedirs(OUT_DIR, exist_ok=True)
    hp = os.path.join(OUT_DIR, "web_ui_extracted.html")
    open(hp, "w", encoding="utf-8", newline="\n").write(html)
    sm = re.search(r"<script>(.*?)</script>", html, re.S)
    jp = os.path.join(OUT_DIR, "web_ui_extracted.js")
    open(jp, "w", encoding="utf-8", newline="\n").write(sm.group(1) if sm else "")
    print("WEB_UI_HTML bytes (utf-8) =", len(html.encode("utf-8")), "| chars =", len(html))
    print("script bytes =", len((sm.group(1) if sm else "").encode("utf-8")))
    print("html ->", hp)
    print("js   ->", jp)
    node = None
    for cand in ("node", "nodejs"):
        try:
            r = subprocess.run([cand, "--version"], capture_output=True, text=True)
            if r.returncode == 0:
                node = cand
                break
        except Exception:
            pass
    if node is None:
        print("(khong co node -> bo qua node --check)")
        return
    r = subprocess.run([node, "--check", jp], capture_output=True, text=True)
    print("node --check:", "PASS" if r.returncode == 0 else "FAIL")
    if r.returncode != 0:
        print(r.stderr[-2000:])
        sys.exit(1)
    # kiem tra nhanh cac thanh phan bat buoc trong HTML/JS
    need = ["user-scalable=no", "touch-action:none", "user-select:none", ".identifier",
            "ARM", "STOP", "Tune", "Roll Leveling", "DRY RUN", "Re-zero Gyro",
            "Low 0.25", "Mid 0.50", "High 0.75", "max_pitch", "kp_v", "ki_v_drive",
            "v_max", "wz_max", "ws://", "setInterval(sendC,50)", '"C,"', "TUNE,", "ZERO"]
    miss = [s for s in need if s not in html]
    print("check thanh phan UI:", "OK" if not miss else ("THIEU: " + ", ".join(miss)))
    if miss:
        sys.exit(1)


if __name__ == "__main__":
    main()
