"""make_gz.py — tao mang gzip WEB_UI_GZ[] trong web_ui.h tu WEB_UI_HTML (raw string).

  python tests_wsweb/make_gz.py
  - doc WEB_UI_HTML tu code_esp_inner/Robot8_ESP32_RL/web_ui.h
  - gzip (level 9, mtime 0) -> 4-5 KB (1 goi TCP)
  - ghi giua marker // ==== WEB_UI_GZ (auto) ==== ... // ==== END WEB_UI_GZ ====
"""
import gzip
import os
import re
import sys

import os
BASE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(BASE, "..", "..", "firmware", "Robot8_ESP32_RL", "web_ui.h"))
M0 = "// ==== WEB_UI_GZ (auto) ===="
M1 = "// ==== END WEB_UI_GZ ===="


def main():
    txt = open(SRC, "r", encoding="utf-8").read()
    m = re.search(r'R"rawliteral\((.*)\)rawliteral"', txt, re.S)
    if not m:
        print("Khong tim thay rawliteral")
        sys.exit(1)
    html = m.group(1)
    gz = gzip.compress(html.encode("utf-8"), compresslevel=9, mtime=0)
    # bo header 10 byte (ID1 ID2 CM FLG MTIME(4) XFL OS)? Giu nguyen gzip chuan (10-byte header) de trinh duyet giai nen duoc
    arr = ",".join("0x%02x" % b for b in gz)
    block = (
        M0 + "\n"
        "static const uint8_t WEB_UI_GZ[] PROGMEM = {" + arr + "};\n"
        "static const unsigned int WEB_UI_GZ_LEN = %d;\n" % len(gz) +
        M1 + "\n"
    )
    if M0 in txt:
        head = txt[:txt.index(M0)]
        tail = txt[txt.index(M1) + len(M1):]
        if tail.startswith("\r\n"):
            tail = tail[2:]
        elif tail.startswith("\n"):
            tail = tail[1:]
        new = head + block + tail
    else:
        new = txt.rstrip("\r\n") + "\n\n" + block
    open(SRC, "w", encoding="utf-8", newline="\n").write(new)
    print("HTML bytes =", len(html.encode("utf-8")), "| gzip bytes =", len(gz),
          "| ty le = %.1f%%" % (100.0 * len(gz) / len(html.encode("utf-8"))))
    print("da cap nhat WEB_UI_GZ trong", SRC)


if __name__ == "__main__":
    main()
