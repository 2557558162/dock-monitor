import os, subprocess, re, io, sys
SKETCH = sys.argv[1] if len(sys.argv)>1 else "LD2410_DockNode.ino"
ARD = r"C:/Users/Administrator/AppData/Local/Arduino15/packages/esp32/hardware/esp32/2.0.17"
XT  = r"C:/Users/Administrator/AppData/Local/Arduino15/packages/esp32/tools/xtensa-esp32-elf-gcc/esp-2021r2-patch5-8.4.0/bin/xtensa-esp32-elf-g++.exe"
SDK = os.path.join(ARD,"tools","sdk","esp32")
index = {}
for base in [os.path.join(SDK,"include"), os.path.join(ARD,"cores","esp32"),
             os.path.join(ARD,"libraries"), os.path.join(SDK,"qio_qspi","include")]:
    for root, dirs, files in os.walk(base):
        for f in files:
            if f.endswith(".h"): index.setdefault(f.lower(), []).append(os.path.join(root,f))
inc = [os.path.join(ARD,"cores","esp32"), os.path.join(ARD,"variants","esp32"),
       os.path.join(ARD,"libraries","WiFi","src"), os.path.join(ARD,"libraries","Network","src"),
       os.path.join(SDK,"qio_qspi","include"), "."]
flags = ["-mlongcalls","-ffunction-sections","-fdata-sections","-std=gnu++11","-fexceptions","-fno-rtti",
         "-Wno-error=unused-function","-Wno-error=unused-variable","-Wno-unused-parameter","-Wwrite-strings",
         "-Wall","-Wextra","-Wno-unused-parameter",
         "-DF_CPU=240000000L","-DARDUINO=10819","-DARDUINO_ESP32_DEV","-DARDUINO_ARCH_ESP32",
         '-DARDUINO_BOARD="ESP32_DEV"','-DARDUINO_VARIANT="esp32"',"-DARDUINO_USB_CDC_ON_BOOT=0",
         "-c","-o","_verify.o"]
src = io.open(SKETCH, encoding="utf-8").read()
io.open("_verify.cpp","w",encoding="utf-8",newline="\n").write('#include <Arduino.h>\nvoid setup();\nvoid loop();\n'+src)
def norm(p): return p.replace("\\","/").lower()
for rnd in range(1, 60):
    r = subprocess.run([XT]+flags+["-I"+p for p in inc]+["_verify.cpp"], capture_output=True, text=True, errors="replace")
    out = (r.stdout or "")+(r.stderr or "")
    if r.returncode == 0:
        print("编译通过 ✅  目标文件 %d 字节" % os.path.getsize("_verify.o"))
        if out.strip(): print("警告/提示:\n"+out[:4000])
        sys.exit(0)
    m = re.search(r"fatal error: ([^\s:]+\.h): No such file", out)
    if not m:
        print("编译失败 ❌\n"+out[:8000]); sys.exit(1)
    raw=m.group(1); want=norm(raw); base=os.path.basename(want); hit=None
    for full in index.get(base, []):
        if norm(full).endswith("/"+want): hit=full; break
    if not hit: print("找不到头文件:",raw); print(out[:2000]); sys.exit(1)
    d = hit[:-(len(raw)+1)]
    if d in inc: print("已加仍缺:",raw); print(out[:2000]); sys.exit(1)
    inc.append(d)
print("超过最大轮次")
