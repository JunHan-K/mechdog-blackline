# /main.py (2026-12-05): start Wi-Fi FIRST, then load the real program /cafe.py (= robot/main_cafe.py).
# Why: compiling the big program grows the MicroPython heap into the memory Wi-Fi needs
# ("phy_init: failed to allocate memory for RF calibration data" -> abort -> reboot loop).
import network
try:
    network.hostname("mechdog")
except Exception:
    pass
try:
    network.WLAN(network.STA_IF).active(True)
except Exception as e:
    print("early Wi-Fi start failed:", e)
import gc
gc.collect()
import cafe
