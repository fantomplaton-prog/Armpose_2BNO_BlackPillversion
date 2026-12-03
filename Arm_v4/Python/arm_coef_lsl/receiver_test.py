# -*- coding: utf-8 -*-
"""
Проверка на ПК в лаборатории: видно ли LSL-поток с ноутбука.
    py receiver_test.py            (нужен только pylsl)
Печатает coef и номера ячеек; при пропаже потока > 1 с показывает coef=1.0 -
ровно та же логика, что в фрагменте для ноутбука со стимуляцией (README.md).
"""
import sys
import time

from pylsl import StreamInlet, resolve_byprop

STREAM_NAME = sys.argv[1] if len(sys.argv) > 1 else "ArmCoef"
SAFE_COEF = 1.0
TIMEOUT_S = 1.0

print(f"Ищу LSL-поток '{STREAM_NAME}'...")
streams = resolve_byprop("name", STREAM_NAME, timeout=10)
if not streams:
    sys.exit("Поток не найден: ноутбук в той же сети? sender.py запущен?")
inlet = StreamInlet(streams[0])
print("Подключено. Ctrl+C - выход.")

a, nz, pz, a_time = SAFE_COEF, 0, 0, time.time()
try:
    while True:
        chunk, _ = inlet.pull_chunk(timeout=0.0)
        if chunk:
            a, nz, pz = chunk[-1][0], int(chunk[-1][1]), int(chunk[-1][2])
            a_time = time.time()
        elif time.time() - a_time > TIMEOUT_S:
            a, nz, pz = SAFE_COEF, 0, 0
        print(f"\rcoef={a:.3f}  нутация [{nz:3d}]  прецессия [{pz:3d}]   ",
              end="", flush=True)
        time.sleep(0.05)
except KeyboardInterrupt:
    print()
