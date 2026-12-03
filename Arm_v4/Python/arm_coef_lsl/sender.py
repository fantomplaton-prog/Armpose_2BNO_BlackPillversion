# -*- coding: utf-8 -*-
"""
Ноутбук: датчики (BLE) -> положение руки ОТНОСИТЕЛЬНО ТЕЛА -> ячейка сетки
180x360 -> коэффициент из таблицы -> LSL-поток для ПК со стимулятором.

Запуск (из папки Python/):
    py arm_coef_lsl/sender.py
    py arm_coef_lsl/sender.py --map arm_coef_lsl/coef_map.csv
    py arm_coef_lsl/sender.py --make-template      # создать таблицу из единиц

LSL-поток (по умолчанию имя "ArmCoef"), 3 канала double64 (0.73 приходит как 0.73, без хвоста float32):
    [0] coef             - коэффициент для амплитуды стимуляции
    [1] nutation_zone    - 1..180, 0 = положение неизвестно
    [2] precession_zone  - 1..360, 0 = положение неизвестно
Пока идёт калибровка/перекалибровка или нет свежих данных с датчиков,
в поток идёт безопасный коэффициент (--safe-coef, по умолчанию 1.0) и зоны 0.

Независимость от положения тела: ячейка зависит только от поворота руки
относительно груди (см. posetracker/pose.py, compute_outputs) - если человек
наклонился/повернулся/лёг, а рука относительно корпуса не двигалась, ячейка
не меняется. Ограничение - дрейф курса между датчиками без магнитометра:
прецессия со временем медленно уплывает, лечится клавишей r (перекалибровка
F + L).
"""
import argparse
import math
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))  # чтобы posetracker импортировался без pip install

from posetracker import PoseTracker  # noqa: E402
from posetracker.ble_link import DEFAULT_CHAR_UUID, DEFAULT_DEVICE_ADDRESS, BleQuatLink  # noqa: E402
from posetracker.calibration import DEFAULT_SIGN_LEAN_AXIS  # noqa: E402
from posetracker.tracker import DEFAULT_DURATION_F, DEFAULT_DURATION_G, DEFAULT_DURATION_L  # noqa: E402

from coef_map import (N_NUTATION_ZONES, N_PRECESSION_ZONES, default_map,  # noqa: E402
                      load_coef_map, lookup, save_coef_map)

try:
    import msvcrt  # клавиши без Enter (только Windows)
except ImportError:
    msvcrt = None

DEFAULT_MAP_PATH = HERE / "coef_map.csv"
CHANNEL_LABELS = ("coef", "nutation_zone", "precession_zone")


# ---------------------------------------------------------------- BLE ----

class TimestampedBleLink(BleQuatLink):
    """BleQuatLink + время последнего принятого пакета. Оригинальный класс
    при обрыве связи молча отдаёт последние кватернионы, а нам нужно знать,
    что данные устарели, чтобы не слать коэффициент по "замёрзшей" позе.
    Наследник в этой папке, чтобы не трогать пакет posetracker."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._last_rx = 0.0

    def _on_notify(self, sender, data):
        super()._on_notify(sender, data)
        self._last_rx = time.monotonic()

    def data_age(self) -> float:
        """Сколько секунд назад пришёл последний пакет (inf - ещё ни одного)."""
        return time.monotonic() - self._last_rx if self._last_rx else math.inf


# ---------------------------------------------------------------- LSL ----

class CoefPublisher:
    """Шлёт в LSL текущее значение с постоянной частотой из фонового потока -
    поток не прерывается даже во время калибровки (там идёт безопасное
    значение), и приёмная сторона не видит "дыр"."""

    def __init__(self, name: str, rate_hz: float, safe_coef: float):
        from pylsl import StreamInfo, StreamOutlet
        info = StreamInfo(name, "ArmCoef", len(CHANNEL_LABELS), rate_hz,
                          "double64", f"arm_coef_lsl_{name}")
        chans = info.desc().append_child("channels")
        for label in CHANNEL_LABELS:
            chans.append_child("channel").append_child_value("label", label)
        self._outlet = StreamOutlet(info)
        self._period = 1.0 / rate_hz
        self._safe = [float(safe_coef), 0.0, 0.0]
        self._sample = list(self._safe)
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def set(self, coef: float, nutation_zone: int, precession_zone: int) -> None:
        with self._lock:
            self._sample = [float(coef), float(nutation_zone), float(precession_zone)]

    def set_safe(self) -> None:
        with self._lock:
            self._sample = list(self._safe)

    def stop(self) -> None:
        self.set_safe()
        self._outlet.push_sample(self._safe)
        self._running = False

    def _loop(self) -> None:
        next_t = time.monotonic()
        while self._running:
            with self._lock:
                sample = list(self._sample)
            self._outlet.push_sample(sample)
            next_t += self._period
            time.sleep(max(0.0, next_t - time.monotonic()))


# ---------------------------------------------------------- калибровка ----

def countdown(seconds: float) -> None:
    n = int(math.ceil(seconds))
    for i in range(n, 0, -1):
        print(f"  {i}...", end=" ", flush=True)
        time.sleep(min(1.0, seconds - (n - i)))
    print()


def pose_step(prompt: str, duration: float, action) -> None:
    input(prompt)
    countdown(duration)
    print(f"  замер {duration:g} с - держите позу...", end=" ", flush=True)
    action(duration)
    print("ок")


def finalize_with_retry(tracker: PoseTracker):
    """Единственная ошибка калибровки - слишком слабый наклон в L.
    Вместо падения скрипта - повторяем F и L."""
    while True:
        try:
            return tracker.finalize_calibration()
        except RuntimeError as e:
            print(f"\n{e}\nПовторим F и L (наклон делайте заметнее, градусов 30+).")
            run_heading_steps(tracker)


def run_calibration(tracker: PoseTracker) -> None:
    print("\n=== КАЛИБРОВКА ===")
    pose_step("\nG: встаньте прямо, руки свободно вдоль тела. Enter - и замрите...",
              DEFAULT_DURATION_G, tracker.calibrate_g)
    run_heading_steps(tracker)
    cal = finalize_with_retry(tracker)
    print(f"Калибровка готова. Рассогласование курса рука/грудь: {cal.delta_psi_deg:.1f}°\n")


def run_heading_steps(tracker: PoseTracker) -> None:
    pose_step("\nF: вытяните руку строго вперёд (горизонтально, локоть прямой), "
              "корпус не двигайте. Enter - и замрите...",
              DEFAULT_DURATION_F, tracker.calibrate_f)
    pose_step("\nL: встаньте прямо, затем наклонитесь вперёд и задержитесь. "
              "Enter - и выполните наклон...",
              DEFAULT_DURATION_L, tracker.calibrate_l)


def run_recalibration(tracker: PoseTracker) -> None:
    print("\n\n=== ПЕРЕКАЛИБРОВКА КУРСА (F + L) ===")
    run_heading_steps(tracker)
    cal = finalize_with_retry(tracker)
    print(f"Готово. Новое рассогласование курса: {cal.delta_psi_deg:.1f}°\n")


# ---------------------------------------------------------------- main ----

def read_key() -> str | None:
    if msvcrt is not None and msvcrt.kbhit():
        return msvcrt.getwch().lower()
    return None


def load_map_or_default(path: Path):
    if path.exists():
        cmap = load_coef_map(path)
        print(f"Таблица коэффициентов: {path} "
              f"(min {cmap.min():.3f}, max {cmap.max():.3f})")
        return cmap
    print(f"Таблица {path} не найдена - все коэффициенты = 1.0 "
          f"(шаблон: --make-template)")
    return default_map()


class MapWatcher:
    """Раз в секунду смотрит на время изменения файла таблицы; если файл
    поменялся (сохранили из editor.py) - перечитывает. Если новый файл
    кривой - остаётся на старой таблице и пишет об ошибке."""

    def __init__(self, path: Path):
        self.path = path
        self._mtime = self._stat()
        self._next_check = 0.0

    def _stat(self):
        try:
            return self.path.stat().st_mtime_ns
        except OSError:
            return None

    def check(self):
        now = time.monotonic()
        if now < self._next_check:
            return None
        self._next_check = now + 1.0
        mtime = self._stat()
        if mtime is None or mtime == self._mtime:
            return None
        self._mtime = mtime
        try:
            cmap = load_coef_map(self.path)
        except Exception as e:  # noqa: BLE001 - любую ошибку чтения показываем, не падаем
            print(f"\nНе удалось перечитать {self.path.name}: {e} - работаю со старой таблицей")
            return None
        print(f"\nТаблица перечитана: {self.path.name} "
              f"(min {cmap.min():.3f}, max {cmap.max():.3f})")
        return cmap


def parse_args():
    p = argparse.ArgumentParser(description="Положение руки -> коэффициент -> LSL")
    p.add_argument("--address", default=DEFAULT_DEVICE_ADDRESS, help="MAC BLE-модуля")
    p.add_argument("--map", type=Path, default=DEFAULT_MAP_PATH, help="CSV 180x360")
    p.add_argument("--stream-name", default="ArmCoef", help="имя LSL-потока")
    p.add_argument("--rate", type=float, default=50.0, help="частота отправки, Гц")
    p.add_argument("--stale", type=float, default=0.5,
                   help="через сколько секунд без данных с датчиков слать safe-coef")
    p.add_argument("--safe-coef", type=float, default=1.0,
                   help="коэффициент при калибровке / потере данных")
    p.add_argument("--mirror", action="store_true",
                   help="если лево/право перепутаны (рука влево даёт прецессию ~90° "
                        "вместо ~270°) - переворачивает знак оси x1 (sign_lean_axis)")
    p.add_argument("--make-template", action="store_true",
                   help="создать таблицу из единиц по пути --map и выйти")
    return p.parse_args()


def main():
    args = parse_args()

    if args.make_template:
        if args.map.exists():
            sys.exit(f"{args.map} уже существует - не перезаписываю")
        save_coef_map(args.map, default_map())
        print(f"Создан шаблон {args.map} ({N_NUTATION_ZONES}x{N_PRECESSION_ZONES}, все 1.0)")
        return

    coef_map = load_map_or_default(args.map)
    watcher = MapWatcher(args.map)

    publisher = CoefPublisher(args.stream_name, args.rate, args.safe_coef)
    print(f"LSL-поток '{args.stream_name}' запущен ({args.rate:.0f} Гц), "
          f"пока шлёт safe-coef={args.safe_coef}")

    tracker = PoseTracker(n_nutation_zones=N_NUTATION_ZONES,
                          n_precession_zones=N_PRECESSION_ZONES,
                          sign_lean_axis=-DEFAULT_SIGN_LEAN_AXIS if args.mirror
                          else DEFAULT_SIGN_LEAN_AXIS)
    link = TimestampedBleLink(args.address, DEFAULT_CHAR_UUID)
    tracker._link = link  # подмена на версию с меткой времени (до connect)

    print(f"Подключение к {args.address}...")
    tracker.connect(on_waiting=lambda: print("  всё ещё ждём BLE-подключение..."))
    print("Подключено.")

    try:
        run_calibration(tracker)
        hint = "r - перекалибровка курса, q - выход" if msvcrt else "Ctrl+C - выход"
        print(hint)
        period = 1.0 / args.rate
        while True:
            key = read_key()
            if key == "q":
                break
            if key == "r":
                publisher.set_safe()
                run_recalibration(tracker)
                print(hint)

            new_map = watcher.check()
            if new_map is not None:
                coef_map = new_map

            age = link.data_age()
            if age > args.stale:
                publisher.set_safe()
                status = (f"НЕТ ДАННЫХ С ДАТЧИКОВ ({age:.1f} с)  "
                          f"-> coef={args.safe_coef}")
            else:
                r = tracker.get_pose()
                coef = lookup(coef_map, r.nutation_zone, r.precession_zone)
                publisher.set(coef, r.nutation_zone, r.precession_zone)
                status = (f"нутация {r.nutation_deg:6.1f}° [{r.nutation_zone:3d}]  "
                          f"прецессия {r.precession_deg % 360:6.1f}° [{r.precession_zone:3d}]  "
                          f"coef={coef:.3f}")
            print("\r" + status.ljust(78), end="", flush=True)
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        print("\nОстановка: шлём safe-coef и закрываемся.")
        publisher.stop()
        tracker.disconnect()


if __name__ == "__main__":
    main()
