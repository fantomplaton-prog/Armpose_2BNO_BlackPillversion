# -*- coding: utf-8 -*-
"""
Гауссовы "колокола" на сфере направлений руки -> таблица коэффициентов 180x360.
Только вычисления (без графики) - чтобы проверялось тестами и было
переиспользуемо редактором.

Система тела (как в posetracker/pose.py):
    x - вправо, y - вперёд, z - вверх;
    нутация n   - угол от вертикали вверх (0° вверх, 180° вниз);
    прецессия p - угол в горизонтальной плоскости (0° вперёд, 90° вправо).
    направление = (sin n * sin p,  sin n * cos p,  cos n)

Колокол:
    центр (нутация, прецессия), радиус R (градусы угла на сфере),
    высота h (проценты: +10 -> x1.1 в центре, -30 -> x0.7 в центре).
    d = угол между направлением ячейки и центром колокола (по дуге сферы,
        поэтому колокол везде круглый - и у полюсов, и через шов 0/360°);
    g(d) = exp(-d^2 / (2 sigma^2)), sigma = R/3;  g = 0 при d > R;
    множитель(d) = (1 + h/100) ** g   - интерполяция в логарифмах: в центре
        ровно 1+h/100, к краю плавно -> 1. Колокол x2 и колокол x0.5 в одной
        точке точно гасят друг друга.

Итоговая таблица = clip(base * произведение множителей всех колоколов, 0.5, 2).
Обрезка ОДИН раз в конце - поэтому удаление любого колокола из списка
корректно восстанавливает то, что было без него.
"""
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from coef_map import N_NUTATION_ZONES, N_PRECESSION_ZONES, SHAPE

COEF_MIN = 0.5
COEF_MAX = 2.0
PERCENT_MIN = -50.0   # x0.5 - ниже всё равно обрежется
PERCENT_MAX = 100.0   # x2.0 - выше всё равно обрежется
SIGMA_FRACTION = 1.0 / 3.0


@dataclass
class Bell:
    nutation_deg: float    # центр, градусы
    precession_deg: float  # центр, градусы (0..360)
    radius_deg: float      # граница действия, градусы дуги
    percent: float         # высота в центре, проценты

    @property
    def peak_factor(self) -> float:
        return 1.0 + self.percent / 100.0

    def describe(self) -> str:
        return (f"нут {self.nutation_deg:5.1f}°  прец {self.precession_deg:5.1f}°  "
                f"R={self.radius_deg:g}°  {self.percent:+g}% (x{self.peak_factor:.2f})")


def direction(nutation_deg, precession_deg) -> np.ndarray:
    """Единичный вектор(ы) направления в системе тела. Работает и для массивов."""
    n = np.radians(nutation_deg)
    p = np.radians(precession_deg)
    return np.stack([np.sin(n) * np.sin(p), np.sin(n) * np.cos(p), np.cos(n)], axis=-1)


def angles_from_direction(v) -> tuple[float, float]:
    """Обратное к direction(): (нутация, прецессия 0..360)."""
    v = np.asarray(v, dtype=float)
    v = v / np.linalg.norm(v)
    nut = math.degrees(math.acos(max(-1.0, min(1.0, v[2]))))
    prec = math.degrees(math.atan2(v[0], v[1])) % 360.0
    return nut, prec


def cell_of(nutation_deg: float, precession_deg: float) -> tuple[int, int]:
    """Индексы таблицы (0-based) для углов - та же сетка, что classify_pose_grid."""
    i = min(int(max(0.0, nutation_deg)), N_NUTATION_ZONES - 1)
    j = min(int(precession_deg % 360.0), N_PRECESSION_ZONES - 1)
    return i, j


def cell_center(i: int, j: int) -> tuple[float, float]:
    return i + 0.5, j + 0.5


# Направления центров всех ячеек, форма (180, 360, 3) - считаются один раз.
_NUT_C, _PREC_C = np.meshgrid(np.arange(N_NUTATION_ZONES) + 0.5,
                              np.arange(N_PRECESSION_ZONES) + 0.5, indexing="ij")
CELL_DIRS = direction(_NUT_C, _PREC_C)


def bell_log_factor(bell: Bell) -> np.ndarray:
    """ln(множителя) для каждой ячейки, форма SHAPE."""
    c = direction(bell.nutation_deg, bell.precession_deg)
    cos_d = np.clip(CELL_DIRS @ c, -1.0, 1.0)
    d = np.degrees(np.arccos(cos_d))
    sigma = max(bell.radius_deg * SIGMA_FRACTION, 1e-6)
    g = np.exp(-(d ** 2) / (2.0 * sigma ** 2))
    g[d > bell.radius_deg] = 0.0
    return math.log(bell.peak_factor) * g


def compute_map(base: np.ndarray, bells: list[Bell]) -> np.ndarray:
    log_total = np.log(np.clip(base, COEF_MIN, COEF_MAX))
    for b in bells:
        log_total = log_total + bell_log_factor(b)
    return np.clip(np.exp(log_total), COEF_MIN, COEF_MAX)


# ---------------------------------------------------------------- файлы ----
# coef_map.csv            - итоговая таблица (её читает sender.py)
# coef_map.bells.json     - список колоколов (чтобы потом редактировать)
# coef_map.base.csv       - исходная таблица, если она была не из единиц
#                           (например, открыли CSV, сделанный не редактором)

def sidecar_paths(csv_path: Path) -> tuple[Path, Path]:
    stem = csv_path.with_suffix("")
    return Path(f"{stem}.bells.json"), Path(f"{stem}.base.csv")


def save_project(csv_path: Path, base: np.ndarray, bells: list[Bell]) -> np.ndarray:
    from coef_map import save_coef_map
    json_path, base_path = sidecar_paths(csv_path)
    result = compute_map(base, bells)
    base_is_ones = bool(np.all(base == 1.0))
    if not base_is_ones:
        save_coef_map(base_path, base)
    meta = {
        "version": 1,
        "grid": list(SHAPE),
        "base": None if base_is_ones else base_path.name,
        "bells": [asdict(b) for b in bells],
    }
    json_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    save_coef_map(csv_path, result)   # последним: sender перечитывает именно его
    return result


def load_project(csv_path: Path) -> tuple[np.ndarray, list[Bell], str]:
    """Возвращает (base, bells, описание откуда что взялось)."""
    from coef_map import default_map, load_coef_map
    json_path, _ = sidecar_paths(csv_path)
    if json_path.exists():
        meta = json.loads(json_path.read_text(encoding="utf-8"))
        bells = [Bell(**b) for b in meta.get("bells", [])]
        if meta.get("base"):
            base = load_coef_map(csv_path.parent / meta["base"])
        else:
            base = default_map()
        return base, bells, f"проект {json_path.name}: колоколов {len(bells)}"
    if csv_path.exists():
        base = load_coef_map(csv_path)
        clipped = np.clip(base, COEF_MIN, COEF_MAX)
        note = "" if np.array_equal(base, clipped) else " (значения вне 0.5..2 обрезаны)"
        return clipped, [], f"таблица {csv_path.name} взята как основа{note}"
    return default_map(), [], "новая таблица (все 1.0)"
