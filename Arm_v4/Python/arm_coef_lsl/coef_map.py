# -*- coding: utf-8 -*-
"""
Таблица коэффициентов стимуляции по сетке "нутация x прецессия".

Размер: N_NUTATION_ZONES x N_PRECESSION_ZONES = 180 x 360 (ячейка 1° x 1°).

Формат файла - CSV без заголовка:
  - строка    i (0..179) = зона нутации   i+1, т.е. нутация  [i°,   i+1°)
  - столбец   j (0..359) = зона прецессии j+1, т.е. прецессия [j°,   j+1°)

Нумерация зон в posetracker (classify_pose_grid) начинается с 1, а индексы
таблицы - с 0. Перевод делается ТОЛЬКО в lookup() ниже, больше нигде.

Смысл углов (см. posetracker/pose.py, compute_outputs):
  нутация   0° - рука вверх, 90° - горизонтально, 180° - рука вниз;
  прецессия 0° - вперёд, 90° - вправо, 180° - назад, 270° - влево
            (отрицательные углы переводятся в 180..360 через % 360).
"""
import os
from pathlib import Path

import numpy as np

N_NUTATION_ZONES = 180
N_PRECESSION_ZONES = 360
SHAPE = (N_NUTATION_ZONES, N_PRECESSION_ZONES)


def default_map() -> np.ndarray:
    """Таблица "ничего не меняем": все коэффициенты 1.0."""
    return np.ones(SHAPE, dtype=float)


def load_coef_map(path: Path) -> np.ndarray:
    """Читает таблицу из CSV и проверяет размер и содержимое.
    Бросает ValueError с понятным текстом, если файл кривой - лучше упасть
    при запуске, чем молча стимулировать с неправильными коэффициентами."""
    arr = np.loadtxt(path, delimiter=",", ndmin=2)
    if arr.shape != SHAPE:
        raise ValueError(f"{path}: ожидали таблицу {SHAPE[0]}x{SHAPE[1]} "
                         f"(строки - нутация, столбцы - прецессия), получили "
                         f"{arr.shape[0]}x{arr.shape[1]}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{path}: в таблице есть пустые/нечисловые ячейки")
    if np.any(arr < 0):
        raise ValueError(f"{path}: в таблице есть отрицательные коэффициенты")
    return arr


def save_coef_map(path: Path, arr: np.ndarray) -> None:
    """Запись через временный файл + os.replace: sender.py перечитывает
    таблицу на лету и не должен увидеть наполовину записанный файл."""
    if arr.shape != SHAPE:
        raise ValueError(f"ожидали таблицу {SHAPE}, получили {arr.shape}")
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    np.savetxt(tmp, arr, delimiter=",", fmt="%.3f")
    os.replace(tmp, path)


def lookup(coef_map: np.ndarray, nutation_zone: int, precession_zone: int) -> float:
    """Коэффициент для ячейки (номера зон с 1, как их отдаёт posetracker)."""
    return float(coef_map[nutation_zone - 1, precession_zone - 1])
