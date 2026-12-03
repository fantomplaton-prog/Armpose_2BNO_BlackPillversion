# -*- coding: utf-8 -*-
"""
Наглядный редактор таблицы коэффициентов (coef_map.csv) - сфера направлений
руки вокруг ЛЕВОГО плеча.

Запуск (из папки Python/):
    py arm_coef_lsl/editor.py                       # открывает arm_coef_lsl/coef_map.csv
    py arm_coef_lsl/editor.py путь/к/таблице.csv

Мышь:
    правая кнопка (тянуть)  - вращать сцену вокруг плеча
    левая кнопка (тянуть)   - тоже вращать
    левая кнопка (клик)     - поставить колокол (только когда нажата
                              кнопка "Добавить колокол")
    колесо                  - приблизить / отдалить
    Esc                     - выйти из режима добавления колокола
    Ctrl+S                  - сохранить, Ctrl+Z - удалить последний колокол

Сохраняются три файла (см. bells.py): coef_map.csv - его читает sender.py
(и перечитывает на лету), coef_map.bells.json - список колоколов для
дальнейшего редактирования, coef_map.base.csv - если основа была не из единиц.
"""
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pyvista as pv
import vtk
from matplotlib import colormaps
from PyQt5 import QtCore, QtGui, QtWidgets
from pyvistaqt import QtInteractor

from bells import (COEF_MAX, COEF_MIN, PERCENT_MAX, PERCENT_MIN, Bell,
                   angles_from_direction, bell_log_factor, cell_of, direction,
                   load_project, save_project)
from coef_map import N_NUTATION_ZONES as NN
from coef_map import N_PRECESSION_ZONES as NP

HERE = Path(__file__).resolve().parent
DEFAULT_CSV = HERE / "coef_map.csv"

SPHERE_R = 1.2          # м; тело ~0.75 м от плеча - сфера заметно больше
CELL_GAP = 0.08         # доля ячейки, отрезаемая с каждой стороны (зазор)
INNER_COLOR = "#8c8c8c" # цвет ячеек с внутренней стороны
BODY_COLOR = "#f2dcc4"
BG_COLOR = "#26282c"
TURBO = colormaps["turbo"]
FONT_FILE = Path("C:/Windows/Fonts/arial.ttf")
LSL_STREAM = "ArmCoef"


def coef_to_t(coef):
    """Логарифмическая шкала: 0.5 -> 0, 1 -> 0.5, 2 -> 1."""
    return (np.log2(np.clip(coef, COEF_MIN, COEF_MAX)) + 1.0) / 2.0


def coef_to_rgb(coef: np.ndarray) -> np.ndarray:
    return (TURBO(coef_to_t(coef))[..., :3] * 255).astype(np.uint8)


# ------------------------------------------------------------ геометрия ----

def build_cells_mesh(radius: float, gap: float) -> pv.PolyData:
    """64800 отдельных четырёхугольников (у каждой ячейки свои вершины -
    так получаются зазоры). Номер ячейки = i*360 + j. Обход вершин -
    против часовой стрелки при взгляде СНАРУЖИ (нормаль наружу), это
    важно для отсечения граней: снаружи цвет, изнутри серый."""
    i, j = np.meshgrid(np.arange(NN), np.arange(NP), indexing="ij")
    n0, n1 = i + gap, i + 1 - gap
    p0, p1 = j + gap, j + 1 - gap
    corners = np.stack([direction(n0, p0), direction(n0, p1),
                        direction(n1, p1), direction(n1, p0)], axis=2)
    pts = corners.reshape(-1, 3) * radius
    ncell = NN * NP
    faces = np.hstack([np.full((ncell, 1), 4),
                       np.arange(ncell * 4).reshape(ncell, 4)]).ravel()
    return pv.PolyData(pts, faces)


def build_body() -> pv.PolyData:
    """Условная верхняя часть тела. Начало координат - левое плечо;
    x - вправо, y - вперёд, z - вверх. Правая рука вниз, левая вперёд."""
    def seg(a, b, r):
        a, b = np.array(a, float), np.array(b, float)
        return pv.Cylinder(center=(a + b) / 2, direction=b - a, radius=r,
                           height=float(np.linalg.norm(b - a)), resolution=24)

    def ball(c, r):
        return pv.Sphere(radius=r, center=c, theta_resolution=24, phi_resolution=16)

    def ellipsoid(c, rx, ry, rz):
        e = pv.ParametricEllipsoid(rx, ry, rz, u_res=32, v_res=24)
        return e.translate(c, inplace=False)

    sx = 0.38  # ширина плеч
    parts = [
        ellipsoid((sx / 2, 0, -0.27), 0.19, 0.11, 0.31),   # торс
        ellipsoid((sx / 2, 0, -0.62), 0.17, 0.11, 0.10),   # таз
        seg((sx / 2, 0, -0.01), (sx / 2, 0, 0.13), 0.05),  # шея
        ball((sx / 2, 0, 0.23), 0.11),                     # голова
        ball((sx / 2, 0.11, 0.22), 0.025),                 # нос - где "вперёд"
        ball((0, 0, 0), 0.055), ball((sx, 0, 0), 0.055),   # плечи
        # правая рука вниз
        seg((sx, 0, 0), (sx + 0.02, 0, -0.30), 0.045),
        seg((sx + 0.02, 0, -0.30), (sx + 0.02, 0, -0.56), 0.038),
        ball((sx + 0.02, 0, -0.62), 0.05),
        # левая рука вперёд
        seg((0, 0, 0), (0, 0.30, 0), 0.045),
        seg((0, 0.30, 0), (0, 0.56, 0), 0.038),
        ball((0, 0.62, 0), 0.05),
    ]
    body = parts[0]
    for p in parts[1:]:
        body = body.merge(p)
    return body


def circle_on_sphere(nut: float, prec: float, radius_deg: float, r: float, n=120):
    c = direction(nut, prec)
    helper = np.array([0.0, 0.0, 1.0]) if abs(c[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(c, helper); u /= np.linalg.norm(u)
    v = np.cross(c, u)
    a = math.radians(radius_deg)
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)[:, None]
    pts = math.cos(a) * c + math.sin(a) * (np.cos(t) * u + np.sin(t) * v)
    return pts * r


def cell_outline(i: int, j: int, r: float):
    n = [i, i, i + 1, i + 1]
    p = [j, j + 1, j + 1, j]
    return direction(np.array(n, float), np.array(p, float)) * r


def text_actor(text: str, pos, size=15, color=(0.92, 0.92, 0.92)):
    a = vtk.vtkBillboardTextActor3D()
    a.SetInput(text)
    a.SetPosition(*pos)
    tp = a.GetTextProperty()
    if FONT_FILE.exists():  # встроенные шрифты VTK без кириллицы
        tp.SetFontFamily(vtk.VTK_FONT_FILE)
        tp.SetFontFile(str(FONT_FILE))
    tp.SetFontSize(size)
    tp.SetColor(*color)
    tp.SetJustificationToCentered()
    a.SetPickable(False)
    return a


# ------------------------------------------------------- управление мышью ----

class EditorStyle(vtk.vtkInteractorStyleTrackballCamera):
    """Вращение - правой (и левой) кнопкой вокруг точки фокуса = плеча.
    Сдвиг сцены (средняя кнопка) отключён, чтобы центр не уезжал.
    Короткий клик левой (без перетаскивания) - поставить колокол."""

    def setup(self, editor: "EditorWindow"):
        self.editor = editor
        self._press_pos = None
        self.AddObserver("LeftButtonPressEvent", self._left_down)
        self.AddObserver("LeftButtonReleaseEvent", self._left_up)
        self.AddObserver("RightButtonPressEvent", self._right_down)
        self.AddObserver("RightButtonReleaseEvent", self._right_up)
        self.AddObserver("MiddleButtonPressEvent", lambda o, e: None)
        self.AddObserver("MiddleButtonReleaseEvent", lambda o, e: None)
        self.AddObserver("MouseMoveEvent", self._move)
        self.AddObserver("CharEvent", lambda o, e: None)  # без горячих клавиш VTK

    def _pos(self):
        return self.GetInteractor().GetEventPosition()

    def _left_down(self, obj, event):
        self._press_pos = self._pos()
        self.OnLeftButtonDown()

    def _left_up(self, obj, event):
        self.OnLeftButtonUp()
        if self._press_pos is None:
            return
        x0, y0 = self._press_pos
        x1, y1 = self._pos()
        self._press_pos = None
        if abs(x1 - x0) + abs(y1 - y0) <= 4:
            self.editor.on_click(x1, y1)

    def _right_down(self, obj, event):
        self.OnLeftButtonDown()

    def _right_up(self, obj, event):
        self.OnLeftButtonUp()

    def _move(self, obj, event):
        self.OnMouseMove()
        self.editor.on_hover(*self._pos())


# ----------------------------------------------------------- шкала цвета ----

class ColorBar(QtWidgets.QWidget):
    TICKS = [(2.0, "2.0  (x2)"), (math.sqrt(2), "1.41"), (1.0, "1.0  среднее"),
             (1 / math.sqrt(2), "0.71"), (0.5, "0.5  (x0.5)")]

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(200)
        self.marker = None  # коэффициент под курсором

    def set_marker(self, coef):
        self.marker = coef
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        h = self.height() - 20
        top, left, w = 10, 10, 28
        for y in range(h):
            r, g, b, _a = TURBO(1.0 - y / (h - 1))
            p.setPen(QtGui.QColor(int(r * 255), int(g * 255), int(b * 255)))
            p.drawLine(left, top + y, left + w, top + y)
        p.setPen(self.palette().color(QtGui.QPalette.WindowText))
        for val, label in self.TICKS:
            y = top + int((1.0 - coef_to_t(val)) * (h - 1))
            p.drawLine(left + w, y, left + w + 6, y)
            p.drawText(left + w + 10, y + 5, label)
        if self.marker is not None:
            y = top + int((1.0 - coef_to_t(self.marker)) * (h - 1))
            p.setPen(QtGui.QPen(QtGui.QColor("black"), 3))
            p.drawLine(left - 8, y, left + w + 4, y)
            p.setPen(QtGui.QPen(QtGui.QColor("white"), 1))
            p.drawLine(left - 8, y, left + w + 4, y)
        p.end()


# ---------------------------------------------------------- живой маркер ----

class LslArmReader:
    """Подписка на поток sender.py (ArmCoef) в фоне - редактору нужны
    только номера ячеек и коэффициент."""

    def __init__(self, name: str):
        self.name = name
        self.inlet = None
        self.status = "поиск потока..."
        self.last = None        # (coef, nut_zone, prec_zone)
        self.last_time = 0.0
        self._stop = False
        threading.Thread(target=self._resolve, daemon=True).start()

    def _resolve(self):
        try:
            from pylsl import StreamInlet, resolve_byprop
        except ImportError:
            self.status = "pylsl не установлен"
            return
        while not self._stop and self.inlet is None:
            streams = resolve_byprop("name", self.name, timeout=2.0)
            if streams:
                self.inlet = StreamInlet(streams[0])
                self.status = "подключено"

    def poll(self):
        if self.inlet is None:
            return
        chunk, _ = self.inlet.pull_chunk(timeout=0.0)
        if chunk:
            c = chunk[-1]
            self.last = (float(c[0]), int(c[1]), int(c[2]))
            self.last_time = time.monotonic()

    def fresh(self) -> bool:
        return self.last is not None and time.monotonic() - self.last_time < 1.0

    def stop(self):
        self._stop = True


# ---------------------------------------------------------------- окно ----

class EditorWindow(QtWidgets.QMainWindow):

    def __init__(self, csv_path: Path):
        super().__init__()
        self.csv_path = csv_path
        self.base, self.bells, load_note = load_project(csv_path)
        self.dirty = False
        self.add_mode = False
        self.hover_cell = None
        self.reader = None

        # ---- 3D ----
        self.plotter = QtInteractor(self)
        self.plotter.set_background(BG_COLOR)
        self.plotter.enable_depth_peeling(number_of_peels=6)

        self.cells = build_cells_mesh(SPHERE_R, CELL_GAP)
        self.cells.cell_data["rgb"] = np.zeros((NN * NP, 3), np.uint8)
        self.outer_actor = self.plotter.add_mesh(
            self.cells, scalars="rgb", rgb=True, lighting=False, culling="back",
            opacity=0.6, show_scalar_bar=False, pickable=False)
        self.inner_actor = self.plotter.add_mesh(
            build_cells_mesh(SPHERE_R, CELL_GAP), color=INNER_COLOR, lighting=False,
            culling="front", opacity=0.3, pickable=False)
        self.body_actor = self.plotter.add_mesh(
            build_body(), color=BODY_COLOR, opacity=0.35, smooth_shading=True,
            pickable=False)

        self.hover_ring = pv.lines_from_points(circle_on_sphere(90, 0, 10, SPHERE_R * 1.004), close=True)
        self.hover_ring_actor = self.plotter.add_mesh(
            self.hover_ring, color="#ffe14d", line_width=3, lighting=False, pickable=False)
        self.sel_ring = pv.lines_from_points(circle_on_sphere(90, 0, 10, SPHERE_R * 1.004), close=True)
        self.sel_ring_actor = self.plotter.add_mesh(
            self.sel_ring, color="white", line_width=3, lighting=False, pickable=False)
        self.cell_box = pv.lines_from_points(cell_outline(90, 0, SPHERE_R * 1.004), close=True)
        self.cell_box_actor = self.plotter.add_mesh(
            self.cell_box, color="white", line_width=2, lighting=False, pickable=False)
        self.live_line = pv.Line((0, 0, 0), (0, SPHERE_R, 0))
        self.live_line_actor = self.plotter.add_mesh(
            self.live_line, color="#ff3df5", line_width=5, lighting=False, pickable=False)
        self.live_tip = pv.Sphere(radius=0.035, center=(0, SPHERE_R, 0))
        self.live_tip_actor = self.plotter.add_mesh(
            self.live_tip, color="#ff3df5", lighting=False, pickable=False)
        for a in (self.hover_ring_actor, self.sel_ring_actor, self.cell_box_actor,
                  self.live_line_actor, self.live_tip_actor):
            a.SetVisibility(False)

        lr = SPHERE_R * 1.13
        for text, pos in [("Вперёд 0°", (0, lr, 0)), ("Вправо 90°", (lr, 0, 0)),
                          ("Назад 180°", (0, -lr, 0)), ("Влево 270°", (-lr, 0, 0)),
                          ("Вверх (нутация 0°)", (0, 0, lr)),
                          ("Вниз (нутация 180°)", (0, 0, -lr))]:
            self.plotter.renderer.AddActor(text_actor(text, pos))
        self.plotter.renderer.AddActor(text_actor("левое плечо", (0, 0, 0.09), size=12))

        style = EditorStyle()
        style.setup(self)
        self.plotter.iren.interactor.SetInteractorStyle(style)
        self._style = style
        self.reset_view()

        # ---- панель справа ----
        panel = QtWidgets.QWidget()
        panel.setFixedWidth(360)
        lay = QtWidgets.QVBoxLayout(panel)

        self.colorbar = ColorBar()
        box_scale = QtWidgets.QGroupBox("Коэффициент (лог. шкала)")
        QtWidgets.QVBoxLayout(box_scale).addWidget(self.colorbar)
        lay.addWidget(box_scale)

        box_bell = QtWidgets.QGroupBox("Колокол (поверхность Гаусса)")
        g = QtWidgets.QFormLayout(box_bell)
        self.spin_radius = QtWidgets.QSpinBox()
        self.spin_radius.setRange(1, 90)
        self.spin_radius.setValue(15)
        self.spin_radius.setSuffix("°")
        self.lbl_radius = QtWidgets.QLabel()
        self.spin_pct = QtWidgets.QDoubleSpinBox()
        self.spin_pct.setRange(PERCENT_MIN, PERCENT_MAX)
        self.spin_pct.setSingleStep(5)
        self.spin_pct.setDecimals(0)
        self.spin_pct.setValue(10)
        self.spin_pct.setSuffix(" %")
        self.lbl_pct = QtWidgets.QLabel()
        g.addRow("Радиус:", self.spin_radius)
        g.addRow("", self.lbl_radius)
        g.addRow("Высота:", self.spin_pct)
        g.addRow("", self.lbl_pct)
        self.btn_add = QtWidgets.QPushButton("Добавить колокол")
        self.btn_add.setCheckable(True)
        self.btn_apply = QtWidgets.QPushButton("Применить радиус/высоту к выбранному")
        g.addRow(self.btn_add)
        g.addRow(self.btn_apply)
        lay.addWidget(box_bell)

        box_list = QtWidgets.QGroupBox("Колокола")
        v = QtWidgets.QVBoxLayout(box_list)
        self.list_bells = QtWidgets.QListWidget()
        self.list_bells.setMinimumHeight(110)
        v.addWidget(self.list_bells)
        h = QtWidgets.QHBoxLayout()
        self.btn_del = QtWidgets.QPushButton("Удалить выбранный")
        self.btn_del_all = QtWidgets.QPushButton("Удалить все")
        h.addWidget(self.btn_del)
        h.addWidget(self.btn_del_all)
        v.addLayout(h)
        lay.addWidget(box_list)

        box_view = QtWidgets.QGroupBox("Вид")
        f = QtWidgets.QFormLayout(box_view)
        self.sl_sphere = self._slider(60)
        self.sl_body = self._slider(35)
        self.chk_inner = QtWidgets.QCheckBox("Показывать дальнюю сторону (серую)")
        self.chk_inner.setChecked(True)
        self.btn_reset = QtWidgets.QPushButton("Сбросить вид")
        f.addRow("Сфера:", self.sl_sphere)
        f.addRow("Тело:", self.sl_body)
        f.addRow(self.chk_inner)
        f.addRow(self.btn_reset)
        lay.addWidget(box_view)

        box_live = QtWidgets.QGroupBox("Живой маркер руки")
        lv = QtWidgets.QVBoxLayout(box_live)
        self.chk_live = QtWidgets.QCheckBox(f"Показывать руку из LSL ({LSL_STREAM})")
        self.lbl_live = QtWidgets.QLabel("выключен")
        self.lbl_live.setWordWrap(True)
        lv.addWidget(self.chk_live)
        lv.addWidget(self.lbl_live)
        lay.addWidget(box_live)

        self.lbl_info = QtWidgets.QLabel("Наведите курсор на сферу")
        self.lbl_info.setWordWrap(True)
        self.lbl_info.setMinimumHeight(60)
        self.lbl_info.setStyleSheet("font-family: Consolas, monospace;")
        lay.addWidget(self.lbl_info)

        hf = QtWidgets.QHBoxLayout()
        self.btn_open = QtWidgets.QPushButton("Открыть…")
        self.btn_save = QtWidgets.QPushButton("Сохранить")
        self.btn_save_as = QtWidgets.QPushButton("Сохранить как…")
        for b in (self.btn_open, self.btn_save, self.btn_save_as):
            hf.addWidget(b)
        lay.addLayout(hf)
        lay.addStretch(1)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setFixedWidth(385)

        central = QtWidgets.QWidget()
        hl = QtWidgets.QHBoxLayout(central)
        hl.setContentsMargins(0, 0, 0, 0)
        hl.addWidget(self.plotter.interactor, 1)
        hl.addWidget(scroll)
        self.setCentralWidget(central)
        self.resize(1400, 900)

        # ---- сигналы ----
        self.spin_radius.valueChanged.connect(self._params_changed)
        self.spin_pct.valueChanged.connect(self._params_changed)
        self.btn_add.toggled.connect(self.set_add_mode)
        self.btn_apply.clicked.connect(self.apply_to_selected)
        self.list_bells.currentRowChanged.connect(self._selection_changed)
        self.list_bells.itemDoubleClicked.connect(self._load_params_from_selected)
        self.btn_del.clicked.connect(self.delete_selected)
        self.btn_del_all.clicked.connect(self.delete_all)
        self.sl_sphere.valueChanged.connect(self._view_changed)
        self.sl_body.valueChanged.connect(self._view_changed)
        self.chk_inner.toggled.connect(self._view_changed)
        self.btn_reset.clicked.connect(self.reset_view)
        self.chk_live.toggled.connect(self.set_live)
        self.btn_open.clicked.connect(self.open_file)
        self.btn_save.clicked.connect(self.save)
        self.btn_save_as.clicked.connect(self.save_as)
        QtWidgets.QShortcut(QtGui.QKeySequence("Ctrl+S"), self, activated=self.save)
        QtWidgets.QShortcut(QtGui.QKeySequence("Ctrl+Z"), self, activated=self.delete_last)
        QtWidgets.QShortcut(QtGui.QKeySequence("Esc"), self,
                            activated=lambda: self.btn_add.setChecked(False))

        self.live_timer = QtCore.QTimer(self)
        self.live_timer.timeout.connect(self._live_tick)

        self._params_changed()
        self.recompute()
        self.statusBar().showMessage(f"Открыто: {load_note}")

    # ---------------------------------------------------------- данные ----

    def _slider(self, value):
        s = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        s.setRange(5, 100)
        s.setValue(value)
        return s

    def current_params(self):
        return float(self.spin_radius.value()), float(self.spin_pct.value())

    def recompute(self):
        """Полный пересчёт таблицы из основы и всех колоколов."""
        log_map = np.log(np.clip(self.base, COEF_MIN, COEF_MAX))
        for b in self.bells:
            log_map = log_map + bell_log_factor(b)
        self.log_map = log_map
        self.coef = np.clip(np.exp(log_map), COEF_MIN, COEF_MAX)
        self.show_coef(self.coef)
        self.refresh_list()
        self._update_title()

    def show_coef(self, coef):
        arr = self.cells.cell_data["rgb"]
        arr[:] = coef_to_rgb(coef.reshape(-1))
        self.cells.GetCellData().GetArray("rgb").Modified()
        self.plotter.render()

    def refresh_list(self):
        row = self.list_bells.currentRow()
        self.list_bells.blockSignals(True)
        self.list_bells.clear()
        for k, b in enumerate(self.bells, 1):
            self.list_bells.addItem(f"{k:2d}. {b.describe()}")
        self.list_bells.blockSignals(False)
        if self.bells:
            self.list_bells.setCurrentRow(min(max(row, 0), len(self.bells) - 1)
                                          if row >= 0 else -1)
        self._selection_changed(self.list_bells.currentRow())

    def mark_dirty(self):
        self.dirty = True
        self._update_title()

    def _update_title(self):
        star = " *" if self.dirty else ""
        self.setWindowTitle(f"Редактор коэффициентов - {self.csv_path}{star}  "
                            f"(колоколов: {len(self.bells)})")

    # ---------------------------------------------------------- мышь ----

    def pick_direction(self, x, y):
        """Луч из камеры через пиксель -> ближайшее пересечение со сферой ->
        (нутация, прецессия). Аналитически, без перебора 64800 ячеек; тело
        клик не перехватывает."""
        ren = self.plotter.renderer
        pts = []
        for z in (0.0, 1.0):
            ren.SetDisplayPoint(x, y, z)
            ren.DisplayToWorld()
            w = ren.GetWorldPoint()
            pts.append(np.array(w[:3]) / w[3])
        p0, d = pts[0], pts[1] - pts[0]
        d /= np.linalg.norm(d)
        b = float(p0 @ d)
        c = float(p0 @ p0) - SPHERE_R ** 2
        disc = b * b - c
        if disc < 0:
            return None
        t = -b - math.sqrt(disc)
        if t < 0:
            t = -b + math.sqrt(disc)
        if t < 0:
            return None
        return angles_from_direction(p0 + t * d)

    def candidate_bell(self, i, j) -> Bell:
        r, pct = self.current_params()
        return Bell(nutation_deg=i + 0.5, precession_deg=j + 0.5, radius_deg=r, percent=pct)

    def on_hover(self, x, y):
        ang = self.pick_direction(x, y)
        if ang is None:
            if self.hover_cell is not None:
                self.hover_cell = None
                self.cell_box_actor.SetVisibility(False)
                self.hover_ring_actor.SetVisibility(False)
                if self.add_mode:
                    self.show_coef(self.coef)
                self.colorbar.set_marker(None)
                self.plotter.render()
            return
        cell = cell_of(*ang)
        if cell == self.hover_cell:
            return
        self.hover_cell = cell
        self._update_hover()

    def _update_hover(self):
        if self.hover_cell is None:
            return
        i, j = self.hover_cell
        self.cell_box.points = cell_outline(i, j, SPHERE_R * 1.004)
        self.cell_box_actor.SetVisibility(True)
        cur = self.coef[i, j]
        text = (f"Ячейка: нутация {i + 1:3d}  ({i}–{i + 1}°)\n"
                f"        прецессия {j + 1:3d}  ({j}–{j + 1}°)\n"
                f"Коэффициент: {cur:.3f}")
        if self.add_mode:
            cand = self.candidate_bell(i, j)
            preview = np.clip(np.exp(self.log_map + bell_log_factor(cand)), COEF_MIN, COEF_MAX)
            self.show_coef(preview)
            self.hover_ring.points = circle_on_sphere(cand.nutation_deg, cand.precession_deg,
                                                      cand.radius_deg, SPHERE_R * 1.004)
            self.hover_ring_actor.SetVisibility(True)
            text += f"  ->  {preview[i, j]:.3f} после колокола"
        else:
            self.hover_ring_actor.SetVisibility(False)
        self.lbl_info.setText(text)
        self.colorbar.set_marker(cur)
        self.plotter.render()

    def on_click(self, x, y):
        if not self.add_mode:
            return
        ang = self.pick_direction(x, y)
        if ang is None:
            return
        i, j = cell_of(*ang)
        self.bells.append(self.candidate_bell(i, j))
        self.mark_dirty()
        self.recompute()
        self.list_bells.setCurrentRow(len(self.bells) - 1)
        self.statusBar().showMessage(f"Добавлен колокол: {self.bells[-1].describe()}")
        self._update_hover()

    def set_add_mode(self, on: bool):
        self.add_mode = on
        self.plotter.interactor.setCursor(
            QtCore.Qt.CrossCursor if on else QtCore.Qt.ArrowCursor)
        if not on:
            self.hover_ring_actor.SetVisibility(False)
            self.show_coef(self.coef)
        self._update_hover()
        self.plotter.render()

    # ---------------------------------------------------- список колоколов ----

    def _params_changed(self):
        r, pct = self.current_params()
        self.lbl_radius.setText(f"≈ {r:g} ячеек от центра (на экваторе)")
        self.lbl_pct.setText(f"в центре x{1 + pct / 100:.2f}, к краю плавно -> x1")
        self._update_hover()

    def _selection_changed(self, row):
        if 0 <= row < len(self.bells):
            b = self.bells[row]
            self.sel_ring.points = circle_on_sphere(b.nutation_deg, b.precession_deg,
                                                    b.radius_deg, SPHERE_R * 1.006)
            self.sel_ring_actor.SetVisibility(True)
        else:
            self.sel_ring_actor.SetVisibility(False)
        self.plotter.render()

    def _load_params_from_selected(self, _item=None):
        row = self.list_bells.currentRow()
        if 0 <= row < len(self.bells):
            self.spin_radius.setValue(int(round(self.bells[row].radius_deg)))
            self.spin_pct.setValue(self.bells[row].percent)

    def apply_to_selected(self):
        row = self.list_bells.currentRow()
        if not 0 <= row < len(self.bells):
            return
        r, pct = self.current_params()
        self.bells[row].radius_deg, self.bells[row].percent = r, pct
        self.mark_dirty()
        self.recompute()

    def delete_selected(self):
        row = self.list_bells.currentRow()
        if 0 <= row < len(self.bells):
            del self.bells[row]
            self.mark_dirty()
            self.recompute()

    def delete_last(self):
        if self.bells:
            self.bells.pop()
            self.mark_dirty()
            self.recompute()

    def delete_all(self):
        if self.bells and QtWidgets.QMessageBox.question(
                self, "Удалить все", f"Удалить все колокола ({len(self.bells)})?") \
                == QtWidgets.QMessageBox.Yes:
            self.bells.clear()
            self.mark_dirty()
            self.recompute()

    # -------------------------------------------------------------- вид ----

    def _view_changed(self):
        self.outer_actor.GetProperty().SetOpacity(self.sl_sphere.value() / 100)
        self.inner_actor.GetProperty().SetOpacity(self.sl_sphere.value() / 100 * 0.5)
        self.inner_actor.SetVisibility(self.chk_inner.isChecked())
        self.body_actor.GetProperty().SetOpacity(self.sl_body.value() / 100)
        self.plotter.render()

    def reset_view(self):
        cam = self.plotter.camera
        cam.focal_point = (0.0, 0.0, 0.0)
        cam.position = (-3.7, 4.8, 2.3)   # спереди-слева-сверху, сфера целиком в кадре
        cam.up = (0.0, 0.0, 1.0)
        self.plotter.reset_camera_clipping_range()
        self.plotter.render()

    # ---------------------------------------------------- живой маркер ----

    def set_live(self, on: bool):
        if on:
            self.reader = LslArmReader(LSL_STREAM)
            self.live_timer.start(33)
        else:
            self.live_timer.stop()
            if self.reader:
                self.reader.stop()
            self.reader = None
            self.live_line_actor.SetVisibility(False)
            self.live_tip_actor.SetVisibility(False)
            self.lbl_live.setText("выключен")
            self.plotter.render()

    def _live_tick(self):
        rd = self.reader
        if rd is None:
            return
        rd.poll()
        visible = rd.fresh() and rd.last[1] > 0
        if visible:
            coef_stream, nz, pz = rd.last
            i, j = nz - 1, pz - 1
            tip = direction(i + 0.5, j + 0.5) * SPHERE_R
            self.live_line.points = np.array([[0.0, 0.0, 0.0], tip])
            self.live_tip.points = pv.Sphere(radius=0.035, center=tip).points
            note = ""
            if abs(coef_stream - self.coef[i, j]) > 5e-4:
                note = "\n(в редакторе другое значение - сохраните, sender перечитает)"
            self.lbl_live.setText(f"рука: нутация {nz}, прецессия {pz}\n"
                                  f"coef в потоке {coef_stream:.3f}, "
                                  f"в редакторе {self.coef[i, j]:.3f}{note}")
        else:
            self.lbl_live.setText(rd.status if rd.inlet is None
                                  else "нет данных о положении (калибровка / нет датчиков)")
        self.live_line_actor.SetVisibility(visible)
        self.live_tip_actor.SetVisibility(visible)
        self.plotter.render()

    # ------------------------------------------------------------ файлы ----

    def save(self):
        try:
            self.coef = save_project(self.csv_path, self.base, self.bells)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Ошибка сохранения", str(e))
            return False
        self.dirty = False
        self._update_title()
        self.statusBar().showMessage(f"Сохранено: {self.csv_path}", 5000)
        return True

    def save_as(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Сохранить таблицу", str(self.csv_path), "CSV (*.csv)")
        if path:
            self.csv_path = Path(path)
            self.save()

    def open_file(self):
        if not self._confirm_discard():
            return
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Открыть таблицу", str(self.csv_path.parent), "CSV (*.csv)")
        if not path:
            return
        try:
            base, bells, note = load_project(Path(path))
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Ошибка чтения", str(e))
            return
        self.csv_path, self.base, self.bells = Path(path), base, bells
        self.dirty = False
        self.recompute()
        self.statusBar().showMessage(f"Открыто: {note}")

    def _confirm_discard(self) -> bool:
        if not self.dirty:
            return True
        ans = QtWidgets.QMessageBox.question(
            self, "Несохранённые изменения", "Сохранить изменения?",
            QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard
            | QtWidgets.QMessageBox.Cancel)
        if ans == QtWidgets.QMessageBox.Save:
            return self.save()
        return ans == QtWidgets.QMessageBox.Discard

    def closeEvent(self, event):
        if not self._confirm_discard():
            event.ignore()
            return
        self.set_live(False)
        self.plotter.close()
        event.accept()


def main():
    csv_path = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else DEFAULT_CSV
    app = QtWidgets.QApplication(sys.argv)
    win = EditorWindow(csv_path)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
