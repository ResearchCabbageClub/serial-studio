from __future__ import annotations

import sys
from collections import deque
from itertools import islice
from typing import Optional, List

from PyQt6 import QtCore, QtGui, QtWidgets
import struct
import numpy as np
import pyqtgraph as pg
import serial
from serial.tools import list_ports

from helpers import bytes_to_hex, parse_hex_string, float_to_bytes, clamp
from serial_worker import SerialReader


BAUD_RATES = [300, 600, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800]


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("串口上位机 - PyQt6")
        self.resize(1200, 800)

        self._ser: Optional[serial.Serial] = None
        self._reader: Optional[SerialReader] = None
        # 多通道数据缓存
        self._channel_count = 3
        self._sample_idx = 0
        self._channel_data: List[deque] = []
        self._channel_curves: List[pg.PlotDataItem] = []

        self._build_ui()
        self._refresh_ports()

    # UI Setup
    def _build_ui(self):
        cw = QtWidgets.QWidget(self)
        self.setCentralWidget(cw)
        root = QtWidgets.QVBoxLayout(cw)

        # 连接设置
        conn_box = QtWidgets.QGroupBox("连接设置")
        conn_layout = QtWidgets.QGridLayout(conn_box)

        self.port_combo = QtWidgets.QComboBox()
        self.refresh_btn = QtWidgets.QPushButton("刷新")
        self.baud_combo = QtWidgets.QComboBox()
        for b in BAUD_RATES:
            self.baud_combo.addItem(str(b), b)
        self.baud_combo.setCurrentText("115200")

        # 串口格式
        self.parity_combo = QtWidgets.QComboBox()
        self.parity_combo.addItem("无", serial.PARITY_NONE)
        self.parity_combo.addItem("偶校验", serial.PARITY_EVEN)
        self.parity_combo.addItem("奇校验", serial.PARITY_ODD)

        self.databits_combo = QtWidgets.QComboBox()
        self.databits_combo.addItem("5", serial.FIVEBITS)
        self.databits_combo.addItem("6", serial.SIXBITS)
        self.databits_combo.addItem("7", serial.SEVENBITS)
        self.databits_combo.addItem("8", serial.EIGHTBITS)
        self.databits_combo.setCurrentText("8")

        self.stopbits_combo = QtWidgets.QComboBox()
        self.stopbits_combo.addItem("1", serial.STOPBITS_ONE)
        self.stopbits_combo.addItem("1.5", serial.STOPBITS_ONE_POINT_FIVE)
        self.stopbits_combo.addItem("2", serial.STOPBITS_TWO)

        self.connect_btn = QtWidgets.QPushButton("连接")
        self.connect_btn.setCheckable(True)

        conn_layout.addWidget(QtWidgets.QLabel("串口"), 0, 0)
        conn_layout.addWidget(self.port_combo, 0, 1)
        conn_layout.addWidget(self.refresh_btn, 0, 2)
        conn_layout.addWidget(QtWidgets.QLabel("波特率"), 1, 0)
        conn_layout.addWidget(self.baud_combo, 1, 1)
        conn_layout.addWidget(QtWidgets.QLabel("校验位"), 2, 0)
        conn_layout.addWidget(self.parity_combo, 2, 1)
        conn_layout.addWidget(QtWidgets.QLabel("数据位"), 3, 0)
        conn_layout.addWidget(self.databits_combo, 3, 1)
        conn_layout.addWidget(QtWidgets.QLabel("停止位"), 4, 0)
        conn_layout.addWidget(self.stopbits_combo, 4, 1)
        conn_layout.addWidget(self.connect_btn, 0, 3, 5, 1)

        # 发送区
        send_box = QtWidgets.QGroupBox("发送")
        send_layout = QtWidgets.QGridLayout(send_box)
        self.send_line = QtWidgets.QLineEdit()
        self.hex_send_chk = QtWidgets.QCheckBox("HEX 发送")
        self.send_btn = QtWidgets.QPushButton("发送")
        send_layout.addWidget(QtWidgets.QLabel("数据"), 0, 0)
        send_layout.addWidget(self.send_line, 0, 1)
        send_layout.addWidget(self.hex_send_chk, 0, 2)
        send_layout.addWidget(self.send_btn, 0, 3)

        # 组包发送（旧：前缀 + 浮点 + 后缀）
        self.prefix_line = QtWidgets.QLineEdit()
        self.suffix_line = QtWidgets.QLineEdit()
        self.float_spin = QtWidgets.QDoubleSpinBox()
        self.float_spin.setRange(-1e9, 1e9)
        self.float_spin.setDecimals(4)
        self.float_spin.setSingleStep(0.1)
        self.float_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.float_slider.setRange(0, 1000)
        self.float_slider.setValue(500)
        self.send_endian_combo = QtWidgets.QComboBox()
        self.send_endian_combo.addItems(["小端", "大端"])  # 默认小端
        self.assemble_send_btn = QtWidgets.QPushButton("组包发送")

        send_layout.addWidget(QtWidgets.QLabel("前缀(HEX)"), 1, 0)
        send_layout.addWidget(self.prefix_line, 1, 1, 1, 3)
        send_layout.addWidget(QtWidgets.QLabel("浮点值"), 2, 0)
        send_layout.addWidget(self.float_spin, 2, 1)
        send_layout.addWidget(self.float_slider, 2, 2)
        send_layout.addWidget(self.send_endian_combo, 2, 3)
        send_layout.addWidget(QtWidgets.QLabel("后缀(HEX)"), 3, 0)
        send_layout.addWidget(self.suffix_line, 3, 1, 1, 3)
        send_layout.addWidget(self.assemble_send_btn, 4, 3)

        # 新：灵活组包 UI（包头/数据/包尾 + 字段列表 + 周期发送）
        composer_box = QtWidgets.QGroupBox("组包发送（包头/数据/包尾）")
        composer_layout = QtWidgets.QGridLayout(composer_box)
        # 每个字段可单独设置“前置HEX”，因此不再提供全局分隔符

        # 头尾设置 + 字段列表容器
        # 将原“前缀/后缀(HEX)”移动到组包面板中作为“包头/包尾”
        try:
            # 从原发送区移除输入框
            send_layout.removeWidget(self.prefix_line)
            send_layout.removeWidget(self.suffix_line)
            # 隐藏旧标签
            it = send_layout.itemAtPosition(1, 0)
            it and it.widget() and it.widget().setVisible(False)
            it = send_layout.itemAtPosition(3, 0)
            it and it.widget() and it.widget().setVisible(False)
        except Exception:
            pass
        composer_layout.addWidget(QtWidgets.QLabel("包头(HEX)"), 0, 0)
        composer_layout.addWidget(self.prefix_line, 0, 1, 1, 2)
        composer_layout.addWidget(QtWidgets.QLabel("包尾(HEX)"), 0, 3)
        composer_layout.addWidget(self.suffix_line, 0, 4)

        self.fields_container = QtWidgets.QWidget()
        self.fields_layout = QtWidgets.QVBoxLayout(self.fields_container)
        self.fields_layout.setContentsMargins(0, 0, 0, 0)
        self.fields_layout.setSpacing(6)
        composer_layout.addWidget(self.fields_container, 1, 0, 1, 5)
        # 字段操作
        self.add_field_btn = QtWidgets.QPushButton("添加字段")
        self.clear_fields_btn = QtWidgets.QPushButton("清空字段")
        self.edit_presets_btn = QtWidgets.QPushButton("编辑预设")
        composer_layout.addWidget(self.add_field_btn, 2, 0)
        composer_layout.addWidget(self.clear_fields_btn, 2, 1)
        composer_layout.addWidget(self.edit_presets_btn, 2, 2)
        composer_layout.addWidget(QtWidgets.QLabel("浮点字节序"), 2, 3)
        # 将发送字节序控件移到此处
        try:
            send_layout.removeWidget(self.send_endian_combo)
            composer_layout.addWidget(self.send_endian_combo, 2, 4)
        except Exception:
            pass

        # 周期发送
        self.periodic_chk = QtWidgets.QCheckBox("周期发送")
        self.periodic_interval_spin = QtWidgets.QSpinBox()
        self.periodic_interval_spin.setRange(10, 1_000_000)
        self.periodic_interval_spin.setValue(100)
        self.periodic_interval_spin.setSuffix(" ms")
        composer_layout.addWidget(self.periodic_chk, 3, 0)
        composer_layout.addWidget(QtWidgets.QLabel("周期"), 3, 1)
        composer_layout.addWidget(self.periodic_interval_spin, 3, 2)
        # 将组包发送按钮移到此处
        try:
            # 从旧布局移除再放入此处
            send_layout.removeWidget(self.assemble_send_btn)
        except Exception:
            pass
        composer_layout.addWidget(self.assemble_send_btn, 3, 4)

        # 隐藏旧的单一浮点控件
        self.float_spin.setVisible(False)
        self.float_slider.setVisible(False)
        # 尝试隐藏旧行的标签“浮点值”
        try:
            item = send_layout.itemAtPosition(2, 0)
            if item is not None and item.widget() is not None:
                item.widget().setVisible(False)
        except Exception:
            pass

        # 接收区
        recv_box = QtWidgets.QGroupBox("接收")
        recv_layout = QtWidgets.QGridLayout(recv_box)
        self.recv_text = QtWidgets.QPlainTextEdit()
        self.recv_text.setReadOnly(True)
        # 避免一行太长导致看不到内容（HEX模式换行显示）
        try:
            self.recv_text.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.WidgetWidth)
        except Exception:
            pass
        self.hex_display_chk = QtWidgets.QCheckBox("HEX 显示")
        self.auto_scroll_chk = QtWidgets.QCheckBox("自动滚动")
        self.auto_scroll_chk.setChecked(True)
        self.clear_btn = QtWidgets.QPushButton("清空")
        recv_layout.addWidget(self.recv_text, 0, 0, 1, 4)
        recv_layout.addWidget(self.hex_display_chk, 1, 0)
        recv_layout.addWidget(self.auto_scroll_chk, 1, 1)
        recv_layout.addWidget(self.clear_btn, 1, 3)

        # 解析与波形（放大显示）
        parse_box = QtWidgets.QGroupBox("解析与波形")
        parse_layout = QtWidgets.QGridLayout(parse_box)
        self.parse_enable_chk = QtWidgets.QCheckBox("启用解析")
        self.parse_enable_chk.setChecked(True)
        self.tail_line = QtWidgets.QLineEdit("00 00 80 7F")
        self.tail_line.setToolTip("包尾(HEX)，如 00 00 80 7F，支持多字节")
        self.parse_endian_combo = QtWidgets.QComboBox()
        self.parse_endian_combo.addItems(["小端", "大端"])
        self.ch_count_spin = QtWidgets.QSpinBox()
        self.ch_count_spin.setRange(1, 16)
        self.ch_count_spin.setValue(3)
        self.max_points_spin = QtWidgets.QSpinBox()
        self.max_points_spin.setRange(100, 200000)
        self.max_points_spin.setValue(2000)
        self.pause_plot_chk = QtWidgets.QCheckBox("暂停绘制")
        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("left", "值")
        self.plot.setLabel("bottom", "时间 (s)")
        self.plot.addLegend()
        self.clear_plot_btn = QtWidgets.QPushButton("清空曲线")

        parse_layout.addWidget(self.parse_enable_chk, 0, 0)
        parse_layout.addWidget(QtWidgets.QLabel("包尾(HEX)"), 0, 1)
        parse_layout.addWidget(self.tail_line, 0, 2)
        parse_layout.addWidget(QtWidgets.QLabel("通道数"), 0, 3)
        parse_layout.addWidget(self.ch_count_spin, 0, 4)
        parse_layout.addWidget(QtWidgets.QLabel("浮点字节序"), 0, 5)
        parse_layout.addWidget(self.parse_endian_combo, 0, 6)
        parse_layout.addWidget(QtWidgets.QLabel("显示样本数"), 0, 7)
        parse_layout.addWidget(self.max_points_spin, 0, 8)
        parse_layout.addWidget(self.pause_plot_chk, 0, 9)
        parse_layout.addWidget(self.clear_plot_btn, 0, 10)
        # 采样率(Hz)
        parse_layout.addWidget(QtWidgets.QLabel("采样率(Hz)"), 0, 11)
        self.sample_rate_spin = QtWidgets.QDoubleSpinBox()
        self.sample_rate_spin.setDecimals(2)
        self.sample_rate_spin.setRange(0.01, 1_000_000)
        self.sample_rate_spin.setValue(1000.0)
        self.sample_rate_spin.setSingleStep(10.0)
        parse_layout.addWidget(self.sample_rate_spin, 0, 12)
        # 自动调节按钮与目标选择
        self.auto_range_btn = QtWidgets.QPushButton("自动调节")
        parse_layout.addWidget(self.auto_range_btn, 0, 13)
        parse_layout.addWidget(QtWidgets.QLabel("调节通道"), 0, 14)
        self.auto_range_target = QtWidgets.QComboBox()
        parse_layout.addWidget(self.auto_range_target, 0, 15)
        # 让绘图占满整行
        parse_layout.addWidget(self.plot, 1, 0, 1, 20)

        # 左侧侧边栏：连接/发送/接收/通道别名；右侧：解析与波形
        side_container = QtWidgets.QWidget()
        side_layout = QtWidgets.QVBoxLayout(side_container)
        side_layout.setContentsMargins(0, 0, 0, 0)
        side_layout.setSpacing(6)
        side_layout.addWidget(conn_box)
        side_layout.addWidget(send_box)
        # 插入灵活组包面板
        self.composer_box = composer_box
        side_layout.addWidget(self.composer_box)
        side_layout.addWidget(recv_box)
        # 通道别名设置
        self.alias_box = QtWidgets.QGroupBox("通道别名")
        self.alias_layout = QtWidgets.QGridLayout(self.alias_box)
        self.alias_edits: List[QtWidgets.QLineEdit] = []
        self.alias_names: List[str] = []
        side_layout.addWidget(self.alias_box)
        side_layout.addStretch(1)

        # 可滚动以适应小屏
        side_scroll = QtWidgets.QScrollArea()
        side_scroll.setWidgetResizable(True)
        side_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        side_scroll.setWidget(side_container)
        # 保证侧边栏最小宽度，避免在小窗口下被挤压遮挡
        side_scroll.setMinimumWidth(360)

        self.side_container = side_scroll

        # 主分割：左右结构
        self.main_splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        self.main_splitter.addWidget(self.side_container)
        self.main_splitter.addWidget(parse_box)
        self.main_splitter.setStretchFactor(0, 0)  # 左边窄
        self.main_splitter.setStretchFactor(1, 1)  # 右边宽
        self.main_splitter.setChildrenCollapsible(False)

        # Assemble main layout
        root.addWidget(self.main_splitter)

        # Status bar
        self.status = self.statusBar()

        # Connections
        self.refresh_btn.clicked.connect(self._refresh_ports)
        self.connect_btn.clicked.connect(self._toggle_connection)
        self.send_btn.clicked.connect(self._send_line)
        self.clear_btn.clicked.connect(self.recv_text.clear)
        self.assemble_send_btn.clicked.connect(self._send_assembled)
        # 使用延迟属性解析，避免部分环境下在连接阶段出现属性未绑定的异常
        self.clear_plot_btn.clicked.connect(lambda: self._clear_plot())
        self.auto_range_btn.clicked.connect(self._auto_range_plot)
        self.sample_rate_spin.valueChanged.connect(self._on_sample_rate_changed)
        # 组包：字段与周期发送
        self._field_rows: List[dict] = []
        self._init_presets()
        self._load_presets_from_settings()
        self.add_field_btn.clicked.connect(lambda: self._add_field_row("int8"))
        self.clear_fields_btn.clicked.connect(self._clear_all_field_rows)
        self.edit_presets_btn.clicked.connect(self._show_edit_presets)
        self.periodic_chk.toggled.connect(self._on_periodic_toggled)
        self.periodic_interval_spin.valueChanged.connect(self._on_periodic_interval_changed)
        # 初始添加一个字段
        self._add_field_row("int8")
        self._periodic_timer = QtCore.QTimer(self)
        self._periodic_timer.timeout.connect(self._send_assembled)
        # 旧浮点滑块逻辑不再使用
        self.ch_count_spin.valueChanged.connect(self._on_channel_count_changed)
        self.max_points_spin.valueChanged.connect(self._on_max_points_changed)
        # 菜单：视图与窗口大小控制
        self._build_menu()
        # Defaults
        self._slider_changed(self.float_slider.value())
        # 先构建别名输入，再创建曲线，以便初始名称生效
        self._rebuild_alias_inputs(self.ch_count_spin.value())
        self._setup_channels(self.ch_count_spin.value())
        # 自动调节目标列表初始化
        self._build_auto_range_target_options()
        # X 轴保持稳定，不跟随数据移动；Y 轴自动
        try:
            # 关闭 Y 自动以降低每帧重算开销，按需手动“自动调节”
            self.plot.enableAutoRange(x=False, y=False)
        except Exception:
            pass

        # 高性能：接收文本合并刷新、曲线定时刷新
        self._recv_buffer: List[str] = []
        self._recv_flush_timer = QtCore.QTimer(self)
        self._recv_flush_timer.setInterval(20)  # 50Hz 刷新文本，减少卡顿
        self._recv_flush_timer.timeout.connect(self._flush_recv_text)
        self._recv_flush_timer.start()

        self._plot_timer = QtCore.QTimer(self)
        self._plot_timer.setInterval(40)  # ~25FPS 刷新曲线，降低卡顿
        self._plot_timer.timeout.connect(self._update_plot)
        self._plot_timer.start()
        self.pause_plot_chk.toggled.connect(self._on_pause_plot_toggled)
        self._initial_autorange_done = False
        # 限制接收文本的最大行数，避免长时运行内存过大
        try:
            self.recv_text.setMaximumBlockCount(10000)
        except Exception:
            pass
        # X 轴时间缓存
        self._x_cache_n: int = 0
        self._x_cache_dt: float | None = None
        self._x_cache: np.ndarray | None = None

    # 通道别名：UI 构建与同步
    def _rebuild_alias_inputs(self, count: int):
        # 保存旧值
        old = list(self.alias_names) if hasattr(self, 'alias_names') else []
        self.alias_names = (old + [""] * count)[:count]
        # 清理旧编辑框
        for i in reversed(range(self.alias_layout.count())):
            w = self.alias_layout.itemAt(i).widget()
            if w is not None:
                w.setParent(None)
        self.alias_edits = []
        for i in range(count):
            label = QtWidgets.QLabel(f"CH{i+1}")
            edit = QtWidgets.QLineEdit()
            edit.setPlaceholderText("可输入别名")
            try:
                edit.setText(self.alias_names[i])
            except Exception:
                pass
            edit.textChanged.connect(lambda text, idx=i: self._on_alias_changed(idx, text))
            self.alias_layout.addWidget(label, i, 0)
            self.alias_layout.addWidget(edit, i, 1)
            self.alias_edits.append(edit)

    def _on_alias_changed(self, idx: int, text: str):
        if idx < 0 or idx >= len(self.alias_names):
            return
        self.alias_names[idx] = text
        self._update_curve_names()

    def _curve_name(self, idx: int) -> str:
        try:
            name = (self.alias_names[idx] or '').strip()
        except Exception:
            name = ''
        return name if name else f"CH{idx+1}"

    def _update_curve_names(self):
        for i, curve in enumerate(self._channel_curves):
            try:
                curve.setName(self._curve_name(i))
            except Exception:
                pass
        # 更新“调节通道”下拉显示
        self._build_auto_range_target_options()

    def _build_auto_range_target_options(self):
        if not hasattr(self, 'auto_range_target'):
            return
        self.auto_range_target.blockSignals(True)
        self.auto_range_target.clear()
        self.auto_range_target.addItem("全部")
        for i in range(self._channel_count):
            self.auto_range_target.addItem(self._curve_name(i))
        self.auto_range_target.blockSignals(False)

    def _get_dt(self) -> float:
        try:
            fs = float(self.sample_rate_spin.value()) if hasattr(self, 'sample_rate_spin') else 1000.0
            if fs <= 0:
                fs = 1.0
        except Exception:
            fs = 1000.0
        return 1.0 / fs

    def _ensure_time_axis(self, n: int) -> np.ndarray:
        n = int(max(1, n))
        dt = self._get_dt()
        if (
            getattr(self, '_x_cache', None) is None
            or getattr(self, '_x_cache_n', 0) != n
            or abs((getattr(self, '_x_cache_dt', None) or -1.0) - dt) > 1e-18
        ):
            self._x_cache = (np.arange(n, dtype=float) * dt)
            self._x_cache_n = n
            self._x_cache_dt = dt
        return self._x_cache

    def _on_sample_rate_changed(self, _v: float):
        # 失效缓存并更新 X 范围
        self._x_cache_n = 0
        self._x_cache_dt = None
        self._x_cache = None
        self._set_xrange_fill()

    def _slider_changed(self, v: int):
        # Map slider (0..1000) to spin's range
        rmin = self.float_spin.minimum()
        rmax = self.float_spin.maximum()
        val = rmin + (rmax - rmin) * (v / 1000.0)
        # Avoid feedback loop by blocking signals
        self.float_spin.blockSignals(True)
        self.float_spin.setValue(val)
        self.float_spin.blockSignals(False)

    def _spin_changed(self, val: float):
        # Reflect spin back to slider within range
        rmin = self.float_spin.minimum()
        rmax = self.float_spin.maximum()
        if rmax == rmin:
            pos = 0
        else:
            pos = int(1000 * (clamp(val, rmin, rmax) - rmin) / (rmax - rmin))
        self.float_slider.blockSignals(True)
        self.float_slider.setValue(pos)
        self.float_slider.blockSignals(False)

    # 串口管理
    def _refresh_ports(self):
        self.port_combo.clear()
        ports = list_ports.comports()
        for p in ports:
            self.port_combo.addItem(p.device)
        self.status.showMessage(f"检测到 {len(ports)} 个串口")

    def _toggle_connection(self, checked: bool):
        if checked:
            ok = self._open_serial()
            if not ok:
                self.connect_btn.setChecked(False)
                return
            self.connect_btn.setText("断开")
        else:
            self._close_serial()
            self.connect_btn.setText("连接")

    def _open_serial(self) -> bool:
        port = self.port_combo.currentText().strip()
        if not port:
            QtWidgets.QMessageBox.warning(self, "未选择串口", "请选择一个串口后重试。")
            return False
        baud = int(self.baud_combo.currentData() or self.baud_combo.currentText())
        parity = self.parity_combo.currentData()
        bytesize = self.databits_combo.currentData()
        stopbits = self.stopbits_combo.currentData()

        try:
            self._ser = serial.Serial(
                port=port,
                baudrate=baud,
                parity=parity,
                bytesize=bytesize,
                stopbits=stopbits,
                timeout=0,           # 非阻塞读取，降低接收延迟
                write_timeout=0,
            )
        except Exception as e:
            self._ser = None
            QtWidgets.QMessageBox.critical(self, "打开失败", str(e))
            return False

        # Start reader thread
        self._reader = SerialReader(self._ser)
        self._reader.data_received.connect(self._on_data_received)
        self._reader.parsed_values.connect(self._on_parsed_values)
        self._reader.error.connect(self._on_reader_error)
        # 应用解析配置
        self._apply_parse_config_to_thread()
        self._reader.start()

        self.status.showMessage(f"已连接 {port} @ {baud}")
        return True

    def _close_serial(self):
        if self._reader:
            self._reader.stop()
            self._reader.wait(500)
            self._reader = None
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        # 停止周期发送，避免未连接时持续触发
        try:
            self._periodic_timer.stop()
            self.periodic_chk.blockSignals(True)
            self.periodic_chk.setChecked(False)
            self.periodic_chk.blockSignals(False)
        except Exception:
            pass
        self.status.showMessage("已断开")

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        self._close_serial()
        return super().closeEvent(event)

    # 发送
    def _send_bytes(self, data: bytes):
        if not self._ser or not self._ser.is_open:
            # 周期模式下静默返回，避免弹窗阻塞
            if hasattr(self, 'periodic_chk') and self.periodic_chk.isChecked():
                return
            # 使用状态栏提示而非弹窗，避免阻塞窗口关闭
            if hasattr(self, 'status'):
                self.status.showMessage("未连接，无法发送。请先连接串口。", 3000)
            return
        try:
            self._ser.write(data)
            self.status.showMessage(f"已发送 {len(data)} 字节")
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "发送失败", str(e))

    def _send_line(self):
        text = self.send_line.text()
        if not text:
            return
        if self.hex_send_chk.isChecked():
            try:
                data = parse_hex_string(text)
            except Exception as e:
                QtWidgets.QMessageBox.warning(self, "HEX 解析错误", str(e))
                return
        else:
            data = text.encode("utf-8", errors="replace")
        self._send_bytes(data)

    def _send_assembled(self):
        try:
            payload = self._build_packet_bytes()
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "组包错误", str(e))
            return
        self._send_bytes(payload)

    def _build_packet_bytes(self) -> bytes:
        prefix_hex = self.prefix_line.text()
        suffix_hex = self.suffix_line.text()
        prefix = parse_hex_string(prefix_hex) if prefix_hex else b""
        suffix = parse_hex_string(suffix_hex) if suffix_hex else b""
        # 构建中间数据：每个字段可设置自身的前置HEX
        little = self.send_endian_combo.currentText() == "小端"
        chunks = []
        for idx, row in enumerate(getattr(self, '_field_rows', [])):
            # 行内前置HEX
            pre_txt = row.get('pre_hex_edit').text().strip() if row.get('pre_hex_edit') else ''
            if pre_txt:
                chunks.append(parse_hex_string(pre_txt))
            t = row['type_combo'].currentText()
            if t == 'hex':
                txt = row['hex_edit'].text().strip()
                if txt:
                    chunks.append(parse_hex_string(txt))
            elif t == 'int8':
                v = int(row['int_spin'].value())
                try:
                    b = struct.pack('b', v)
                except Exception:
                    raise ValueError(f"int8 超出范围: {v}")
                chunks.append(b)
            else:  # float32
                v = float(row['float_spin'].value())
                chunks.append(float_to_bytes(v, little_endian=little))
        middle = b"".join(chunks)
        return prefix + middle + suffix

    # 字段列表：添加/删除/清空与联动
    def _init_presets(self):
        # 预设默认仅包含“无”，用户可在“编辑预设”自行配置
        self._int_presets = [("无", None)]
        self._float_presets = [("无", None)]

    def _load_presets_from_settings(self):
        try:
            s = QtCore.QSettings("SerialStudioPy", "SerialStudio")
            ints = s.value("presets/int8", None)
            flts = s.value("presets/float32", None)
            if isinstance(ints, list) and all(isinstance(it, list) and len(it) == 2 for it in ints):
                self._int_presets = [(str(name), (None if val == "__NONE__" else int(val))) for name, val in ints]
            if isinstance(flts, list) and all(isinstance(it, list) and len(it) == 2 for it in flts):
                self._float_presets = [(str(name), (None if val == "__NONE__" else float(val))) for name, val in flts]
        except Exception:
            pass

    def _save_presets_to_settings(self):
        try:
            s = QtCore.QSettings("SerialStudioPy", "SerialStudio")
            ints = [[name, "__NONE__" if val is None else int(val)] for name, val in self._int_presets]
            flts = [[name, "__NONE__" if val is None else float(val)] for name, val in self._float_presets]
            s.setValue("presets/int8", ints)
            s.setValue("presets/float32", flts)
        except Exception:
            pass

    def _reapply_presets_to_rows(self):
        for row in getattr(self, '_field_rows', []):
            combo = row.get('preset_combo')
            if combo is None:
                continue
            current_text = combo.currentText() if combo.count() > 0 else None
            combo.blockSignals(True)
            combo.clear()
            items = self._int_presets if row['type_combo'].currentText() == 'int8' else self._float_presets
            for text, val in items:
                combo.addItem(text, val)
            if current_text:
                idx = combo.findText(current_text)
                combo.setCurrentIndex(idx if idx >= 0 else 0)
            combo.blockSignals(False)

    def _show_edit_presets(self):
        dlg = PresetEditorDialog(self._int_presets, self._float_presets, self)
        if dlg.exec() == QtWidgets.QDialog.DialogCode.Accepted:
            self._int_presets, self._float_presets = dlg.get_presets()
            self._save_presets_to_settings()
            self._reapply_presets_to_rows()

    def _add_field_row(self, init_type: str = 'int8'):
        row_widget = QtWidgets.QWidget()
        grid = QtWidgets.QGridLayout(row_widget)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(6)

        type_combo = QtWidgets.QComboBox()
        type_combo.addItems(['int8', 'float32', 'hex'])
        type_combo.setCurrentText('int8' if init_type not in ('int8', 'float32', 'hex') else init_type)

        # int8 控件
        i_spin = QtWidgets.QSpinBox()
        i_spin.setRange(-128, 127)
        i_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        i_slider.setRange(-128, 127)

        # float 控件
        f_spin = QtWidgets.QDoubleSpinBox()
        f_spin.setRange(-1000.0, 1000.0)
        f_spin.setDecimals(3)
        f_spin.setSingleStep(0.1)
        f_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        f_slider.setRange(0, 1000)
        f_slider.setValue(500)

        preset_combo = QtWidgets.QComboBox()
        # hex 文本编辑
        hex_edit = QtWidgets.QLineEdit()
        hex_edit.setPlaceholderText("HEX，如 AA BB CC")
        # 行内前置HEX
        pre_hex_edit = QtWidgets.QLineEdit()
        pre_hex_edit.setPlaceholderText("前置HEX(可选)")
        remove_btn = QtWidgets.QPushButton("删除")

        # 布局：类型 | 值 | 滑条 | 预设 | 删除
        grid.addWidget(type_combo, 0, 0)
        grid.addWidget(i_spin, 0, 1)
        grid.addWidget(i_slider, 0, 2)
        grid.addWidget(preset_combo, 0, 3)
        grid.addWidget(pre_hex_edit, 0, 4)
        grid.addWidget(remove_btn, 0, 5)
        grid.addWidget(hex_edit, 0, 1, 1, 2)

        # 信号联动
        def _i_slider_changed(val):
            i_spin.blockSignals(True)
            i_spin.setValue(val)
            i_spin.blockSignals(False)

        def _i_spin_changed(val):
            i_slider.blockSignals(True)
            i_slider.setValue(val)
            i_slider.blockSignals(False)

        i_slider.valueChanged.connect(_i_slider_changed)
        i_spin.valueChanged.connect(_i_spin_changed)

        def _f_slider_changed(val):
            fmin, fmax = f_spin.minimum(), f_spin.maximum()
            v = fmin + (fmax - fmin) * (val / 1000.0)
            f_spin.blockSignals(True)
            f_spin.setValue(v)
            f_spin.blockSignals(False)

        def _f_spin_changed(val):
            fmin, fmax = f_spin.minimum(), f_spin.maximum()
            if fmax == fmin:
                pos = 0
            else:
                pos = int(1000 * (clamp(val, fmin, fmax) - fmin) / (fmax - fmin))
            f_slider.blockSignals(True)
            f_slider.setValue(pos)
            f_slider.blockSignals(False)

        f_slider.valueChanged.connect(_f_slider_changed)
        f_spin.valueChanged.connect(_f_spin_changed)

        # 预设联动
        def _populate_presets(t: str):
            preset_combo.blockSignals(True)
            preset_combo.clear()
            items = self._int_presets if t == 'int8' else (self._float_presets if t == 'float32' else [("无", None)])
            for text, val in items:
                preset_combo.addItem(text, val)
            preset_combo.blockSignals(False)

        def _preset_changed(_idx):
            val = preset_combo.currentData()
            if val is None:
                return
            if type_combo.currentText() == 'int8':
                i_spin.setValue(int(val))
            else:
                f_spin.setValue(float(val))

        preset_combo.currentIndexChanged.connect(_preset_changed)

        def _type_changed(_):
            t = type_combo.currentText()
            _populate_presets(t)
            is_int = (t == 'int8')
            is_float = (t == 'float32')
            is_hex = (t == 'hex')
            i_spin.setVisible(is_int)
            i_slider.setVisible(is_int)
            f_spin.setVisible(is_float)
            f_slider.setVisible(is_float)
            hex_edit.setVisible(is_hex)
            # 预设仅对 int/float 显示
            preset_combo.setVisible(is_int or is_float)

        type_combo.currentIndexChanged.connect(_type_changed)
        _type_changed(None)

        # 删除行
        def _remove():
            self._remove_field_row(row_widget)

        remove_btn.clicked.connect(_remove)

        # 保存行引用
        row = {
            'widget': row_widget,
            'type_combo': type_combo,
            'int_spin': i_spin,
            'int_slider': i_slider,
            'float_spin': f_spin,
            'float_slider': f_slider,
            'preset_combo': preset_combo,
            'hex_edit': hex_edit,
            'pre_hex_edit': pre_hex_edit,
        }
        self._field_rows.append(row)
        self.fields_layout.addWidget(row_widget)

    def _remove_field_row(self, row_widget: QtWidgets.QWidget):
        # 从布局移除并销毁
        for i, row in enumerate(list(self._field_rows)):
            if row.get('widget') is row_widget:
                self._field_rows.pop(i)
                break
        row_widget.setParent(None)
        row_widget.deleteLater()

    def _clear_all_field_rows(self):
        for row in list(self._field_rows):
            w = row.get('widget')
            if w is not None:
                w.setParent(None)
                w.deleteLater()
        self._field_rows.clear()

    # 旧：中间HEX模式已取消，保留字段编辑始终可用

    # 周期发送
    def _on_periodic_toggled(self, checked: bool):
        if checked:
            # 仅在已连接时允许启动
            if not self._ser or not self._ser.is_open:
                if hasattr(self, 'status'):
                    self.status.showMessage("未连接，无法开启周期发送。", 3000)
                self.periodic_chk.blockSignals(True)
                self.periodic_chk.setChecked(False)
                self.periodic_chk.blockSignals(False)
                return
            self._periodic_timer.start(int(self.periodic_interval_spin.value()))
            # 立即发送一次
            self._send_assembled()
        else:
            self._periodic_timer.stop()

    def _on_periodic_interval_changed(self, _v: int):
        if self.periodic_chk.isChecked():
            self._periodic_timer.start(int(self.periodic_interval_spin.value()))

        

    # 接收
    @QtCore.pyqtSlot(bytes)
    def _on_data_received(self, data: bytes):
        if self.hex_display_chk.isChecked():
            s = bytes_to_hex(data)
            # HEX 模式逐块换行，避免超长单行不可见
            s = s + "\n"
        else:
            try:
                s = data.decode("utf-8")
            except Exception:
                s = data.decode("latin-1", errors="replace")
        # 缓存文本，定时批量刷新，降低 UI 频率
        if s:
            self._recv_buffer.append(s)

    @QtCore.pyqtSlot(object)
    def _on_parsed_values(self, values: list):
        # 确保通道数量匹配
        if len(values) != self._channel_count:
            # 自动调整或忽略，当前选择忽略
            return
        self._sample_idx += 1
        for ch, v in enumerate(values):
            self._channel_data[ch].append(float(v))
        # 实时刷新由定时器统一节流处理

    @QtCore.pyqtSlot(str)
    def _on_reader_error(self, msg: str):
        QtWidgets.QMessageBox.critical(self, "串口错误", msg)
        self._close_serial()
        self.connect_btn.setChecked(False)
        self.connect_btn.setText("连接")

    def _on_clear_plot_clicked(self):
        # 清空曲线和缓存
        self._sample_idx = 0
        for ch in range(self._channel_count):
            self._channel_data[ch].clear()
            self._channel_curves[ch].clear()

    def _clear_plot(self):
        self._sample_idx = 0
        for ch in range(self._channel_count):
            self._channel_data[ch].clear()
            self._channel_curves[ch].clear()

    # 解析配置
    def _apply_parse_config_to_thread(self):
        if not self._reader:
            return
        enabled = self.parse_enable_chk.isChecked()
        little = self.parse_endian_combo.currentText() == "小端"
        # 包尾
        tail_text = self.tail_line.text().strip()
        try:
            tail = parse_hex_string(tail_text) if tail_text else b""
        except Exception:
            tail = b""

        channels = int(self.ch_count_spin.value())
        self._reader.set_parse_enabled(enabled)
        self._reader.set_parse_config(tail, channels, little)

    # Hook UI changes to parse config updates
    def showEvent(self, event: QtGui.QShowEvent) -> None:
        self.parse_enable_chk.toggled.connect(lambda _:
            self._apply_parse_config_to_thread())
        self.parse_endian_combo.currentIndexChanged.connect(lambda _:
            self._apply_parse_config_to_thread())
        self.tail_line.textChanged.connect(lambda _:
            self._apply_parse_config_to_thread())
        self.ch_count_spin.valueChanged.connect(lambda _:
            self._apply_parse_config_to_thread())
        # 初始尺寸：侧边栏固定较窄，右侧给波形
        w = self.width()
        try:
            self.main_splitter.setSizes([min(380, int(w*0.26)), max(1, int(w*0.74))])
        except Exception:
            pass
        return super().showEvent(event)

    # 多通道曲线、数据结构
    def _setup_channels(self, count: int):
        # 清除旧曲线
        for c in self._channel_curves:
            try:
                self.plot.removeItem(c)
            except Exception:
                pass
        self._channel_curves.clear()
        max_points = int(self.max_points_spin.value()) if hasattr(self, 'max_points_spin') else 2000
        self._channel_data = [deque(maxlen=max_points) for _ in range(count)]
        self._channel_count = count
        # 准备颜色列表
        palette = [
            (231, 76, 60),    # 红
            (52, 152, 219),   # 蓝
            (46, 204, 113),   # 绿
            (241, 196, 15),   # 黄
            (155, 89, 182),   # 紫
            (26, 188, 156),   # 青
            (230, 126, 34),   # 橙
            (149, 165, 166),  # 灰
        ]
        for i in range(count):
            color = palette[i % len(palette)]
            pen = pg.mkPen(color, width=2)
            curve = self.plot.plot(pen=pen, name=self._curve_name(i))
            # 性能优化：视图裁剪 + 自动下采样
            try:
                curve.setClipToView(True)
            except Exception:
                pass
            for method_name, kwargs in (
                ("setDownsampling", {"auto": True, "method": "peak"}),
                ("setAutoDownsample", {"auto": True}),
            ):
                try:
                    getattr(curve, method_name)(**kwargs)
                    break
                except Exception:
                    continue
            self._channel_curves.append(curve)

    def _on_channel_count_changed(self, n: int):
        count = int(n)
        self._rebuild_alias_inputs(count)
        self._setup_channels(count)
        self._sample_idx = 0
        self._apply_parse_config_to_thread()
        self._build_auto_range_target_options()

    def _on_max_points_changed(self, n: int):
        new_max = int(n)
        for i in range(len(self._channel_data)):
            old = self._channel_data[i]
            if len(old) > new_max:
                start = len(old) - new_max
                data = list(islice(old, start, len(old)))
            else:
                data = list(old)
            self._channel_data[i] = deque(data, maxlen=new_max)
        # 刷新一次显示
        for ch in range(self._channel_count):
            ys = list(self._channel_data[ch])
            if not ys:
                self._channel_curves[ch].clear()
                continue
            # X 使用索引 0..N-1，缩放时不滑动
            xs = list(range(len(ys)))
            self._channel_curves[ch].setData(xs, ys)
        # 重新设置 X 轴范围以满幅显示
        self._set_xrange_fill()

    # 菜单与窗口大小控制
    def _build_menu(self):
        mb = self.menuBar()
        view_menu = mb.addMenu("视图")

        act_plot_only = QtGui.QAction("仅显示波形", self, checkable=True)
        act_plot_only.toggled.connect(self._toggle_plot_only)
        view_menu.addAction(act_plot_only)

        act_fullscreen = QtGui.QAction("全屏", self, checkable=True)
        act_fullscreen.toggled.connect(self._toggle_fullscreen)
        view_menu.addAction(act_fullscreen)

        act_max = QtGui.QAction("最大化", self)
        act_max.triggered.connect(self.showMaximized)
        view_menu.addAction(act_max)

        act_normal = QtGui.QAction("还原默认大小", self)
        act_normal.triggered.connect(lambda: self._resize_default())
        view_menu.addAction(act_normal)

        act_set_size = QtGui.QAction("设置窗口大小…", self)
        act_set_size.triggered.connect(self._show_set_window_size_dialog)
        view_menu.addAction(act_set_size)

    def _toggle_plot_only(self, enabled: bool):
        # 仅显示波形：隐藏侧边栏
        self.side_container.setVisible(not enabled)
        if enabled:
            self.main_splitter.setSizes([0, max(1, self.width()-50)])
        else:
            w = self.width()
            self.main_splitter.setSizes([min(380, int(w*0.26)), max(1, int(w*0.74))])

    def _toggle_fullscreen(self, enabled: bool):
        if enabled:
            self.showFullScreen()
        else:
            self.showNormal()

    def _resize_default(self):
        self.showNormal()
        self.resize(1600, 900)
        w = self.width()
        self.main_splitter.setSizes([min(380, int(w*0.26)), max(1, int(w*0.74))])

    def _show_set_window_size_dialog(self):
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("设置窗口大小")
        form = QtWidgets.QFormLayout(dlg)
        w_spin = QtWidgets.QSpinBox()
        h_spin = QtWidgets.QSpinBox()
        w_spin.setRange(400, 4000)
        h_spin.setRange(300, 3000)
        w_spin.setValue(self.width())
        h_spin.setValue(self.height())
        form.addRow("宽度", w_spin)
        form.addRow("高度", h_spin)
        btn_box = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.StandardButton.Ok | QtWidgets.QDialogButtonBox.StandardButton.Cancel
        )
        form.addRow(btn_box)
        btn_box.accepted.connect(dlg.accept)
        btn_box.rejected.connect(dlg.reject)
        if dlg.exec() == QtWidgets.QDialog.DialogCode.Accepted:
            self.showNormal()
            self.resize(int(w_spin.value()), int(h_spin.value()))
            w = self.width()
            self.main_splitter.setSizes([min(380, int(w*0.26)), max(1, int(w*0.74))])

    # 文本接收节流刷新
    def _flush_recv_text(self):
        if not self._recv_buffer:
            return
        text = "".join(self._recv_buffer)
        self._recv_buffer.clear()
        self.recv_text.moveCursor(QtGui.QTextCursor.MoveOperation.End)
        # QPlainTextEdit 支持 insertPlainText
        try:
            self.recv_text.insertPlainText(text)
        except Exception:
            # 兜底：使用 appendPlainText
            self.recv_text.appendPlainText(text)
        if self.auto_scroll_chk.isChecked():
            self.recv_text.moveCursor(QtGui.QTextCursor.MoveOperation.End)

    # 曲线节流刷新
    def _update_plot(self):
        if self.pause_plot_chk.isChecked():
            return
        # 计算全局最长长度与时间轴
        max_len = 0
        for ch in range(self._channel_count):
            if len(self._channel_data[ch]) > max_len:
                max_len = len(self._channel_data[ch])
        x = self._ensure_time_axis(max_len) if max_len > 0 else None
        for ch in range(self._channel_count):
            ys = list(self._channel_data[ch])
            if not ys:
                self._channel_curves[ch].clear()
                continue
            if x is not None:
                self._channel_curves[ch].setData(x=x[: len(ys)], y=ys)
            else:
                self._channel_curves[ch].setData(y=ys)
        # 首次绘制后做一次自动调节，随后锁定 X
        if not self._initial_autorange_done:
            self._auto_range_plot()
            self._initial_autorange_done = True
        # 满幅显示：X 始终覆盖当前可见样本（不超过最大样本）
        self._set_xrange_fill()

    def _on_pause_plot_toggled(self, paused: bool):
        if paused:
            self._plot_timer.stop()
        else:
            self._plot_timer.start()

    def _auto_range_plot(self):
        # X 轴按当前数据长度满幅显示；Y 轴针对选择通道进行自动调节（向量化加速）
        try:
            self._set_xrange_fill()
            idx = self.auto_range_target.currentIndex() if hasattr(self, 'auto_range_target') else 0
            ymin = None
            ymax = None
            if idx <= 0:
                # 全部通道
                arrays = []
                for ch in range(self._channel_count):
                    if self._channel_data[ch]:
                        arrays.append(np.fromiter(self._channel_data[ch], dtype=float))
                if arrays:
                    ycat = np.concatenate(arrays)
                    ymin = float(np.nanmin(ycat))
                    ymax = float(np.nanmax(ycat))
            else:
                ch = idx - 1
                if self._channel_data[ch]:
                    yarr = np.fromiter(self._channel_data[ch], dtype=float)
                    ymin = float(np.nanmin(yarr))
                    ymax = float(np.nanmax(yarr))
            if ymin is None or ymax is None:
                ymin, ymax = -1.0, 1.0
            if abs(ymax - ymin) < 1e-12:
                pad = 1.0 if abs(ymax) < 1e-3 else 0.1 * abs(ymax)
                ymin -= pad
                ymax += pad
            self.plot.setYRange(float(ymin), float(ymax), padding=0.05)
        except Exception:
            pass

    # 满幅显示：X 范围为 [0, (n-1)*dt]，n 为当前显示样本数（不超过最大样本）
    def _set_xrange_fill(self):
        try:
            n = 0
            for ch in range(self._channel_count):
                n = max(n, len(self._channel_data[ch]))
            n = max(1, min(int(self.max_points_spin.value()), n))
            dt = self._get_dt()
            total_t = (n - 1) * dt
            # 仅在变化时更新，减少重绘
            last = getattr(self, "_last_x_span", None)
            if last is None or abs(last - total_t) > 1e-12:
                self._last_x_span = total_t
                self.plot.setXRange(0.0, float(total_t), padding=0)
        except Exception:
            pass


class PresetEditorDialog(QtWidgets.QDialog):
    def __init__(self, int_presets, float_presets, parent=None):
        super().__init__(parent)
        self.setWindowTitle("编辑预设")
        layout = QtWidgets.QVBoxLayout(self)
        self.tabs = QtWidgets.QTabWidget()
        layout.addWidget(self.tabs)

        # int8 表
        self.table_int = QtWidgets.QTableWidget(0, 2)
        self.table_int.setHorizontalHeaderLabels(["名称", "值(-128..127)"])
        self.table_int.horizontalHeader().setStretchLastSection(True)
        self.tabs.addTab(self.table_int, "int8")

        # float32 表
        self.table_flt = QtWidgets.QTableWidget(0, 2)
        self.table_flt.setHorizontalHeaderLabels(["名称", "值(float)"])
        self.table_flt.horizontalHeader().setStretchLastSection(True)
        self.tabs.addTab(self.table_flt, "float32")

        # 按钮
        btns = QtWidgets.QHBoxLayout()
        self.btn_add = QtWidgets.QPushButton("添加")
        self.btn_del = QtWidgets.QPushButton("删除所选")
        btns.addWidget(self.btn_add)
        btns.addWidget(self.btn_del)
        btns.addStretch(1)
        layout.addLayout(btns)

        box = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.StandardButton.Ok | QtWidgets.QDialogButtonBox.StandardButton.Cancel
        )
        layout.addWidget(box)
        box.accepted.connect(self.accept)
        box.rejected.connect(self.reject)

        self.btn_add.clicked.connect(self._add_row)
        self.btn_del.clicked.connect(self._del_selected)

        # 初始化表格数据
        self._load_table(self.table_int, int_presets, is_int=True)
        self._load_table(self.table_flt, float_presets, is_int=False)

    def _load_table(self, table, presets, is_int: bool):
        table.setRowCount(0)
        # 确保有一个“无”
        found_none = any(val is None for _, val in presets)
        rows = list(presets)
        if not found_none:
            rows.insert(0, ("无", None))
        for name, val in rows:
            r = table.rowCount()
            table.insertRow(r)
            name_item = QtWidgets.QTableWidgetItem(str(name))
            val_item = QtWidgets.QTableWidgetItem("" if val is None else str(val))
            table.setItem(r, 0, name_item)
            table.setItem(r, 1, val_item)

    def _add_row(self):
        table = self._current_table()
        r = table.rowCount()
        table.insertRow(r)
        table.setItem(r, 0, QtWidgets.QTableWidgetItem("名称"))
        table.setItem(r, 1, QtWidgets.QTableWidgetItem(""))

    def _del_selected(self):
        table = self._current_table()
        sel = table.selectionModel().selectedRows()
        for idx in sorted([i.row() for i in sel], reverse=True):
            # 保留至少一行（可删除“无”之外的行）
            if table.item(idx, 0) and table.item(idx, 0).text().strip() == "无":
                continue
            table.removeRow(idx)

    def _current_table(self):
        return self.table_int if self.tabs.currentIndex() == 0 else self.table_flt

    def get_presets(self):
        def collect(table, is_int):
            out = []
            for r in range(table.rowCount()):
                name_item = table.item(r, 0)
                val_item = table.item(r, 1)
                name = (name_item.text() if name_item else "").strip() or "无"
                txt = (val_item.text() if val_item else "").strip()
                if not txt:
                    val = None
                else:
                    try:
                        val = int(txt) if is_int else float(txt)
                    except Exception:
                        val = None
                out.append((name, val))
            # 确保“无”在首位
            out.sort(key=lambda p: (0 if p[1] is None else 1, p[0]))
            return out
        return collect(self.table_int, True), collect(self.table_flt, False)
def main():
    app = QtWidgets.QApplication(sys.argv)
    # nicer plotting style on HiDPI
    # 性能优先：关闭抗锯齿（显著减少高密度时卡顿）
    pg.setConfigOptions(antialias=False)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
