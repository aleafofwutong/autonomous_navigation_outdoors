#!/usr/bin/python3
"""Desktop control panel for live Nav2 MPPI parameter tuning."""

import argparse
import sys
from dataclasses import dataclass
from typing import Dict, Tuple, Union

import rclpy
from rcl_interfaces.msg import Parameter as ParameterMessage
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import (
    QApplication,
    QAbstractItemView,
    QDoubleSpinBox,
    QHeaderView,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QStyle,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QHBoxLayout,
    QWidget,
)


Number = Union[int, float]


@dataclass(frozen=True)
class ParameterSpec:
    name: str
    label: str
    group: str
    typical: Number
    minimum: Number
    maximum: Number
    step: Number
    description: str

    @property
    def integer(self) -> bool:
        return isinstance(self.typical, int)


PARAMETERS: Tuple[ParameterSpec, ...] = (
    ParameterSpec('controller_frequency', '控制频率', '控制循环', 10.0, 2.0, 30.0, 1.0, '局部控制器每秒计算次数。'),
    ParameterSpec('failure_tolerance', '瞬时失败容忍', '控制循环', 0.5, 0.0, 2.0, 0.05, '短暂无法生成速度指令时允许继续的秒数。'),
    ParameterSpec('progress_checker.required_movement_radius', '进展位移', '进展检查', 0.10, 0.02, 0.50, 0.01, '在时间窗口内判定为有进展所需的最小位移。'),
    ParameterSpec('progress_checker.movement_time_allowance', '进展窗口', '进展检查', 15.0, 3.0, 60.0, 1.0, '允许机器人完成进展位移的时间。'),
    ParameterSpec('FollowPath.time_steps', '预测步数', 'MPPI 预算', 22, 10, 60, 1, '预测轨迹包含的离散时间步。'),
    ParameterSpec('FollowPath.model_dt', '预测步长', 'MPPI 预算', 0.10, 0.03, 0.20, 0.01, '每个预测步对应的秒数。'),
    ParameterSpec('FollowPath.batch_size', '采样批量', 'MPPI 预算', 600, 100, 5000, 100, '每次迭代采样的候选轨迹数量。'),
    ParameterSpec('FollowPath.iteration_count', '迭代次数', 'MPPI 预算', 2, 1, 5, 1, '每个控制周期的优化迭代次数。'),
    ParameterSpec('FollowPath.temperature', '采样温度', 'MPPI 采样', 0.30, 0.05, 2.0, 0.05, '候选轨迹权重分布的平滑程度。'),
    ParameterSpec('FollowPath.gamma', '控制代价', 'MPPI 采样', 0.015, 0.001, 0.10, 0.001, '控制噪声与轨迹代价之间的权衡。'),
    ParameterSpec('FollowPath.vx_max', '最大前进速度', '运动约束', 0.35, 0.05, 1.50, 0.05, 'DiffDrive 最大前向线速度，单位 m/s。'),
    ParameterSpec('FollowPath.vx_min', '最大倒车速度', '运动约束', -0.15, -1.00, 0.0, 0.05, 'DiffDrive 最小线速度，负值允许倒车。'),
    ParameterSpec('FollowPath.wz_max', '最大角速度', '运动约束', 0.80, 0.10, 3.00, 0.10, '最大偏航角速度，单位 rad/s。'),
    ParameterSpec('FollowPath.vx_std', '线速度采样方差', 'MPPI 采样', 0.18, 0.02, 1.00, 0.02, '线速度噪声的标准差。'),
    ParameterSpec('FollowPath.wz_std', '角速度采样方差', 'MPPI 采样', 0.40, 0.05, 2.00, 0.05, '角速度噪声的标准差。'),
    ParameterSpec('FollowPath.ObstaclesCritic.repulsion_weight', '障碍排斥权重', '障碍代价', 1.5, 0.1, 10.0, 0.1, '远离障碍和膨胀区的软代价。'),
    ParameterSpec('FollowPath.ObstaclesCritic.critical_weight', '临界障碍权重', '障碍代价', 20.0, 1.0, 100.0, 1.0, '接近碰撞时的高代价。'),
    ParameterSpec('FollowPath.ObstaclesCritic.collision_margin_distance', '额外碰撞余量', '障碍代价', 0.10, 0.0, 0.50, 0.01, '机器人 footprint 外额外保留的距离，单位 m。'),
    ParameterSpec('FollowPath.PathFollowCritic.cost_weight', '路径跟随权重', '路径代价', 5.0, 0.0, 30.0, 0.5, '沿全局路径向前推进的权重。'),
    ParameterSpec('FollowPath.PathAlignCritic.cost_weight', '路径对齐权重', '路径代价', 8.0, 0.0, 30.0, 0.5, '局部轨迹与全局路径方向对齐的权重。'),
    ParameterSpec('FollowPath.GoalCritic.cost_weight', '终点位置权重', '终点代价', 5.0, 0.0, 30.0, 0.5, '接近终点时收敛到目标位置的权重。'),
    ParameterSpec('FollowPath.GoalAngleCritic.cost_weight', '终点朝向权重', '终点代价', 3.0, 0.0, 30.0, 0.5, '接近终点时满足目标朝向的权重。'),
    ParameterSpec('FollowPath.PreferForwardCritic.cost_weight', '前进偏好权重', '运动偏好', 1.0, 0.0, 20.0, 0.5, '惩罚倒车；过大会降低狭窄区域脱困能力。'),
)


def sample_budget(values: Dict[str, Number]) -> int:
    return int(
        values['FollowPath.time_steps']
        * values['FollowPath.batch_size']
        * values['FollowPath.iteration_count']
    )


class ParameterServiceNode(Node):
    def __init__(self, remote_node: str):
        super().__init__('local_planner_tuner')
        prefix = remote_node.rstrip('/')
        self.get_client = self.create_client(GetParameters, prefix + '/get_parameters')
        self.set_client = self.create_client(SetParameters, prefix + '/set_parameters')
        self.state_client = self.create_client(GetState, prefix + '/get_state')
        self.change_state_client = self.create_client(ChangeState, prefix + '/change_state')


def restart_transition_plan(state_id: int):
    """Return lifecycle transitions needed to rebuild the controller plugin."""
    if state_id == State.PRIMARY_STATE_ACTIVE:
        return (
            (Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE),
            (Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED),
            (Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE),
            (Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE),
        )
    if state_id == State.PRIMARY_STATE_INACTIVE:
        return (
            (Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED),
            (Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE),
        )
    return ()


class LocalPlannerTuner(QMainWindow):
    def __init__(self, remote_node: str):
        super().__init__()
        self.remote_node = remote_node
        self.ros_node = ParameterServiceNode(remote_node)
        self.editors: Dict[str, Union[QSpinBox, QDoubleSpinBox]] = {}
        self.dirty = set()
        self.read_pending = False
        self.initial_read_complete = False
        self.lifecycle_busy = False
        self._restart_transitions = ()
        self._restart_index = 0
        self._original_state_id = None
        self._parameters_written = False
        self._restart_failures = []
        self.setWindowTitle('Nav2 局部规划器调参面板')
        self.resize(1180, 760)
        self._build_ui()

        self.spin_timer = QTimer(self)
        self.spin_timer.timeout.connect(self._spin_ros)
        self.spin_timer.start(20)
        self.connection_timer = QTimer(self)
        self.connection_timer.timeout.connect(self._poll_connection)
        self.connection_timer.start(800)

    def _build_ui(self):
        root = QWidget()
        root.setObjectName('root')
        layout = QVBoxLayout(root)
        layout.setContentsMargins(22, 18, 22, 18)
        layout.setSpacing(12)

        title = QLabel('Nav2 局部规划器调参')
        title.setObjectName('title')
        subtitle = QLabel(
            '目标节点：%s    应用时会先中断当前规划，重建 controller_server，再恢复原生命周期状态。'
            % self.remote_node
        )
        subtitle.setObjectName('subtitle')
        layout.addWidget(title)
        layout.addWidget(subtitle)

        toolbar = QHBoxLayout()
        self.read_button = QPushButton('读取当前')
        self.read_button.setIcon(self.style().standardIcon(QStyle.SP_BrowserReload))
        self.read_button.clicked.connect(self.read_current)
        self.reset_button = QPushButton('恢复常用值')
        self.reset_button.setIcon(self.style().standardIcon(QStyle.SP_DialogResetButton))
        self.reset_button.clicked.connect(self.reset_typical)
        self.apply_button = QPushButton('中断并重启后应用')
        self.apply_button.setObjectName('applyButton')
        self.apply_button.setIcon(self.style().standardIcon(QStyle.SP_DialogApplyButton))
        self.apply_button.clicked.connect(self.apply_changes)
        toolbar.addWidget(self.read_button)
        toolbar.addWidget(self.reset_button)
        toolbar.addStretch(1)
        self.budget_label = QLabel()
        self.budget_label.setObjectName('budget')
        toolbar.addWidget(self.budget_label)
        toolbar.addWidget(self.apply_button)
        layout.addLayout(toolbar)

        self.table = QTableWidget(len(PARAMETERS), 6)
        self.table.setHorizontalHeaderLabels(
            ('分组', '参数', '当前 / 设定值', '常用值', '参考最小值', '参考最大值')
        )
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        header.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(5, QHeaderView.ResizeToContents)

        for row, spec in enumerate(PARAMETERS):
            self._set_text(row, 0, spec.group)
            self._set_text(row, 1, spec.label, spec.name + '\n' + spec.description)
            editor = self._make_editor(spec)
            self.editors[spec.name] = editor
            self.table.setCellWidget(row, 2, editor)
            self._set_text(row, 3, self._format(spec.typical))
            self._set_text(row, 4, self._format(spec.minimum))
            self._set_text(row, 5, self._format(spec.maximum))
        self.table.resizeRowsToContents()
        layout.addWidget(self.table, 1)

        self.status_label = QLabel('等待连接 %s ...' % self.remote_node)
        self.status_label.setObjectName('status')
        layout.addWidget(self.status_label)
        self.setCentralWidget(root)
        self._update_budget()
        self._apply_style()

    def _set_text(self, row: int, column: int, text: str, tooltip: str = ''):
        item = QTableWidgetItem(text)
        item.setToolTip(tooltip)
        item.setTextAlignment(Qt.AlignVCenter | Qt.AlignLeft)
        self.table.setItem(row, column, item)

    def _make_editor(self, spec: ParameterSpec):
        if spec.integer:
            editor = QSpinBox()
            editor.setRange(int(spec.minimum), int(spec.maximum))
            editor.setSingleStep(int(spec.step))
            editor.setValue(int(spec.typical))
        else:
            editor = QDoubleSpinBox()
            editor.setDecimals(3)
            editor.setRange(float(spec.minimum), float(spec.maximum))
            editor.setSingleStep(float(spec.step))
            editor.setValue(float(spec.typical))
        editor.setKeyboardTracking(False)
        editor.setToolTip(spec.name + '\n' + spec.description)
        editor.valueChanged.connect(
            lambda _value, name=spec.name: self._mark_dirty(name)
        )
        return editor

    def _mark_dirty(self, name: str):
        self.dirty.add(name)
        self._update_budget()
        self.apply_button.setText('中断并重启后应用 (%d)' % len(self.dirty))

    def _values(self) -> Dict[str, Number]:
        return {name: editor.value() for name, editor in self.editors.items()}

    def _update_budget(self):
        values = self._values()
        horizon = values['FollowPath.time_steps'] * values['FollowPath.model_dt']
        budget = sample_budget(values)
        self.budget_label.setText('预测 %.2f s  |  每周期采样 %s' % (horizon, f'{budget:,}'))
        self.budget_label.setProperty('warning', budget > 40000)
        self.budget_label.style().unpolish(self.budget_label)
        self.budget_label.style().polish(self.budget_label)

    def _poll_connection(self):
        connected = (
            self.ros_node.get_client.service_is_ready()
            and self.ros_node.set_client.service_is_ready()
        )
        lifecycle_ready = (
            self.ros_node.state_client.service_is_ready()
            and self.ros_node.change_state_client.service_is_ready()
        )
        self.read_button.setEnabled(connected and not self.read_pending and not self.lifecycle_busy)
        self.reset_button.setEnabled(not self.lifecycle_busy)
        self.apply_button.setEnabled(
            connected and lifecycle_ready and bool(self.dirty) and not self.lifecycle_busy
        )
        if self.lifecycle_busy:
            return
        if connected and not self.initial_read_complete and not self.read_pending:
            self.read_current()
        elif not connected:
            self.status_label.setText(
                '未连接：请先启动 Nav2 controller_server；当前显示常用参考值。'
            )
            self.status_label.setProperty('state', 'warning')
            self._refresh_status_style()
        elif not lifecycle_ready:
            self.status_label.setText(
                '参数服务已连接，但 controller_server 生命周期服务不可用。'
            )
            self.status_label.setProperty('state', 'warning')
            self._refresh_status_style()

    def _spin_ros(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0.0)

    def read_current(self):
        if not self.ros_node.get_client.service_is_ready():
            return
        self.read_pending = True
        self.read_button.setEnabled(False)
        request = GetParameters.Request()
        request.names = [spec.name for spec in PARAMETERS]
        future = self.ros_node.get_client.call_async(request)
        future.add_done_callback(self._read_finished)
        self.status_label.setText('正在读取运行时参数...')

    def _read_finished(self, future):
        self.read_pending = False
        try:
            response = future.result()
        except Exception as error:
            self._set_error('读取失败：%s' % error)
            return
        loaded = 0
        for spec, value in zip(PARAMETERS, response.values):
            if value.type == ParameterType.PARAMETER_INTEGER:
                current = value.integer_value
            elif value.type == ParameterType.PARAMETER_DOUBLE:
                current = value.double_value
            else:
                continue
            editor = self.editors[spec.name]
            editor.blockSignals(True)
            editor.setValue(current)
            editor.blockSignals(False)
            loaded += 1
        self.dirty.clear()
        self.apply_button.setText('中断并重启后应用')
        self.initial_read_complete = True
        self._update_budget()
        self.status_label.setText('已连接，读取 %d 个参数。' % loaded)
        self.status_label.setProperty('state', 'ok')
        self._refresh_status_style()

    def reset_typical(self):
        for spec in PARAMETERS:
            self.editors[spec.name].setValue(spec.typical)

    def _parameter_request(self):
        request = SetParameters.Request()
        names = [spec.name for spec in PARAMETERS if spec.name in self.dirty]
        values = self._values()
        for spec in PARAMETERS:
            if spec.name not in self.dirty:
                continue
            value = values[spec.name]
            if spec.integer:
                parameter_value = ParameterValue(
                    type=ParameterType.PARAMETER_INTEGER,
                    integer_value=int(value),
                )
            else:
                parameter_value = ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(value),
                )
            request.parameters.append(
                ParameterMessage(name=spec.name, value=parameter_value)
            )
        return names, request

    def apply_changes(self):
        if not self.dirty or self.lifecycle_busy:
            return
        values = self._values()
        if values['FollowPath.vx_min'] > values['FollowPath.vx_max']:
            QMessageBox.warning(self, '参数无效', '最小线速度不能大于最大线速度。')
            return
        required = (
            self.ros_node.get_client,
            self.ros_node.set_client,
            self.ros_node.state_client,
            self.ros_node.change_state_client,
        )
        if not all(client.service_is_ready() for client in required):
            self._set_error('参数或生命周期服务尚未就绪，未中断规划器。')
            return

        self._apply_names, self._apply_request = self._parameter_request()
        self.lifecycle_busy = True
        self._original_state_id = None
        self._restart_transitions = ()
        self._restart_index = 0
        self._parameters_written = False
        self._restart_failures = []
        self._set_busy_controls(True)
        self.status_label.setText(
            '正在读取规划器状态，准备中断当前 FollowPath...'
        )
        future = self.ros_node.state_client.call_async(GetState.Request())
        future.add_done_callback(self._restart_state_finished)

    def _set_busy_controls(self, busy: bool):
        self.read_button.setEnabled(not busy)
        self.reset_button.setEnabled(not busy)
        self.apply_button.setEnabled(False if busy else bool(self.dirty))

    def _restart_state_finished(self, future):
        try:
            response = future.result()
        except Exception as error:
            self._restart_abort('读取生命周期状态失败：%s' % error)
            return
        self._original_state_id = response.current_state.id
        self._restart_transitions = restart_transition_plan(self._original_state_id)
        if self._original_state_id not in (
            State.PRIMARY_STATE_ACTIVE,
            State.PRIMARY_STATE_INACTIVE,
            State.PRIMARY_STATE_UNCONFIGURED,
        ):
            self._restart_abort(
                'controller_server 当前状态不可重启（state=%d）。' % self._original_state_id
            )
            return
        self._run_next_restart_transition()

    def _run_next_restart_transition(self):
        if not self._parameters_written and (
            self._restart_index >= len(self._restart_transitions)
            or self._restart_transitions[self._restart_index][0]
            == Transition.TRANSITION_CONFIGURE
        ):
            self._set_parameters_after_restart()
            return
        if self._restart_index >= len(self._restart_transitions):
            self._finish_restart()
            return
        transition_id, expected_state = self._restart_transitions[self._restart_index]
        transition_names = {
            Transition.TRANSITION_DEACTIVATE: '中断规划器',
            Transition.TRANSITION_CLEANUP: '卸载旧规划器',
            Transition.TRANSITION_CONFIGURE: '重新配置规划器',
            Transition.TRANSITION_ACTIVATE: '重新启动规划器',
        }
        self.status_label.setText(
            '%s（生命周期步骤 %d/%d）...'
            % (
                transition_names.get(transition_id, '切换生命周期'),
                self._restart_index + 1,
                len(self._restart_transitions),
            )
        )
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.ros_node.change_state_client.call_async(request)
        future.add_done_callback(
            lambda completed, expected=expected_state: self._transition_finished(
                completed, expected
            )
        )

    def _transition_finished(self, future, expected_state):
        try:
            response = future.result()
        except Exception as error:
            self._restart_abort('生命周期切换失败：%s' % error)
            return
        if not response.success:
            self._restart_abort('生命周期节点拒绝切换到 state=%d。' % expected_state)
            return
        self._wait_for_state(expected_state, attempts=0)

    def _wait_for_state(self, expected_state, attempts):
        future = self.ros_node.state_client.call_async(GetState.Request())
        future.add_done_callback(
            lambda completed, expected=expected_state, count=attempts:
            self._state_after_transition(completed, expected, count)
        )

    def _state_after_transition(self, future, expected_state, attempts):
        try:
            current_state = future.result().current_state.id
        except Exception as error:
            self._restart_abort('确认生命周期状态失败：%s' % error)
            return
        if current_state == expected_state:
            self._restart_index += 1
            self._run_next_restart_transition()
            return
        if attempts >= 20:
            self._restart_abort(
                '生命周期状态未按预期更新（当前=%d，期望=%d）。'
                % (current_state, expected_state)
            )
            return
        QTimer.singleShot(
            100,
            lambda expected=expected_state, count=attempts + 1:
            self._wait_for_state(expected, count),
        )

    def _set_parameters_after_restart(self):
        self._parameters_written = True
        names, request = self._parameter_request()
        if not names:
            self._finish_restart()
            return
        self.status_label.setText('规划器已中断，正在写入 %d 个参数...' % len(names))
        future = self.ros_node.set_client.call_async(request)
        future.add_done_callback(self._parameters_finished)

    def _parameters_finished(self, future):
        try:
            response = future.result()
        except Exception as error:
            self._restart_failures = [
                (name, '参数服务调用失败：%s' % error) for name in self._apply_names
            ]
            self._finish_parameter_update()
            return
        results = list(response.results)
        self._restart_failures = []
        for index, name in enumerate(self._apply_names):
            if index >= len(results):
                self._restart_failures.append((name, '参数服务未返回结果'))
                continue
            result = results[index]
            if not result.successful:
                self._restart_failures.append(
                    (name, result.reason or '节点拒绝修改')
                )
        self._finish_parameter_update()

    def _finish_parameter_update(self):
        # Configure/activate even after a rejected parameter so the controller
        # is not left inactive merely because one value was invalid.
        self._run_next_restart_transition()

    def _finish_restart(self):
        failures = self._restart_failures
        self.lifecycle_busy = False
        self.dirty = {name for name, _reason in failures}
        self._set_busy_controls(False)
        if failures:
            details = '; '.join('%s：%s' % failure for failure in failures)
            self.apply_button.setText('中断并重启后应用 (%d)' % len(self.dirty))
            self._set_error('规划器已重启，但部分参数未应用：' + details)
            return
        count = len(self._apply_names)
        self.apply_button.setText('中断并重启后应用')
        self.status_label.setText(
            '已中断规划器，重建并应用 %d 个参数；controller_server 已恢复。' % count
        )
        self.status_label.setProperty('state', 'ok')
        self._refresh_status_style()

    def _restart_abort(self, message):
        self.lifecycle_busy = False
        self._set_busy_controls(False)
        self._set_error('未完成参数更新：' + message)

    def _set_error(self, message: str):
        self.status_label.setText(message)
        self.status_label.setProperty('state', 'error')
        self._refresh_status_style()

    def _refresh_status_style(self):
        self.status_label.style().unpolish(self.status_label)
        self.status_label.style().polish(self.status_label)

    @staticmethod
    def _format(value: Number) -> str:
        return str(value) if isinstance(value, int) else ('%.3f' % value).rstrip('0').rstrip('.')

    def _apply_style(self):
        palette = self.palette()
        palette.setColor(QPalette.Window, QColor('#f4f6f8'))
        palette.setColor(QPalette.Base, QColor('#ffffff'))
        palette.setColor(QPalette.AlternateBase, QColor('#f8fafb'))
        self.setPalette(palette)
        self.setStyleSheet('''
            QWidget#root { background: #f4f6f8; color: #17202a; }
            QLabel#title { font-size: 22px; font-weight: 700; color: #111820; }
            QLabel#subtitle { color: #56616d; padding-bottom: 4px; }
            QPushButton { min-height: 32px; padding: 0 14px; border: 1px solid #cbd2d9; background: #ffffff; }
            QPushButton:hover { background: #eef2f5; }
            QPushButton:disabled { color: #9aa3ab; background: #edf0f2; }
            QPushButton#applyButton { background: #16794d; color: white; border-color: #11643f; font-weight: 600; }
            QPushButton#applyButton:hover { background: #116b43; }
            QPushButton#applyButton:disabled { background: #a8b9b0; border-color: #a8b9b0; }
            QTableWidget { border: 1px solid #cfd6dc; background: white; alternate-background-color: #f7f9fa; selection-background-color: #dbece4; selection-color: #17202a; }
            QHeaderView::section { background: #e8edf1; color: #34404b; border: 0; border-bottom: 1px solid #c5cdd4; padding: 8px; font-weight: 600; }
            QSpinBox, QDoubleSpinBox { min-width: 116px; min-height: 28px; border: 1px solid #bfc8cf; background: white; padding-left: 6px; }
            QLabel#budget { color: #34404b; font-family: monospace; padding-right: 10px; }
            QLabel#budget[warning="true"] { color: #a34d00; font-weight: 700; }
            QLabel#status { min-height: 30px; padding: 0 10px; background: #e7edf2; border-left: 3px solid #72808d; }
            QLabel#status[state="ok"] { background: #e1f1e8; border-color: #16794d; color: #115c3b; }
            QLabel#status[state="warning"] { background: #fff2d8; border-color: #bd7700; color: #7c4e00; }
            QLabel#status[state="error"] { background: #f9e3e1; border-color: #b43b32; color: #842b25; }
        ''')

    def closeEvent(self, event):
        self.spin_timer.stop()
        self.connection_timer.stop()
        self.ros_node.destroy_node()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--node', default='/controller_server')
    args, qt_args = parser.parse_known_args()
    rclpy.init(args=[])
    app = QApplication([sys.argv[0]] + qt_args)
    app.setFont(QFont('Sans Serif', 10))
    window = LocalPlannerTuner(args.node)
    window.show()
    exit_code = app.exec_()
    if rclpy.ok():
        rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == '__main__':
    main()
