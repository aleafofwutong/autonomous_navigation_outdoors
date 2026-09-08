#!/usr/bin/python3
"""Nav2 controller and planner tuning panel with lifecycle-safe updates."""

import argparse
import sys
from dataclasses import dataclass
from typing import Dict, List, Set, Tuple, Union

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.msg import Parameter as ParameterMessage
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from std_msgs.msg import String

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import (
    QApplication,
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QHeaderView,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QStyle,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QHBoxLayout,
    QWidget,
)


Number = Union[int, float, bool]
CONTROLLER_SERVER = 'controller_server'
PLANNER_SERVER = 'planner_server'
CONTROLLER_SELECTOR_TOPIC = '/controller_selector'
PLANNER_SELECTOR_TOPIC = '/planner_selector'
SERVER_ORDER = (CONTROLLER_SERVER, PLANNER_SERVER)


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
    server: str
    planner: str = ''

    @property
    def boolean(self) -> bool:
        return isinstance(self.typical, bool)

    @property
    def integer(self) -> bool:
        return isinstance(self.typical, int) and not self.boolean


@dataclass(frozen=True)
class PlannerSpec:
    plugin_id: str
    label: str
    description: str
    parameters: Tuple[ParameterSpec, ...]


def _p(server, name, label, group, typical, minimum, maximum, step, description, planner=''):
    return ParameterSpec(
        name, label, group, typical, minimum, maximum, step, description, server, planner
    )


CONTROLLER_COMMON: Tuple[ParameterSpec, ...] = (
    _p(CONTROLLER_SERVER, 'controller_frequency', '控制频率', '控制循环', 10.0, 2.0, 30.0, 1.0, '局部控制器每秒计算次数。'),
    _p(CONTROLLER_SERVER, 'failure_tolerance', '瞬时失败容忍', '控制循环', 0.5, 0.0, 2.0, 0.05, '短暂无法生成速度指令时允许继续的秒数。'),
    _p(CONTROLLER_SERVER, 'progress_checker.required_movement_radius', '进展位移', '进展检查', 0.05, 0.02, 0.50, 0.01, '在时间窗口内判定为有进展所需的最小位移。'),
    _p(CONTROLLER_SERVER, 'progress_checker.required_movement_angle', '进展转角', '进展检查', 0.15, 0.05, 1.57, 0.05, '在时间窗口内转过该角度也视为有效进展，单位 rad。'),
    _p(CONTROLLER_SERVER, 'progress_checker.movement_time_allowance', '进展窗口', '进展检查', 10.0, 3.0, 60.0, 1.0, '允许机器人完成进展位移或转角的时间；超时后切换备用控制器。'),
)

MPPI_PARAMETERS: Tuple[ParameterSpec, ...] = (
    _p(CONTROLLER_SERVER, 'FollowPath.time_steps', '预测步数', 'MPPI 预算', 28, 10, 60, 1, '预测轨迹包含的离散时间步。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.model_dt', '预测步长', 'MPPI 预算', 0.10, 0.03, 0.20, 0.01, '每个预测步对应的秒数。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.batch_size', '采样批量', 'MPPI 预算', 600, 100, 5000, 100, '每次迭代采样的候选轨迹数量。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.iteration_count', '迭代次数', 'MPPI 预算', 2, 1, 5, 1, '每个控制周期的优化迭代次数。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.temperature', '采样温度', 'MPPI 采样', 0.30, 0.05, 2.0, 0.05, '候选轨迹权重分布的平滑程度。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.gamma', '控制代价', 'MPPI 采样', 0.015, 0.001, 0.10, 0.001, '控制噪声与轨迹代价之间的权衡。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.vx_max', '最大前进速度', '运动约束', 0.35, 0.05, 1.50, 0.05, '最大前向线速度，单位 m/s。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.vx_min', '最大倒车速度', '运动约束', -0.15, -1.00, 0.0, 0.05, '最小线速度，负值允许倒车。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.wz_max', '最大角速度', '运动约束', 0.80, 0.10, 3.00, 0.10, '最大偏航角速度，单位 rad/s。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.vx_std', '线速度采样方差', 'MPPI 采样', 0.18, 0.02, 1.00, 0.02, '线速度噪声的标准差。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.wz_std', '角速度采样方差', 'MPPI 采样', 0.50, 0.05, 2.00, 0.05, '角速度噪声的标准差。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.ObstaclesCritic.repulsion_weight', '障碍排斥权重', '障碍代价', 1.5, 0.1, 10.0, 0.1, '远离障碍和膨胀区的软代价。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.ObstaclesCritic.critical_weight', '临界障碍权重', '障碍代价', 20.0, 1.0, 100.0, 1.0, '接近碰撞时的高代价。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.ObstaclesCritic.collision_margin_distance', '额外碰撞余量', '障碍代价', 0.10, 0.0, 0.50, 0.01, '机器人 footprint 外额外保留的距离，单位 m。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.PathFollowCritic.cost_weight', '路径跟随权重', '路径代价', 7.0, 0.0, 30.0, 0.5, '沿全局路径向前推进的权重。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.PathAlignCritic.cost_weight', '路径对齐权重', '路径代价', 6.0, 0.0, 30.0, 0.5, '局部轨迹与全局路径方向对齐的权重。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.GoalCritic.cost_weight', '终点位置权重', '终点代价', 5.0, 0.0, 30.0, 0.5, '接近终点时收敛到目标位置的权重。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.GoalAngleCritic.cost_weight', '终点朝向权重', '终点代价', 3.0, 0.0, 30.0, 0.5, '接近终点时满足目标朝向的权重。', 'FollowPath'),
    _p(CONTROLLER_SERVER, 'FollowPath.PreferForwardCritic.cost_weight', '前进偏好权重', '运动偏好', 0.5, 0.0, 20.0, 0.5, '惩罚倒车；过大会降低狭窄区域脱困能力。', 'FollowPath'),
)

RPP_PARAMETERS: Tuple[ParameterSpec, ...] = (
    _p(CONTROLLER_SERVER, 'RPP.desired_linear_vel', '期望线速度', '速度', 0.35, 0.05, 1.2, 0.05, '直线跟踪时的目标线速度，单位 m/s。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.lookahead_dist', '前视距离', '跟踪', 0.60, 0.10, 2.0, 0.05, '固定前视距离，单位 m。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.min_lookahead_dist', '最小前视距离', '跟踪', 0.30, 0.05, 1.0, 0.05, '速度缩放时的前视距离下限。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.max_lookahead_dist', '最大前视距离', '跟踪', 0.90, 0.20, 3.0, 0.05, '速度缩放时的前视距离上限。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.lookahead_time', '前视时间', '跟踪', 1.50, 0.20, 4.0, 0.10, '按速度计算前视距离的时间。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.use_velocity_scaled_lookahead_dist', '速度缩放前视', '跟踪', True, 0, 1, 1, '根据当前速度在最小/最大前视距离之间缩放。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.min_approach_linear_velocity', '接近终点最小速度', '终点', 0.05, 0.01, 0.30, 0.01, '接近目标时保留的最低线速度。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.approach_velocity_scaling_dist', '接近缩放距离', '终点', 0.60, 0.10, 2.0, 0.05, '开始降低速度的目标距离。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.use_regulated_linear_velocity_scaling', '曲率调速', '障碍与曲率', True, 0, 1, 1, '根据曲率降低线速度。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.regulated_linear_scaling_min_radius', '曲率调速半径', '障碍与曲率', 0.90, 0.20, 3.0, 0.10, '触发曲率调速的最小转弯半径。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.regulated_linear_scaling_min_speed', '曲率调速最低速度', '障碍与曲率', 0.08, 0.01, 0.50, 0.01, '曲率调速时的最低速度。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.use_collision_detection', '前向碰撞检测', '障碍与曲率', True, 0, 1, 1, '沿前视弧线检查局部代价地图。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.max_allowed_time_to_collision_up_to_carrot', '碰撞时间阈值', '障碍与曲率', 1.00, 0.20, 3.0, 0.10, '预测到碰撞的最短允许时间。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.use_cost_regulated_linear_velocity_scaling', '代价调速', '障碍与曲率', False, 0, 1, 1, '根据膨胀层代价降低线速度。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.cost_scaling_dist', '代价缩放距离', '障碍与曲率', 0.45, 0.05, 2.0, 0.05, '开始代价调速的距离。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.cost_scaling_gain', '代价缩放增益', '障碍与曲率', 1.0, 0.1, 3.0, 0.1, '代价调速增益。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.use_rotate_to_heading', '先旋转对准', '转向', True, 0, 1, 1, '路径方向差较大时先原地旋转。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.allow_reversing', '允许倒车', '转向', False, 0, 1, 1, '允许沿路径反向行驶；开启时不能同时使用先旋转对准。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.rotate_to_heading_min_angle', '原地旋转角度阈值', '转向', 0.785, 0.10, 1.57, 0.05, '触发原地对准的最小角度。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.rotate_to_heading_angular_vel', '原地旋转速度', '转向', 0.80, 0.10, 2.5, 0.10, '原地对准时的角速度。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.max_angular_accel', '最大角加速度', '转向', 1.80, 0.20, 5.0, 0.10, '原地转向的角加速度限制。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.max_robot_pose_search_dist', '最大路径搜索距离', '跟踪', 10.0, 1.0, 50.0, 1.0, '限制寻找最近路径点时向前搜索的距离。', 'RPP'),
    _p(CONTROLLER_SERVER, 'RPP.use_interpolation', '路径点插值', '跟踪', False, 0, 1, 1, '在相邻路径点之间插值前视点。', 'RPP'),
)

DWB_PARAMETERS: Tuple[ParameterSpec, ...] = (
    _p(CONTROLLER_SERVER, 'DWB.min_vel_x', '最小线速度', '速度约束', -0.15, -1.0, 0.0, 0.05, '负值允许倒车。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.max_vel_x', '最大线速度', '速度约束', 0.35, 0.05, 1.2, 0.05, '最大前向线速度。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.max_vel_theta', '最大角速度', '速度约束', 0.80, 0.10, 3.0, 0.10, '最大偏航角速度。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.max_speed_xy', '最大平移速度', '速度约束', 0.35, 0.05, 1.2, 0.05, '平移速度上限。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.acc_lim_x', '线加速度限制', '加速度', 1.0, 0.1, 5.0, 0.1, '线加速度限制。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.acc_lim_theta', '角加速度限制', '加速度', 1.8, 0.1, 6.0, 0.1, '角加速度限制。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.decel_lim_x', '线减速度限制', '加速度', -1.5, -8.0, -0.1, 0.1, '负值表示减速度。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.decel_lim_theta', '角减速度限制', '加速度', -2.2, -8.0, -0.1, 0.1, '负值表示角减速度。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.vx_samples', '线速度采样数', '采样', 20, 5, 80, 1, '每个周期的线速度离散采样数。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.vtheta_samples', '角速度采样数', '采样', 24, 5, 80, 1, '每个周期的角速度离散采样数。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.sim_time', '轨迹模拟时间', '轨迹', 1.7, 0.5, 4.0, 0.1, '每条候选轨迹的模拟时长。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.linear_granularity', '线轨迹粒度', '轨迹', 0.05, 0.01, 0.20, 0.01, '轨迹碰撞检查的线距离粒度。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.angular_granularity', '角轨迹粒度', '轨迹', 0.025, 0.005, 0.20, 0.005, '轨迹碰撞检查的角度粒度。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.transform_tolerance', 'TF 容差', '轨迹', 0.20, 0.05, 1.0, 0.05, '获取机器人位姿的 TF 容差。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.xy_goal_tolerance', '目标位置容差', '终点', 0.20, 0.05, 0.50, 0.01, 'DWB 到达目标的位置容差。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.ObstacleFootprint.scale', '足迹障碍权重', '障碍代价', 0.03, 0.0, 2.0, 0.01, '使用完整 footprint 的障碍代价权重。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.PathAlign.scale', '路径对齐权重', '路径代价', 24.0, 0.0, 100.0, 1.0, '轨迹与全局路径对齐权重。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.PathDist.scale', '路径距离权重', '路径代价', 24.0, 0.0, 100.0, 1.0, '轨迹偏离全局路径的代价权重。', 'DWB'),
    _p(CONTROLLER_SERVER, 'DWB.GoalDist.scale', '目标距离权重', '终点', 18.0, 0.0, 100.0, 1.0, '轨迹接近目标的代价权重。', 'DWB'),
)

LOCAL_PLANNERS: Tuple[PlannerSpec, ...] = (
    PlannerSpec('FollowPath', 'MPPI（推荐）', '采样式局部优化器，适合动态障碍和连续控制。', MPPI_PARAMETERS),
    PlannerSpec('RPP', 'Regulated Pure Pursuit', '轻量级几何跟踪器，适合稳定、可解释的路径跟踪。', RPP_PARAMETERS),
    PlannerSpec('DWB', 'DWB 动态窗口', '速度采样式局部规划器，支持完整 footprint 碰撞评价。', DWB_PARAMETERS),
)

PLANNER_COMMON: Tuple[ParameterSpec, ...] = (
    _p(PLANNER_SERVER, 'expected_planner_frequency', '规划频率', '规划循环', 1.0, 0.2, 10.0, 0.1, '全局规划器期望的计算频率。'),
)

NAVFN_PARAMETERS: Tuple[ParameterSpec, ...] = (
    _p(PLANNER_SERVER, 'GridBased.tolerance', '目标容差', 'NavFn', 0.50, 0.0, 2.0, 0.05, '目标不可达时允许搜索的近邻容差。', 'GridBased'),
    _p(PLANNER_SERVER, 'GridBased.use_astar', '使用 A*', 'NavFn', False, 0, 1, 1, '使用 A* 启发式加速搜索；关闭时为 Dijkstra。', 'GridBased'),
    _p(PLANNER_SERVER, 'GridBased.allow_unknown', '允许未知区域', 'NavFn', False, 0, 1, 1, '是否允许路径穿过未知栅格。', 'GridBased'),
    _p(PLANNER_SERVER, 'GridBased.use_final_approach_orientation', '使用终段朝向', 'NavFn', False, 0, 1, 1, '让路径终段朝向与目标方向一致。', 'GridBased'),
)

THETA_PARAMETERS: Tuple[ParameterSpec, ...] = (
    _p(PLANNER_SERVER, 'ThetaStar.how_many_corners', '邻接角数量', 'Theta*', 8, 4, 8, 1, 'Theta* 搜索时使用的邻接角数量。', 'ThetaStar'),
    _p(PLANNER_SERVER, 'ThetaStar.w_euc_cost', '欧氏距离权重', 'Theta*', 1.0, 0.1, 5.0, 0.1, '欧氏距离代价权重。', 'ThetaStar'),
    _p(PLANNER_SERVER, 'ThetaStar.w_traversal_cost', '通行代价权重', 'Theta*', 2.0, 0.1, 10.0, 0.1, '栅格通行代价权重。', 'ThetaStar'),
    _p(PLANNER_SERVER, 'ThetaStar.allow_unknown', '允许未知区域', 'Theta*', False, 0, 1, 1, '是否允许路径穿过未知栅格。', 'ThetaStar'),
    _p(PLANNER_SERVER, 'ThetaStar.use_final_approach_orientation', '使用终段朝向', 'Theta*', False, 0, 1, 1, '让路径终段朝向与目标方向一致。', 'ThetaStar'),
)

SMAC_PARAMETERS: Tuple[ParameterSpec, ...] = (
    _p(PLANNER_SERVER, 'Smac2D.tolerance', '目标容差', 'Smac 2D', 0.50, 0.0, 2.0, 0.05, '目标不可达时允许搜索的近邻容差。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.downsample_costmap', '降采样代价地图', 'Smac 2D', False, 0, 1, 1, '降低地图分辨率以换取规划速度。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.downsampling_factor', '降采样倍数', 'Smac 2D', 1, 1, 4, 1, '代价地图降采样倍数。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.allow_unknown', '允许未知区域', 'Smac 2D', False, 0, 1, 1, '是否允许路径穿过未知栅格。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.max_iterations', '最大迭代次数', 'Smac 2D', 1000000, 10000, 3000000, 10000, '搜索迭代上限，防止规划无限占用 CPU。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.max_on_approach_iterations', '接近目标最大迭代', 'Smac 2D', 1000, 0, 100000, 1000, '接近目标时的额外搜索迭代上限。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.max_planning_time', '最大规划时间', 'Smac 2D', 2.0, 0.1, 10.0, 0.1, '单次规划时间上限，单位 s。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.cost_travel_multiplier', '通行代价倍率', 'Smac 2D', 2.0, 1.0, 5.0, 0.1, '对高代价栅格的额外惩罚。', 'Smac2D'),
    _p(PLANNER_SERVER, 'Smac2D.use_final_approach_orientation', '使用终段朝向', 'Smac 2D', False, 0, 1, 1, '让路径终段朝向与目标方向一致。', 'Smac2D'),
)

GLOBAL_PLANNERS: Tuple[PlannerSpec, ...] = (
    PlannerSpec('GridBased', 'NavFn（A*/Dijkstra）', '经典栅格全局规划器，可在 A* 与 Dijkstra 间切换。', NAVFN_PARAMETERS),
    PlannerSpec('ThetaStar', 'Theta*', '允许视线捷径的栅格规划器，路径通常更平滑。', THETA_PARAMETERS),
    PlannerSpec('Smac2D', 'Smac 2D', '面向代价地图的高性能 A* 栅格规划器。', SMAC_PARAMETERS),
)

SERVER_PARAMETERS: Dict[str, Tuple[ParameterSpec, ...]] = {
    CONTROLLER_SERVER: CONTROLLER_COMMON + tuple(p for planner in LOCAL_PLANNERS for p in planner.parameters),
    PLANNER_SERVER: PLANNER_COMMON + tuple(p for planner in GLOBAL_PLANNERS for p in planner.parameters),
}
# Kept as a public flat collection for scripts and existing users of the panel.
PARAMETERS: Tuple[ParameterSpec, ...] = SERVER_PARAMETERS[CONTROLLER_SERVER] + SERVER_PARAMETERS[PLANNER_SERVER]
PARAMETER_BY_NAME = {spec.name: spec for spec in PARAMETERS}


def sample_budget(values: Dict[str, Number]) -> int:
    """Return MPPI samples per control cycle for a parameter dictionary."""
    required = ('FollowPath.time_steps', 'FollowPath.batch_size', 'FollowPath.iteration_count')
    if not all(name in values for name in required):
        return 0
    return int(values[required[0]] * values[required[1]] * values[required[2]])


def restart_transition_plan(state_id: int):
    """Return lifecycle transitions needed to rebuild a configured server."""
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


class ParameterServiceNode(Node):
    """Clients for both lifecycle servers and publishers for BT selectors."""

    def __init__(self, controller_node: str = '/controller_server', planner_node: str = '/planner_server'):
        super().__init__('navigation_planner_tuner')
        node_names = {CONTROLLER_SERVER: controller_node, PLANNER_SERVER: planner_node}
        self.server_clients = {}
        for server, remote_node in node_names.items():
            prefix = remote_node.rstrip('/')
            self.server_clients[server] = {
                'get': self.create_client(GetParameters, prefix + '/get_parameters'),
                'set': self.create_client(SetParameters, prefix + '/set_parameters'),
                'state': self.create_client(GetState, prefix + '/get_state'),
                'change_state': self.create_client(ChangeState, prefix + '/change_state'),
            }
        self.controller_selection_pub = self.create_publisher(
            String, CONTROLLER_SELECTOR_TOPIC, 10
        )
        self.planner_selection_pub = self.create_publisher(
            String, PLANNER_SELECTOR_TOPIC, 10
        )

    def publish_selection(self, controller_id: str, planner_id: str):
        controller_msg = String()
        controller_msg.data = controller_id
        planner_msg = String()
        planner_msg.data = planner_id
        self.controller_selection_pub.publish(controller_msg)
        self.planner_selection_pub.publish(planner_msg)


class LocalPlannerTuner(QMainWindow):
    def __init__(self, controller_node: str = '/controller_server', planner_node: str = '/planner_server'):
        super().__init__()
        self.ros_node = ParameterServiceNode(controller_node, planner_node)
        self.editors = {}
        self.tables = {}
        self.rows = {}
        self.combos = {}
        self.dirty: Set[str] = set()
        self.selection_dirty: Set[str] = set()
        self.read_pending: Set[str] = set()
        self._loaded_count = 0
        self.initial_read_complete = False
        self.lifecycle_busy = False
        self._restart_queue: List[str] = []
        self._current_server = None
        self._restart_transitions = ()
        self._restart_index = 0
        self._parameters_written = False
        self._apply_names = []
        self._restart_failures = []
        self._all_failures = []
        self._applied_count = 0
        self.setWindowTitle('Nav2 局部 / 全局规划器调参面板')
        self.resize(1220, 820)
        self._build_ui()

        self.spin_timer = QTimer(self)
        self.spin_timer.timeout.connect(self._spin_ros)
        self.spin_timer.start(20)
        self.connection_timer = QTimer(self)
        self.connection_timer.timeout.connect(self._poll_connection)
        self.connection_timer.start(800)
        self.selection_timer = QTimer(self)
        self.selection_timer.timeout.connect(self._publish_selection)
        self.selection_timer.start(1000)

    def _build_ui(self):
        root = QWidget()
        root.setObjectName('root')
        layout = QVBoxLayout(root)
        layout.setContentsMargins(22, 18, 22, 18)
        layout.setSpacing(12)

        title = QLabel('Nav2 局部 / 全局规划器调参')
        title.setObjectName('title')
        subtitle = QLabel(
            '局部：/controller_server    全局：/planner_server    '
            '应用参数会先中断对应 server，写入后重新配置并恢复原生命周期状态。'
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
        self.apply_button = QPushButton('应用选择和参数')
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

        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_page(CONTROLLER_SERVER), '局部规划器')
        self.tabs.addTab(self._build_page(PLANNER_SERVER), '全局规划器')
        layout.addWidget(self.tabs, 1)

        self.status_label = QLabel('等待连接 /controller_server 和 /planner_server ...')
        self.status_label.setObjectName('status')
        layout.addWidget(self.status_label)
        self.setCentralWidget(root)
        self._update_budget()
        self._apply_style()

    def _build_page(self, server: str):
        page = QWidget()
        layout = QVBoxLayout(page)
        selector_row = QHBoxLayout()
        selector_row.addWidget(QLabel('当前规划器'))
        combo = QComboBox()
        planners = LOCAL_PLANNERS if server == CONTROLLER_SERVER else GLOBAL_PLANNERS
        for planner in planners:
            combo.addItem(planner.label, planner.plugin_id)
            combo.setItemData(combo.count() - 1, planner.description, Qt.ToolTipRole)
        combo.currentIndexChanged.connect(
            lambda _index, selected_server=server: self._selection_changed(selected_server)
        )
        self.combos[server] = combo
        selector_row.addWidget(combo, 0)
        self.selection_labels = getattr(self, 'selection_labels', {})
        self.selection_labels[server] = QLabel(planners[0].description)
        self.selection_labels[server].setObjectName('selectorDescription')
        selector_row.addWidget(self.selection_labels[server], 1)
        layout.addLayout(selector_row)

        specs = SERVER_PARAMETERS[server]
        table = QTableWidget(len(specs), 6)
        table.setHorizontalHeaderLabels(('分组', '参数', '当前 / 设定值', '常用值', '参考最小值', '参考最大值'))
        table.verticalHeader().setVisible(False)
        table.setSelectionBehavior(QAbstractItemView.SelectRows)
        table.setAlternatingRowColors(True)
        table.setShowGrid(False)
        table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        header = table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        for column in range(2, 6):
            header.setSectionResizeMode(column, QHeaderView.ResizeToContents)
        self.tables[server] = table
        self.rows[server] = {}
        for row, spec in enumerate(specs):
            self.rows[server][spec.name] = row
            self._set_text(table, row, 0, spec.group)
            self._set_text(table, row, 1, spec.label, spec.name + '\n' + spec.description)
            editor = self._make_editor(spec)
            self.editors[spec.name] = editor
            table.setCellWidget(row, 2, editor)
            self._set_text(table, row, 3, self._format(spec.typical))
            self._set_text(table, row, 4, self._format(spec.minimum))
            self._set_text(table, row, 5, self._format(spec.maximum))
        table.resizeRowsToContents()
        layout.addWidget(table, 1)
        self._update_visibility(server)
        return page

    @staticmethod
    def _set_text(table, row: int, column: int, text: str, tooltip: str = ''):
        item = QTableWidgetItem(text)
        item.setToolTip(tooltip)
        item.setTextAlignment(Qt.AlignVCenter | Qt.AlignLeft)
        table.setItem(row, column, item)

    def _make_editor(self, spec: ParameterSpec):
        if spec.boolean:
            editor = QCheckBox()
            editor.setChecked(bool(spec.typical))
            editor.stateChanged.connect(lambda _value, name=spec.name: self._mark_dirty(name))
        elif spec.integer:
            editor = QSpinBox()
            editor.setRange(int(spec.minimum), int(spec.maximum))
            editor.setSingleStep(int(spec.step))
            editor.setValue(int(spec.typical))
            editor.valueChanged.connect(lambda _value, name=spec.name: self._mark_dirty(name))
        else:
            editor = QDoubleSpinBox()
            editor.setDecimals(3)
            editor.setRange(float(spec.minimum), float(spec.maximum))
            editor.setSingleStep(float(spec.step))
            editor.setValue(float(spec.typical))
            editor.valueChanged.connect(lambda _value, name=spec.name: self._mark_dirty(name))
        editor.setToolTip(spec.name + '\n' + spec.description)
        if not spec.boolean:
            editor.setKeyboardTracking(False)
        return editor

    def _selection_changed(self, server: str):
        planner_id = self.combos[server].currentData()
        for planner in LOCAL_PLANNERS if server == CONTROLLER_SERVER else GLOBAL_PLANNERS:
            if planner.plugin_id == planner_id:
                self.selection_labels[server].setText(planner.description)
                break
        self.selection_dirty.add(server)
        self._update_visibility(server)
        self._update_apply_button()
        self._update_budget()

    def _update_visibility(self, server: str):
        selected = self.combos[server].currentData()
        for spec in SERVER_PARAMETERS[server]:
            self.tables[server].setRowHidden(
                self.rows[server][spec.name], bool(spec.planner and spec.planner != selected)
            )

    def _mark_dirty(self, name: str):
        self.dirty.add(name)
        self._update_budget()
        self._update_apply_button()

    def _values(self) -> Dict[str, Number]:
        values = {}
        for name, editor in self.editors.items():
            values[name] = bool(editor.isChecked()) if isinstance(editor, QCheckBox) else editor.value()
        return values

    def _update_budget(self):
        values = self._values()
        selected = self.combos.get(CONTROLLER_SERVER)
        selected_id = selected.currentData() if selected else 'FollowPath'
        if selected_id == 'FollowPath' and sample_budget(values):
            horizon = values['FollowPath.time_steps'] * values['FollowPath.model_dt']
            budget = sample_budget(values)
            self.budget_label.setText('MPPI 预测 %.2f s  |  每周期采样 %s' % (horizon, f'{budget:,}'))
            self.budget_label.setProperty('warning', budget > 40000)
        else:
            self.budget_label.setText('当前局部规划器：%s' % selected_id)
            self.budget_label.setProperty('warning', False)
        self.budget_label.style().unpolish(self.budget_label)
        self.budget_label.style().polish(self.budget_label)

    def _required_ready(self, server: str):
        clients = self.ros_node.server_clients[server]
        return all(client.service_is_ready() for client in clients.values())

    def _update_apply_button(self):
        dirty_servers = {PARAMETER_BY_NAME[name].server for name in self.dirty}
        parameters_ready = all(self._required_ready(server) for server in dirty_servers)
        has_changes = bool(self.dirty or self.selection_dirty)
        self.apply_button.setEnabled(
            has_changes and parameters_ready and not self.lifecycle_busy
        )
        if has_changes and not self.lifecycle_busy:
            self.apply_button.setText('应用选择和参数 (%d)' % (len(self.dirty) + len(self.selection_dirty)))
        elif not self.lifecycle_busy:
            self.apply_button.setText('应用选择和参数')

    def _poll_connection(self):
        ready = {
            server: self._required_ready(server) for server in SERVER_ORDER
        }
        self.read_button.setEnabled(bool(any(ready.values())) and not self.read_pending and not self.lifecycle_busy)
        self.reset_button.setEnabled(not self.lifecycle_busy)
        self._update_apply_button()
        if self.lifecycle_busy:
            return
        if ready[CONTROLLER_SERVER] and ready[PLANNER_SERVER] and not self.initial_read_complete:
            self.read_current()
        elif not all(ready.values()):
            missing = ', '.join('/' + server for server in SERVER_ORDER if not ready[server])
            self.status_label.setText('等待服务：%s；未连接项仍显示常用参考值。' % missing)
            self.status_label.setProperty('state', 'warning')
            self._refresh_status_style()

    def _spin_ros(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0.0)

    def read_current(self):
        if self.lifecycle_busy:
            return
        self.read_pending.clear()
        self._loaded_count = 0
        loaded_servers = 0
        for server in SERVER_ORDER:
            client = self.ros_node.server_clients[server]['get']
            if not client.service_is_ready():
                continue
            self.read_pending.add(server)
            request = GetParameters.Request()
            request.names = [spec.name for spec in SERVER_PARAMETERS[server]]
            future = client.call_async(request)
            future.add_done_callback(lambda completed, selected_server=server: self._read_finished(completed, selected_server))
            loaded_servers += 1
        if not self.read_pending:
            self.status_label.setText('参数服务尚未就绪。')
            return
        self.read_button.setEnabled(False)
        self.status_label.setText('正在读取 %d 个 planner server 的运行时参数...' % loaded_servers)

    def _read_finished(self, future, server: str):
        self.read_pending.discard(server)
        try:
            response = future.result()
        except Exception as error:
            self._set_error('%s 读取失败：%s' % (server, error))
            return
        loaded = 0
        for spec, value in zip(SERVER_PARAMETERS[server], response.values):
            if value.type == ParameterType.PARAMETER_INTEGER:
                current = value.integer_value
            elif value.type == ParameterType.PARAMETER_DOUBLE:
                current = value.double_value
            elif value.type == ParameterType.PARAMETER_BOOL:
                current = value.bool_value
            else:
                continue
            editor = self.editors[spec.name]
            editor.blockSignals(True)
            if isinstance(editor, QCheckBox):
                editor.setChecked(bool(current))
            else:
                editor.setValue(current)
            editor.blockSignals(False)
            loaded += 1
        self._loaded_count += loaded
        if self.read_pending:
            return
        self.dirty.clear()
        self.selection_dirty.clear()
        self.initial_read_complete = True
        self._update_budget()
        self._update_apply_button()
        self.status_label.setText('已连接，读取 %d 个运行时参数；选择器保持当前面板选择。' % self._loaded_count)
        self.status_label.setProperty('state', 'ok')
        self._refresh_status_style()

    def reset_typical(self):
        for spec in PARAMETERS:
            editor = self.editors[spec.name]
            if isinstance(editor, QCheckBox):
                editor.setChecked(bool(spec.typical))
            else:
                editor.setValue(spec.typical)
        self.combos[CONTROLLER_SERVER].setCurrentIndex(0)
        self.combos[PLANNER_SERVER].setCurrentIndex(0)

    def _parameter_request(self, server: str):
        request = SetParameters.Request()
        names = []
        values = self._values()
        for spec in SERVER_PARAMETERS[server]:
            if spec.name not in self.dirty:
                continue
            names.append(spec.name)
            value = values[spec.name]
            if spec.boolean:
                parameter_value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(value))
            elif spec.integer:
                parameter_value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(value))
            else:
                parameter_value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
            request.parameters.append(ParameterMessage(name=spec.name, value=parameter_value))
        return names, request

    def apply_changes(self):
        if self.lifecycle_busy or not (self.dirty or self.selection_dirty):
            return
        values = self._values()
        if values.get('FollowPath.vx_min', 0) > values.get('FollowPath.vx_max', 0):
            QMessageBox.warning(self, '参数无效', 'MPPI 最小线速度不能大于最大线速度。')
            return
        if values.get('DWB.min_vel_x', 0) > values.get('DWB.max_vel_x', 0):
            QMessageBox.warning(self, '参数无效', 'DWB 最小线速度不能大于最大线速度。')
            return
        dirty_servers = {PARAMETER_BY_NAME[name].server for name in self.dirty}
        unavailable = [server for server in dirty_servers if not self._required_ready(server)]
        if unavailable:
            self._set_error('参数或生命周期服务尚未就绪：%s，未中断规划。' % ', '.join(unavailable))
            return

        self._publish_selection()
        self.selection_dirty.clear()
        self._restart_queue = [server for server in SERVER_ORDER if server in dirty_servers]
        if not self._restart_queue:
            self._update_apply_button()
            self.status_label.setText('已发布局部/全局规划器选择，下一次 BT tick 起生效。')
            self.status_label.setProperty('state', 'ok')
            self._refresh_status_style()
            return
        self.lifecycle_busy = True
        self._all_failures = []
        self._applied_count = 0
        self._set_busy_controls(True)
        self._begin_server_restart(self._restart_queue.pop(0))

    def _set_busy_controls(self, busy: bool):
        self.read_button.setEnabled(not busy)
        self.reset_button.setEnabled(not busy)
        for combo in self.combos.values():
            combo.setEnabled(not busy)
        for editor in self.editors.values():
            editor.setEnabled(not busy)
        if busy:
            self.apply_button.setEnabled(False)
        else:
            self._update_apply_button()

    def _begin_server_restart(self, server: str):
        self._current_server = server
        self._restart_index = 0
        self._parameters_written = False
        self._restart_failures = []
        clients = self.ros_node.server_clients[server]
        self.status_label.setText('正在读取 %s 生命周期状态，准备中断当前规划...' % server)
        future = clients['state'].call_async(GetState.Request())
        future.add_done_callback(self._restart_state_finished)

    def _restart_state_finished(self, future):
        server = self._current_server
        try:
            state_id = future.result().current_state.id
        except Exception as error:
            self._restart_abort('%s 读取生命周期状态失败：%s' % (server, error))
            return
        self._restart_transitions = restart_transition_plan(state_id)
        if state_id not in (State.PRIMARY_STATE_ACTIVE, State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_UNCONFIGURED):
            self._restart_abort('%s 当前状态不可重启（state=%d）。' % (server, state_id))
            return
        self._run_next_restart_transition()

    def _run_next_restart_transition(self):
        if not self._parameters_written and (
            self._restart_index >= len(self._restart_transitions)
            or self._restart_transitions[self._restart_index][0] == Transition.TRANSITION_CONFIGURE
        ):
            self._set_parameters_after_restart()
            return
        if self._restart_index >= len(self._restart_transitions):
            self._finish_server_restart()
            return
        transition_id, expected_state = self._restart_transitions[self._restart_index]
        transition_names = {
            Transition.TRANSITION_DEACTIVATE: '中断规划器',
            Transition.TRANSITION_CLEANUP: '卸载旧规划器',
            Transition.TRANSITION_CONFIGURE: '重新配置规划器',
            Transition.TRANSITION_ACTIVATE: '重新启动规划器',
        }
        self.status_label.setText(
            '%s：%s（步骤 %d/%d）...' % (
                self._current_server,
                transition_names.get(transition_id, '切换生命周期'),
                self._restart_index + 1,
                len(self._restart_transitions),
            )
        )
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.ros_node.server_clients[self._current_server]['change_state'].call_async(request)
        future.add_done_callback(lambda completed, expected=expected_state: self._transition_finished(completed, expected))

    def _transition_finished(self, future, expected_state):
        try:
            response = future.result()
        except Exception as error:
            self._restart_abort('%s 生命周期切换失败：%s' % (self._current_server, error))
            return
        if not response.success:
            self._restart_abort('%s 拒绝切换到 state=%d。' % (self._current_server, expected_state))
            return
        self._wait_for_state(expected_state, 0)

    def _wait_for_state(self, expected_state, attempts):
        future = self.ros_node.server_clients[self._current_server]['state'].call_async(GetState.Request())
        future.add_done_callback(lambda completed, expected=expected_state, count=attempts: self._state_after_transition(completed, expected, count))

    def _state_after_transition(self, future, expected_state, attempts):
        try:
            current_state = future.result().current_state.id
        except Exception as error:
            self._restart_abort('%s 确认生命周期状态失败：%s' % (self._current_server, error))
            return
        if current_state == expected_state:
            self._restart_index += 1
            self._run_next_restart_transition()
            return
        if attempts >= 20:
            self._restart_abort('%s 生命周期状态未按预期更新（当前=%d，期望=%d）。' % (self._current_server, current_state, expected_state))
            return
        QTimer.singleShot(100, lambda expected=expected_state, count=attempts + 1: self._wait_for_state(expected, count))

    def _set_parameters_after_restart(self):
        self._parameters_written = True
        self._apply_names, request = self._parameter_request(self._current_server)
        if not self._apply_names:
            self._run_next_restart_transition()
            return
        self.status_label.setText('%s 已中断，正在写入 %d 个参数...' % (self._current_server, len(self._apply_names)))
        future = self.ros_node.server_clients[self._current_server]['set'].call_async(request)
        future.add_done_callback(self._parameters_finished)

    def _parameters_finished(self, future):
        try:
            response = future.result()
        except Exception as error:
            self._restart_failures = [(name, '参数服务调用失败：%s' % error) for name in self._apply_names]
        else:
            results = list(response.results)
            self._restart_failures = []
            for index, name in enumerate(self._apply_names):
                if index >= len(results):
                    self._restart_failures.append((name, '参数服务未返回结果'))
                elif not results[index].successful:
                    self._restart_failures.append((name, results[index].reason or '节点拒绝修改'))
        self._run_next_restart_transition()

    def _finish_server_restart(self):
        failed_names = {name for name, _reason in self._restart_failures}
        successful_names = set(self._apply_names) - failed_names
        self.dirty.difference_update(successful_names)
        self._all_failures.extend((self._current_server, name, reason) for name, reason in self._restart_failures)
        self._applied_count += len(successful_names)
        if self._restart_queue:
            self._begin_server_restart(self._restart_queue.pop(0))
            return
        self.lifecycle_busy = False
        self._set_busy_controls(False)
        if self._all_failures:
            details = '; '.join('%s.%s：%s' % failure for failure in self._all_failures)
            self._set_error('规划器已恢复，但部分参数未应用：' + details)
            return
        self.status_label.setText('已中断并恢复 %d 个参数；局部/全局 server 均回到原生命周期状态。' % self._applied_count)
        self.status_label.setProperty('state', 'ok')
        self._refresh_status_style()

    def _restart_abort(self, message):
        self.lifecycle_busy = False
        self._set_busy_controls(False)
        self._set_error('未完成参数更新：' + message)

    def _publish_selection(self):
        controller_id = self.combos[CONTROLLER_SERVER].currentData()
        planner_id = self.combos[PLANNER_SERVER].currentData()
        self.ros_node.publish_selection(controller_id, planner_id)

    def _set_error(self, message: str):
        self.status_label.setText(message)
        self.status_label.setProperty('state', 'error')
        self._refresh_status_style()

    def _refresh_status_style(self):
        self.status_label.style().unpolish(self.status_label)
        self.status_label.style().polish(self.status_label)

    @staticmethod
    def _format(value: Number) -> str:
        if isinstance(value, bool):
            return '开' if value else '关'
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
            QLabel#selectorDescription { color: #56616d; padding-left: 10px; }
            QPushButton { min-height: 32px; padding: 0 14px; border: 1px solid #cbd2d9; background: #ffffff; }
            QPushButton:hover { background: #eef2f5; }
            QPushButton:disabled { color: #9aa3ab; background: #edf0f2; }
            QPushButton#applyButton { background: #16794d; color: white; border-color: #11643f; font-weight: 600; }
            QPushButton#applyButton:hover { background: #116b43; }
            QPushButton#applyButton:disabled { background: #a8b9b0; border-color: #a8b9b0; }
            QComboBox { min-height: 30px; min-width: 230px; border: 1px solid #bfc8cf; background: white; padding: 0 8px; }
            QTableWidget { border: 1px solid #cfd6dc; background: white; alternate-background-color: #f7f9fa; selection-background-color: #dbece4; selection-color: #17202a; }
            QHeaderView::section { background: #e8edf1; color: #34404b; border: 0; border-bottom: 1px solid #c5cdd4; padding: 8px; font-weight: 600; }
            QSpinBox, QDoubleSpinBox { min-width: 116px; min-height: 28px; border: 1px solid #bfc8cf; background: white; padding-left: 6px; }
            QCheckBox { min-width: 116px; padding-left: 8px; }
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
        self.selection_timer.stop()
        self.ros_node.destroy_node()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--node', default='/controller_server', help='兼容旧命令：局部 controller_server 地址。')
    parser.add_argument('--planner-node', default='/planner_server', help='全局 planner_server 地址。')
    args, qt_args = parser.parse_known_args()
    rclpy.init(args=[])
    app = QApplication([sys.argv[0]] + qt_args)
    app.setFont(QFont('Sans Serif', 10))
    window = LocalPlannerTuner(args.node, args.planner_node)
    window.show()
    exit_code = app.exec_()
    if rclpy.ok():
        rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == '__main__':
    main()
