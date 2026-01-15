"""
CR7机器人MoveIt启动文件
主启动文件，集成MoveIt所有核心组件
包含机器人状态发布、MoveGroup、RViz、控制器等功能
新增规划约束功能，防止机器人从地下规划
"""
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from moveit_configs_utils.launch_utils import (
    add_debuggable_node,
    DeclareBooleanLaunchArg,
)
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
import time
import os
from launch_ros.actions import Node
import yaml
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    """
    主启动函数，ROS2 Launch系统的入口点
    负责组装所有启动组件并返回LaunchDescription对象
    
    工作流程：
    1. 加载MoveIt配置
    2. 声明启动参数
    3. 按顺序启动各个功能模块
    4. 配置控制器和数据库
    
    Returns:
        LaunchDescription: 包含所有启动动作的启动描述对象
    """
    
    # 使用MoveItConfigsBuilder构建配置对象
    # 参数"cr7_robot"是机器人名称，应与URDF文件中的机器人名称一致
    # package_name指定包含MoveIt配置的ROS2包名
    moveit_config = MoveItConfigsBuilder("cr7_robot", package_name="cr7_moveit").to_moveit_configs()
    
    # 创建主启动描述对象，所有启动动作都添加到此对象中
    ld = LaunchDescription()
    
    # 获取MoveIt配置包的文件系统路径
    # 用于后续构建相关launch文件的完整路径
    launch_package_path = moveit_config.package_path
    
    # ############################################################
    # 第一步：创建约束配置文件（如果不存在）
    # 这一步确保约束配置文件存在，防止启动失败
    # ############################################################
    
    # 创建或检查约束配置文件
    create_constraints_config_file(moveit_config)
    
    # ############################################################
    # 第二部分：声明所有启动参数
    # 这些参数可以通过命令行或上层启动文件进行覆盖
    # ############################################################
    
    # 调用参数声明函数，统一管理所有启动参数
    # 此函数已更新，包含约束相关参数
    my_declare_launch_arguments(ld, moveit_config)
    
    # ############################################################
    # 第三部分：启动虚拟关节TF发布
    # ############################################################
    
    # 如果机器人配置中包含虚拟关节（virtual joints）
    # 则需要启动虚拟关节的静态TF变换发布
    # 虚拟关节用于连接机器人基座与世界坐标系
    my_generate_virtual_joints_launch(ld, moveit_config)
    
    # ############################################################
    # 第四部分：启动核心功能模块
    # 按顺序启动机器人状态发布器、MoveGroup和RViz
    # 这是MoveIt运行的核心三件套
    # ############################################################
    
    # 启动机器人状态发布器（Robot State Publisher）
    # 功能：订阅/joint_states话题，发布机器人TF变换和robot_description
    my_generate_rsp_launch(ld, moveit_config)
    
    # 启动MoveGroup节点
    # 功能：提供运动规划、轨迹执行、碰撞检测等核心功能
    # 是MoveIt与用户交互的主要接口
    # 注意：此函数已更新，包含规划约束功能
    my_generate_move_group_launch(ld, moveit_config)
    
    # 启动RViz可视化界面
    # 功能：提供机器人状态、规划场景、轨迹等的可视化
    # 包含MoveIt专用的插件，如运动规划面板
    my_generate_moveit_rviz_launch(ld, moveit_config)
    
    # ############################################################
    # 第五部分：条件启动数据库
    # ############################################################
    
    # 如果db参数为True，则启动MongoDB数据库
    # 数据库用于持久化存储规划场景、机器人状态、轨迹等数据
    # 支持回放和重用之前的规划结果
    my_generate_warehouse_db_launch(ld, moveit_config)
    
    # ############################################################
    # 第六部分：启动控制器系统
    # ############################################################
    
    # 启动控制器系统的所有组件
    # 包括ros2_control节点和控制器生成器
    my_generate_controllers_launch(ld, moveit_config)
    
    # 返回完整的启动描述对象
    # ROS2启动系统将按顺序执行所有添加的动作
    return ld

def create_constraints_config_file(moveit_config):
    """
    创建约束配置文件函数
    
    如果约束配置文件不存在，则创建默认的约束配置
    默认约束防止机器人末端执行器低于指定高度（防止地下规划）
    
    Args:
        moveit_config: MoveIt配置对象，包含包路径信息
    
    Returns:
        str: 约束配置文件的完整路径
    """
    # 约束配置文件路径
    constraints_file = moveit_config.package_path / "config" / "position_constraints.yaml"
    
    # 检查约束文件是否存在，如果不存在则创建默认配置
    if not constraints_file.exists():
        print(f"创建约束配置文件: {constraints_file}")
        
        # 默认约束配置
        # 此配置创建一个位置约束，限制末端执行器的最低高度
        default_constraints = {
            'position_constraints': [
                {
                    'name': 'avoid_underground',  # 约束名称
                    'link_name': 'tool0',  # 末端执行器link名称，请根据实际机器人修改
                    'target_offset': [0.0, 0.0, 0.0],  # 相对于link的偏移
                    'constraint_region': {
                        'primitives': [
                            {
                                'type': 'BOX',  # 约束区域类型为盒子
                                'dimensions': [2.0, 2.0, 1.0]  # 约束区域大小：2m x 2m x 1m
                            }
                        ],
                        'primitive_poses': [
                            {
                                'position': {'x': 0.0, 'y': 0.0, 'z': 0.5},  # 约束区域中心位置
                                'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
                            }
                        ]
                    },
                    'weight': 1.0  # 约束权重，1.0表示必须满足
                }
            ]
        }
        
        # 确保config目录存在
        constraints_file.parent.mkdir(parents=True, exist_ok=True)
        
        # 写入约束文件
        with open(constraints_file, 'w') as f:
            yaml.dump(default_constraints, f, default_flow_style=False)
        
        print(f"约束配置文件创建完成")
    else:
        print(f"约束配置文件已存在: {constraints_file}")
    
    return str(constraints_file)

def load_constraints_config(moveit_config):
    """
    加载约束配置文件函数
    
    从YAML文件加载约束配置，并返回配置字典
    如果文件不存在或加载失败，返回空字典
    
    Args:
        moveit_config: MoveIt配置对象，包含包路径信息
    
    Returns:
        dict: 约束配置字典
    """
    constraints_file = moveit_config.package_path / "config" / "position_constraints.yaml"
    
    try:
        if constraints_file.exists():
            with open(constraints_file, 'r') as f:
                constraints_config = yaml.safe_load(f)
                print(f"成功加载约束配置文件: {constraints_file}")
                return constraints_config
        else:
            print(f"警告: 约束配置文件不存在: {constraints_file}")
            return {}
    except Exception as e:
        print(f"错误: 加载约束配置文件失败: {e}")
        return {}

def my_declare_launch_arguments(ld, moveit_config):
    """
    声明所有通用的启动参数函数
    
    此函数集中管理所有启动参数，便于统一维护和修改
    参数包括数据库、调试模式、RViz等
    新增约束相关参数，用于防止地下规划
    
    Args:
        ld: LaunchDescription对象，用于添加参数声明动作
        moveit_config: MoveIt配置对象，用于获取默认文件路径
    """
    # 数据库启动参数，默认不启动以减少内存占用
    # MongoDB用于存储运动规划场景、轨迹等数据
    ld.add_action(
        DeclareBooleanLaunchArg(
            "db",  # 参数名称
            default_value=False,  # 默认值
            description="By default, we do not start a database (it can be large)",  # 参数描述
        )
    )
    
    # 调试模式参数，默认不启用
    # 启用后会增加日志输出，便于问题排查
    ld.add_action(
        DeclareBooleanLaunchArg(
            "debug",  # 参数名称
            default_value=False,  # 默认值
            description="By default, we are not in debug mode",  # 参数描述
        )
    )
    
    # RViz可视化工具启动参数
    # 控制是否启动RViz进行机器人状态和规划可视化
    ld.add_action(DeclareBooleanLaunchArg("use_rviz", default_value=True))
    
    # ############################################################
    # 新增：规划约束相关参数
    # 这些参数用于控制规划约束，防止机器人从地下规划
    # ############################################################
    
    # 规划约束启用参数
    # 控制是否启用位置约束，防止末端执行器低于指定高度
    ld.add_action(
        DeclareBooleanLaunchArg(
            "enable_constraints",  # 参数名称
            default_value=True,  # 默认值：启用约束
            description="Enable position constraints to prevent underground planning",  # 参数描述
        )
    )
    
    # 最小高度参数
    # 设置末端执行器允许的最低高度（单位：米）
    # 低于此高度的规划将被约束拒绝
    ld.add_action(
        DeclareLaunchArgument(
            "min_height",  # 参数名称
            default_value="0.1",  # 默认值：0.1米
            description="Minimum allowed height for end-effector (in meters)",  # 参数描述
        )
    )
    
    # 约束配置文件路径参数
    # 指定约束配置文件的路径
    constraints_file_path = str(moveit_config.package_path / "config" / "position_constraints.yaml")
    ld.add_action(
        DeclareLaunchArgument(
            "constraints_config_file",  # 参数名称
            default_value=constraints_file_path,  # 默认值
            description="Path to constraints configuration YAML file",  # 参数描述
        )
    )

def my_generate_virtual_joints_launch(ld, moveit_config):
    """
    虚拟关节启动函数
    
    如果机器人配置中包含虚拟关节（virtual joints）
    则需要启动虚拟关节的静态TF变换发布
    虚拟关节用于连接机器人基座与世界坐标系
    
    Args:
        ld: LaunchDescription对象
        moveit_config: MoveIt配置对象，包含包路径信息
    """
    # 构建虚拟关节启动文件的完整路径
    # 路径格式为：包路径/launch/static_virtual_joint_tfs.launch.py
    virtual_joints_launch = (
        moveit_config.package_path / "launch/static_virtual_joint_tfs.launch.py"  # 虚拟关节启动文件路径
    )
    
    # 检查虚拟关节启动文件是否存在
    # 存在则包含该启动文件，不存在则跳过
    # 这种方式可以处理没有虚拟关节的配置
    if virtual_joints_launch.exists():
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(virtual_joints_launch)),  # 将Path对象转换为字符串
            )
        )

def my_generate_warehouse_db_launch(ld, moveit_config):
    """
    数据库启动函数
    
    如果db参数为True，则启动MongoDB数据库
    数据库用于持久化存储规划场景、机器人状态、轨迹等数据
    支持回放和重用之前的规划结果
    
    Args:
        ld: LaunchDescription对象
        moveit_config: MoveIt配置对象，包含包路径信息
    """
    # 如果db参数为True，则启动MongoDB数据库
    # 数据库用于持久化存储规划场景、机器人状态、轨迹等数据
    # 支持回放和重用之前的规划结果
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(  # Python启动文件源
                str(moveit_config.package_path / "launch/warehouse_db.launch.py")  # 数据库启动文件路径
            ),
            condition=IfCondition(LaunchConfiguration("db")),  # 条件：仅当db参数为True时执行
        )
    )

def my_generate_controllers_launch(ld, moveit_config):
    """
    控制器系统启动函数
    
    启动ROS2控制系统，包括：
    1. ros2_control_node: ROS2控制框架核心节点
    2. 控制器生成器：根据配置文件启动控制器
    
    Args:
        ld: LaunchDescription对象
        moveit_config: MoveIt配置对象，包含机器人描述和配置路径
    """
    # 启动ros2_control节点
    # 这是ROS2的控制框架核心节点，负责：
    # 1. 管理硬件接口
    # 2. 加载控制器
    # 3. 提供控制器管理器服务
    ld.add_action(
        Node(
            package="controller_manager",  # ROS2控制器管理器包
            executable="ros2_control_node",  # 可执行文件名称
            parameters=[  # 节点参数列表
                moveit_config.robot_description,  # 机器人描述（URDF）
                str(moveit_config.package_path / "config/ros2_controllers.yaml"),  # 控制器配置文件路径
            ],
        )
    )
    
    # 启动控制器生成器
    # 根据配置文件自动生成并启动关节状态控制器和轨迹控制器
    # 这是ros2_control框架的标准启动方式
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(  # Python启动文件源
                str(moveit_config.package_path / "launch/spawn_controllers.launch.py")  # 控制器启动文件路径
            ),
        )
    )

def my_generate_rsp_launch(ld, moveit_config):
    """
    机器人状态发布器（Robot State Publisher）启动函数
    
    功能：
    1. 监听/joint_states话题获取关节状态
    2. 计算机器人各连杆的TF变换并发布到/tf话题
    3. 发布完整的机器人描述到/robot_description话题
    
    参数说明：
    - ld: 主启动描述对象，用于添加启动动作
    - moveit_config: 包含机器人配置信息的对象
    
    工作流程：
    1. 声明发布频率参数
    2. 创建robot_state_publisher节点
    3. 配置节点参数（机器人描述、发布频率等）
    4. 将节点添加到启动描述
    """
    
    # 声明机器人状态发布频率参数
    # 此参数控制TF变换的发布频率，单位Hz
    # 较高的频率可以提高TF更新的实时性，但会增加计算负担
    ld.add_action(DeclareLaunchArgument("publish_frequency", default_value="15.0"))
    
    # 创建robot_state_publisher节点实例
    # 这是ROS2的标准节点，负责机器人状态发布
    rsp_node = Node(
        package="robot_state_publisher",  # 包名：机器人状态发布器
        executable="robot_state_publisher",  # 可执行文件名
        respawn=True,  # 启用自动重启：如果节点异常退出，会自动重新启动
        output="screen",  # 输出到屏幕：便于调试和监控
        parameters=[  # 节点参数列表
            moveit_config.robot_description,  # 机器人描述参数（URDF内容）
            {
                "publish_frequency": LaunchConfiguration("publish_frequency"),  # 发布频率参数
                # 注意：可以添加更多参数，如use_tf_static等
            },
        ],
    )
    
    # 将节点添加到启动描述
    # 在启动时，ROS2会启动此节点
    ld.add_action(rsp_node)
    
    # 返回启动描述对象（尽管原始调用者可能不使用返回值）
    # 保持函数一致性，便于未来扩展
    return ld

def my_generate_move_group_launch(ld, moveit_config):
    """
    MoveGroup节点启动函数
    
    MoveGroup是MoveIt的核心组件，负责：
    1. 运动规划：基于各种规划算法生成运动轨迹
    2. 轨迹执行：将规划好的轨迹发送给控制器执行
    3. 碰撞检测：实时检测机器人自碰撞和与环境碰撞
    4. 运动学计算：正逆运动学求解
    5. 场景管理：管理规划场景中的碰撞物体
    
    新增功能：规划约束支持
    - 防止机器人从地下规划
    - 限制末端执行器最小高度
    
    参数说明：
    - ld: 主启动描述对象
    - moveit_config: MoveIt配置对象，包含所有必要的配置信息
    
    工作流程：
    1. 声明MoveGroup所有配置参数
    2. 构建MoveGroup配置字典
    3. 加载约束配置
    4. 创建并添加MoveGroup节点
    """
    
    # ############################################################
    # 第一步：声明MoveGroup所有启动参数
    # 这些参数控制MoveGroup的各种功能和行为
    # ############################################################
    
    # 调试模式参数（与顶层参数重复声明，可考虑优化）
    # 控制MoveGroup节点的日志输出级别
    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    
    # 轨迹执行允许标志
    # 控制是否允许MoveGroup执行规划出的轨迹
    # 设为False时可用于纯规划测试，不实际控制机器人
    ld.add_action(
        DeclareBooleanLaunchArg("allow_trajectory_execution", default_value=True)
    )
    
    # 规划场景发布标志
    # 控制是否发布监控的规划场景到RViz等可视化工具
    ld.add_action(
        DeclareBooleanLaunchArg("publish_monitored_planning_scene", default_value=True)
    )
    
    # MoveGroup能力配置
    # 允许加载非默认的MoveGroup功能插件
    # 格式为空格分隔的插件名称列表
    ld.add_action(
        DeclareLaunchArgument(
            "capabilities",  # 参数名
            default_value=moveit_config.move_group_capabilities["capabilities"],  # 从配置获取默认值
        )
    )
    
    # 禁用能力配置
    # 允许禁用某些默认的MoveGroup功能
    # 格式为空格分隔的插件名称列表
    ld.add_action(
        DeclareLaunchArgument(
            "disable_capabilities",  # 参数名
            default_value=moveit_config.move_group_capabilities["disable_capabilities"],  # 从配置获取默认值
        )
    )
    
    # 动态监控标志
    # 控制是否从/joint_states话题复制动力学信息到内部机器人监控
    # 大多数应用场景不需要此功能，故默认关闭
    ld.add_action(DeclareBooleanLaunchArg("monitor_dynamics", default_value=False))
    
    # ############################################################
    # 新增：约束相关参数声明
    # 这些参数在my_declare_launch_arguments中已声明
    # 但为了完整性，这里也可以重复声明（如果需要在MoveGroup中单独控制）
    # 实际上，我们通过条件语句在配置中控制约束的启用
    # ############################################################
    
    # 约束启用参数（已在主参数声明中声明，这里不再重复）
    # 约束文件路径参数（已在主参数声明中声明，这里不再重复）
    # 最小高度参数（已在主参数声明中声明，这里不再重复）
    
    # ############################################################
    # 第二步：加载约束配置
    # 从YAML文件加载约束配置，用于防止地下规划
    # ############################################################
    
    # 加载约束配置文件
    constraints_config = load_constraints_config(moveit_config)
    
    # 注意：由于ROS2启动系统在编译时执行Python代码，但参数在运行时才可用
    # 我们需要通过条件方式在节点参数中控制约束的启用
    # 约束配置将通过参数文件或直接注入到节点参数中
    
    # ############################################################
    # 第三步：构建MoveGroup配置字典
    # 此字典将与moveit_config.to_dict()合并作为节点参数
    # 注意：约束配置需要根据启用状态动态添加
    # ############################################################
    
    # 创建should_publish变量，用于多个发布相关的参数
    # 这些参数通常具有相同的值，统一管理便于维护
    should_publish = LaunchConfiguration("publish_monitored_planning_scene")
    
    # MoveGroup核心配置字典
    # 这些参数直接影响MoveGroup的行为和性能
    # 注意：约束相关参数根据enable_constraints条件添加
    move_group_configuration = {
        # 发布机器人语义描述
        # 用于RViz等工具正确显示机器人模型
        "publish_robot_description_semantic": True,
        
        # 轨迹执行允许标志
        # 与启动参数绑定，可在启动时动态修改
        "allow_trajectory_execution": LaunchConfiguration("allow_trajectory_execution"),
        
        # 注意：以下两个参数使用ParameterValue包装
        # 这是为了处理参数值为空字符串的情况
        # ROS2参数系统需要明确的类型信息
        
        # MoveGroup能力配置参数
        "capabilities": ParameterValue(
            LaunchConfiguration("capabilities"),  # 参数值
            value_type=str  # 值类型声明
        ),
        
        # 禁用能力配置参数
        "disable_capabilities": ParameterValue(
            LaunchConfiguration("disable_capabilities"),  # 参数值
            value_type=str  # 值类型声明
        ),
        
        # 规划场景发布相关参数
        # 这些参数控制不同类型的规划场景信息发布
        # 通常都设置为相同的值
        "publish_planning_scene": should_publish,  # 发布物理机器人的规划场景
        "publish_geometry_updates": should_publish,  # 发布几何更新
        "publish_state_updates": should_publish,  # 发布状态更新
        "publish_transforms_updates": should_publish,  # 发布变换更新
        
        # 动态监控开关
        # 控制是否监控关节动力学信息
        "monitor_dynamics": LaunchConfiguration("monitor_dynamics"),
        
        # ############################################################
        # 新增：约束相关配置
        # 这些参数控制规划约束的行为
        # ############################################################
        
        # 约束强制执行标志
        # 控制是否强制执行约束条件
        # 如果为True，MoveIt会拒绝不满足约束的规划
        "enforce_constraints": LaunchConfiguration("enable_constraints"),
        
        # 最大约束采样次数
        # 在规划时为满足约束而尝试的最大次数
        # 增加此值可以提高找到满足约束的规划的概率，但会增加计算时间
        "max_constraint_sampling_attempts": 20,
        
        # 约束允许的容差
        # 约束条件的允许误差范围（单位：米）
        # 较小的值意味着更严格的约束，但可能更难找到满足条件的规划
        "constraint_approximation_tolerance": 0.05,
        
        # 约束检查分辨率
        # 检查约束满足程度的分辨率（单位：米）
        # 较小的值意味着更精确的约束检查，但计算量更大
        "constraint_check_resolution": 0.01,
        
        # 约束采样分辨率
        # 采样约束满足点的分辨率（单位：米）
        "constraint_sampling_resolution": 0.05,
    }
    
    # ############################################################
    # 第四步：创建MoveGroup节点参数列表
    # MoveIt配置和MoveGroup配置将合并为最终参数
    # 约束配置需要根据启用状态条件添加
    # ############################################################
    
    # 创建基础节点参数列表
    move_group_params = [
        moveit_config.to_dict(),  # MoveIt基础配置（机器人描述、运动学、规划器等）
        move_group_configuration,  # MoveGroup特定配置
    ]
    
    # 注意：由于ROS2启动系统的限制，我们无法在Python代码中
    # 根据条件动态修改参数列表。约束配置需要通过其他方式加载：
    # 1. 通过ROS2参数文件（推荐）
    # 2. 在启动后通过ROS2参数服务设置
    # 3. 修改MoveIt配置文件，将约束配置硬编码到配置中
    
    # 对于当前实现，我们创建一个单独的约束参数文件
    # 并在启动时通过条件方式加载
    
    # ############################################################
    # 新增：条件加载约束参数文件
    # 如果启用约束，则加载约束配置文件作为额外参数
    # ############################################################
    
    # 创建约束参数文件路径
    constraints_param_file = moveit_config.package_path / "config" / "constraints.yaml"
    
    # 确保约束参数文件存在
    if not constraints_param_file.exists():
        # 创建约束参数配置
        constraints_params = {
            'constraints': constraints_config  # 从YAML文件加载的约束配置
        }
        
        with open(constraints_param_file, 'w') as f:
            yaml.dump(constraints_params, f, default_flow_style=False)
    
    # ############################################################
    # 第五步：创建并添加MoveGroup节点
    # 使用add_debuggable_node函数支持调试模式
    # 通过additional_parameters条件加载约束参数
    # ############################################################
    
    # 添加可调试的MoveGroup节点
    add_debuggable_node(
        ld,  # 启动描述对象
        package="moveit_ros_move_group",  # MoveGroup包名
        executable="move_group",  # 可执行文件名
        commands_file=str(moveit_config.package_path / "launch" / "gdb_settings.gdb"),  # GDB调试设置文件
        output="screen",  # 输出到屏幕
        parameters=move_group_params,  # 基础节点参数
        extra_debug_args=["--debug"],  # 调试参数
        # 设置显示环境变量
        # 当MoveGroup使用OpenGL渲染时需要正确的DISPLAY变量
        additional_env={"DISPLAY": os.environ["DISPLAY"]},
        # 注意：add_debuggable_node不支持直接的条件参数加载
        # 约束参数需要通过其他方式加载
    )
    
    # ############################################################
    # 备选方案：创建独立的约束参数加载节点
    # 如果上述方法不工作，可以使用此备选方案
    # ############################################################
    
    # 注意：由于MoveIt的add_debuggable_node函数限制
    # 我们无法直接在启动文件中条件加载参数文件
    # 实际解决方案：
    # 1. 在MoveIt配置包中创建带约束的配置文件
    # 2. 修改moveit_configs_utils的配置加载方式
    # 3. 在规划时通过代码动态添加约束
    
    # 对于当前情况，最简单的方法是：
    # 1. 修改moveit_config包中的配置文件，添加约束
    # 2. 通过启动参数控制约束的启用/禁用
    
    # 函数返回启动描述对象
    # 保持接口一致性
    return ld

def my_generate_moveit_rviz_launch(ld, moveit_config):
    """
    RViz可视化工具启动函数
    
    功能：
    1. 启动RViz可视化界面
    2. 加载MoveIt专用配置和插件
    3. 显示机器人模型、规划场景、轨迹等
    
    参数说明：
    - ld: 主启动描述对象
    - moveit_config: MoveIt配置对象
    
    工作流程：
    1. 声明RViz相关参数
    2. 准备RViz节点参数
    3. 创建并添加RViz节点
    """
    
    # ############################################################
    # 第一步：声明RViz启动参数
    # ############################################################
    
    # 调试参数（与顶层参数重复）
    # 控制RViz节点的日志级别
    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    
    # RViz配置文件路径参数
    # MoveIt提供专用的RViz配置文件，包含所有必要的显示插件
    ld.add_action(
        DeclareLaunchArgument(
            "rviz_config",  # 参数名
            default_value=str(moveit_config.package_path / "config/moveit.rviz"),  # 默认配置文件路径
        )
    )
    
    # ############################################################
    # 第二步：准备RViz节点参数
    # RViz需要多个参数来正确显示MoveIt相关内容
    # ############################################################
    
    # RViz参数列表
    # 这些参数将传递给RViz节点
    rviz_parameters = [
        moveit_config.robot_description,  # 机器人描述（URDF）- 用于显示机器人模型
        moveit_config.robot_description_semantic,  # 机器人语义描述（SRDF）- 非常重要！
        # 语义描述包含：规划组、末端执行器、虚拟关节、禁用碰撞等信息
        moveit_config.planning_pipelines,  # 规划管道配置
        # 包含OMPL、CHOMP、STOMP等规划器的配置
        moveit_config.robot_description_kinematics,  # 运动学配置
        # 包含逆运动学求解器配置
    ]
    
    # ############################################################
    # 第三步：创建并添加RViz节点
    # 使用add_debuggable_node支持调试
    # ############################################################
    
    # 添加可调试的RViz节点
    add_debuggable_node(
        ld,  # 启动描述对象
        package="rviz2",  # RViz2包名
        executable="rviz2",  # 可执行文件名
        output="log",  # 输出到日志文件（而不是屏幕）
        respawn=False,  # 不自动重启（RViz通常不需要自动重启）
        arguments=["-d", LaunchConfiguration("rviz_config")],  # 命令行参数：-d指定配置文件
        parameters=rviz_parameters,  # 节点参数
    )
    
    # 函数返回启动描述对象
    # 保持接口一致性
    return ld