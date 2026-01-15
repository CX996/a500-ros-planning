"""
CR7机器人MoveIt启动文件
主启动文件，集成MoveIt所有核心组件
包含机器人状态发布、MoveGroup、RViz、控制器等功能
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
    # 第一部分：声明所有启动参数
    # 这些参数可以通过命令行或上层启动文件进行覆盖
    # ############################################################
    
    # 调用参数声明函数，统一管理所有启动参数
    my_declare_launch_arguments(ld)
    
    # ############################################################
    # 第二部分：启动虚拟关节TF发布
    # ############################################################
    
    # 如果机器人配置中包含虚拟关节（virtual joints）
    # 则需要启动虚拟关节的静态TF变换发布
    # 虚拟关节用于连接机器人基座与世界坐标系
    my_generate_virtual_joints_launch(ld, moveit_config)
    
    # ############################################################
    # 第三部分：启动核心功能模块
    # 按顺序启动机器人状态发布器、MoveGroup和RViz
    # 这是MoveIt运行的核心三件套
    # ############################################################
    
    # 启动机器人状态发布器（Robot State Publisher）
    # 功能：订阅/joint_states话题，发布机器人TF变换和robot_description
    my_generate_rsp_launch(ld, moveit_config)
    
    # 启动MoveGroup节点
    # 功能：提供运动规划、轨迹执行、碰撞检测等核心功能
    # 是MoveIt与用户交互的主要接口
    my_generate_move_group_launch(ld, moveit_config)
    
    # 启动RViz可视化界面
    # 功能：提供机器人状态、规划场景、轨迹等的可视化
    # 包含MoveIt专用的插件，如运动规划面板
    my_generate_moveit_rviz_launch(ld, moveit_config)
    
    # ############################################################
    # 第四部分：条件启动数据库
    # ############################################################
    
    # 如果db参数为True，则启动MongoDB数据库
    # 数据库用于持久化存储规划场景、机器人状态、轨迹等数据
    # 支持回放和重用之前的规划结果
    my_generate_warehouse_db_launch(ld, moveit_config)
    
    # ############################################################
    # 第五部分：启动控制器系统
    # ############################################################
    
    # 启动控制器系统的所有组件
    # 包括ros2_control节点和控制器生成器
    my_generate_controllers_launch(ld, moveit_config)
    
    # 返回完整的启动描述对象
    # ROS2启动系统将按顺序执行所有添加的动作
    return ld

def my_declare_launch_arguments(ld):
    """
    声明所有通用的启动参数函数
    
    此函数集中管理所有启动参数，便于统一维护和修改
    参数包括数据库、调试模式、RViz等
    
    Args:
        ld: LaunchDescription对象，用于添加参数声明动作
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
    
    参数说明：
    - ld: 主启动描述对象
    - moveit_config: MoveIt配置对象，包含所有必要的配置信息
    
    工作流程：
    1. 声明MoveGroup所有配置参数
    2. 构建MoveGroup配置字典
    3. 创建并添加MoveGroup节点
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
    # 第二步：构建MoveGroup配置字典
    # 此字典将与moveit_config.to_dict()合并作为节点参数
    # ############################################################
    
    # 创建should_publish变量，用于多个发布相关的参数
    # 这些参数通常具有相同的值，统一管理便于维护
    should_publish = LaunchConfiguration("publish_monitored_planning_scene")
    
    # MoveGroup核心配置字典
    # 这些参数直接影响MoveGroup的行为和性能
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
        "monitor_dynamics": False,  # 硬编码为False，可通过参数化改进
    }
    
    # ############################################################
    # 第三步：创建MoveGroup节点参数列表
    # MoveIt配置和MoveGroup配置将合并为最终参数
    # ############################################################
    
    # 创建节点参数列表
    # 顺序很重要：基础配置在前，特定配置在后
    move_group_params = [
        moveit_config.to_dict(),  # MoveIt基础配置（机器人描述、运动学、规划器等）
        move_group_configuration,  # MoveGroup特定配置
    ]
    
    # ############################################################
    # 第四步：创建并添加MoveGroup节点
    # 使用add_debuggable_node函数支持调试模式
    # ############################################################
    
    # 添加可调试的MoveGroup节点
    # add_debuggable_node是MoveIt提供的工具函数
    # 支持在调试模式下自动附加调试器
    add_debuggable_node(
        ld,  # 启动描述对象
        package="moveit_ros_move_group",  # MoveGroup包名
        executable="move_group",  # 可执行文件名
        commands_file=str(moveit_config.package_path / "launch" / "gdb_settings.gdb"),  # GDB调试设置文件
        output="screen",  # 输出到屏幕
        parameters=move_group_params,  # 节点参数
        extra_debug_args=["--debug"],  # 调试参数
        # 设置显示环境变量
        # 当MoveGroup使用OpenGL渲染时需要正确的DISPLAY变量
        additional_env={"DISPLAY": os.environ["DISPLAY"]},
    )
    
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