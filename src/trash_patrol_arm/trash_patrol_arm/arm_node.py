import rclpy
from rclpy.node import Node
from threading import Thread

# 团队契约消息（trash_patrol_interfaces，Humble/Jazzy 都有）
from trash_patrol_interfaces.msg import NavArrived, ArmReady, GraspResult

# ---- 真机依赖（仅这台 Jazzy + xos 机器有，团队 Humble 环境暂时没有）----
# 填内部逻辑时打开；package.xml 暂不声明这些依赖（避免团队 build 挂）
# from ros2_bridge_msgs.msg import ArmCtrl, MotorCtrl, RobotState
# from robotiq_2f85.msg import GripperCommand
# from rclpy.qos import QoSProfile, ReliabilityPolicy

# URDF 不入库：路径做成参数，默认指本地已有的那份
URDF_DEFAULT = '/home/nvidia/roomcleaning_robot/urdf/tianyi25_urdf_wholebody.urdf'


class ArmNode(Node):
    def __init__(self):
        super().__init__('trash_patrol_arm')

        self.declare_parameter('urdf_path', URDF_DEFAULT)

        # ---- 契约接口（已对齐，别改话题名和消息类型）----
        self.pub_ready = self.create_publisher(
            ArmReady, '/trash_patrol/arm/ready', 10)
        self.pub_grasp = self.create_publisher(
            GraspResult, '/trash_patrol/arm/grasp_result', 10)
        self.create_subscription(
            NavArrived, '/trash_patrol/nav/arrived', self.on_arrived, 10)

        # ---- TODO 1：真机层初始化（填内部逻辑时补）----
        # a. 加载 URDF + 取左臂链 + 可动关节
        #    参考 /home/nvidia/roomcleaning_robot/scripts/urdf_ik.py
        #      u = Urdf(self.get_parameter('urdf_path').value)
        #      chain = u.chain('left_tcp_link', u.root_link())
        #      mov = u.movable(chain)
        # b. 订阅 /robot_state 缓存当前关节角（self.pos {电机号: rad}）
        #    参考 roomcleaning_robot/scripts/grasp_demo.py on_state / wait_for_state
        # c. create_publisher /arm/cmd 和 /left_gripper/command
        #    /arm/cmd 订阅者检查带 DDS 重试（参考 grasp_demo check_channels）

        self.get_logger().info('trash_patrol_arm 已启动，等待 /trash_patrol/nav/arrived')

    # ---------------------------------------------------------------
    def on_arrived(self, msg: NavArrived):
        """IF-08：导航到位。抓取是耗时操作，放后台线程不阻塞回调。"""
        task_id = msg.task_id
        self.get_logger().info('收到 nav/arrived: task=%s' % task_id)
        # msg.final_pose 是 map 系；开发阶段可先手动喂 base 系目标测 IK
        Thread(target=self._do_grasp, args=(task_id,), daemon=True).start()

    def _do_grasp(self, task_id):
        # ---- 步骤 1：5s 内发 arm/ready（IF-09）----
        ready = ArmReady()
        ready.task_id = task_id
        ready.ready = True
        ready.reason = 0          # 0正常 1未回零 2夹爪故障 3超工作空间
        ready.stamp = self.get_clock().now().to_msg()
        self.pub_ready.publish(ready)
        # TODO 2：状态异常时 ready=False + 对应 reason，直接 return 不抓

        # ---- 步骤 2：执行抓取（填核心逻辑）----
        # TODO 3：取目标（base_link 系 xyz + 姿态）
        #         map→base_link 转换等 M2 导航 TF 起来再接；现在先手动给
        # TODO 4：IK 解算 → q_target（参考 urdf_ik.solve_ik）
        # TODO 5：插值运动到位（参考 grasp_demo.move_to_pose，限速/钳制/堵转）
        #         构帧契约别破：reserved=165, frame_id="arm", mode=0, 14电机, >=10Hz
        # TODO 6：夹爪闭合（参考 grasp_demo.grip_send，position=255）
        ok = False
        failure_reason = 0   # 0无 1抓空 2滑落 3超时 4碰撞 5不在视野
        retry_index = 0      # 0首次 1重抓（最多1次）

        # ---- 步骤 3：30s 内发 grasp_result（IF-10）----
        result = GraspResult()
        result.task_id = task_id
        result.result = 0 if ok else 1
        result.failure_reason = failure_reason
        result.retry_index = retry_index
        result.stamp = self.get_clock().now().to_msg()
        self.pub_grasp.publish(result)
        self.get_logger().info('发布 grasp_result: task=%s result=%d'
                               % (task_id, result.result))


def main():
    rclpy.init()
    node = ArmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
