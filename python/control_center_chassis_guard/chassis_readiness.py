"""Observe the native base's motion permission; never request motor power."""
import os
import time


class ChassisReadiness:
    def __init__(self, node, *, enabled=None, clock=time.monotonic, message_type=None):
        self.enabled = (os.environ.get('ROBOT_PLATFORM_NATIVE_ARM_CONTROL') == '1'
                        if enabled is None else bool(enabled))
        self.clock = clock
        self.status = None
        self.received_at = None
        self.subscription = None
        if self.enabled:
            if message_type is None:
                from autolife_control_msgs.msg import MotionStatus
                message_type = MotionStatus
            self.subscription = node.create_subscription(message_type, '/motion/status', self.receive, 1)

    def receive(self, message):
        self.status = message
        self.received_at = self.clock()

    def description(self):
        try:
            return self._description()
        except (AttributeError, TypeError, ValueError) as exc:
            return '许可格式异常', f'厂家运动状态与当前 SDK 不匹配，禁止底盘运动：{exc}'

    def _description(self):
        if not self.enabled:
            return '厂家接口', ''
        if self.received_at is None or self.clock()-self.received_at > 1.0:
            return '状态待确认', '未收到新鲜的厂家运动许可，请检查机械臂服务连接。'
        status = self.status
        if status.power_loss_hold or status.power_loss_recovering or status.protection:
            return '厂家保护中', str(status.error or '请先处理厂家急停或掉电保护，再解锁电机。')
        if status.pending:
            return '上电处理中', '厂家电机正在转换电源状态，请等待完成后重新按方向键。'
        if not status.allows_motion:
            return '运动未获许可', ('请到“全身关节”核对电机上电和保护状态。恢复后请重新按方向键或选择航点，'
                               '启动导航或建图不会自动给电机上电。')
        buses = [bus for bus in status.buses if bus.base]
        if (not buses or any(not bus.power_enabled or bus.transaction_active or
                             not bus.heartbeat_ready or bus.heartbeat_lost or bus.lost_joints
                             for bus in buses)):
            return '底盘反馈异常', '厂家底盘电源或通信未就绪，请先恢复底盘总线。'
        # A powered, responding base can still be in HOLD. Consult the SDK's
        # base output, not the legacy whole-body motor_enable_state boolean.
        for bus in buses:
            if bus.output != getattr(type(bus), 'OUTPUT_RUN', 2):
                return '底盘未允许运动', (f'厂家 {bus.name} 输出状态为 {bus.output}，尚未进入 RUN。'
                                  '请等待电源转换完成并检查保护状态。')
        return '运动许可正常', ''

    def error(self):
        return self.description()[1]
