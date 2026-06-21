#!/usr/bin/env python3
import can
import time

class Nek:
    def __init__(self):
        self.bus = can.interface.Bus(channel='can1', interface='socketcan')
        self.can_id_map = {
            'motor_1': 0x141,
            'motor_2': 0x142,
            'motor_3': 0x143
        }
        self.init_motor()

    def __del__(self):
        if hasattr(self, 'bus') and self.bus:
            self.bus.shutdown()

    def init_motor(self):
        for motor_id in self.can_id_map:
            msg = self.send_and_read_motor_data(motor_id, [0x90, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0])
            location = msg.data[2] + msg.data[3] * 256
            if location > 0x4000:
                location = 0
            else:
                location = 1
            msg = self.send_and_read_motor_data(motor_id, [0xA5, location, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0])

    def set_zero(self):
        print('set zero need power off')
        for motor_id in self.can_id_map:
            self.send_and_read_motor_data(motor_id, [0x19, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0])

    def send_and_read_motor_data(self, motor_id, data):
        self.send_can_message(motor_id, data)
        return self.receive_can_message()

    def send_can_message(self, motor_id, data):
        msg = can.Message(
            arbitration_id=self.can_id_map[motor_id],
            data=data,
            is_extended_id=False
        )
        self.bus.send(msg)

    def receive_can_message(self):
        msg = self.bus.recv()
        return msg

    def close(self):
        """显式关闭CAN总线"""
        if self.bus:
            self.bus.shutdown()

if __name__ == '__main__':
    nek = Nek()
    try:
        # 在这里添加您的主要逻辑
        print("CAN总线已初始化")
        # 例如：nek.set_zero()
    finally:
        # 确保程序结束时正确关闭CAN总线
        nek.close()
        print("CAN总线已关闭")