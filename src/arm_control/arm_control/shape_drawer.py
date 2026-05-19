"""
图形绘制节点 — 接收命令行，通过 TrajectoryServer 控制机械臂
"""
import rclpy
from rclpy.node import Node
from .trajectory_server import TrajectoryServer


class ShapeDrawer(Node):
    """高层图形绘制节点

    命令:
      move x y z         移动到坐标 (mm)
      circle cx cy cz r  画圆
      square x1 y1 z1 x2 y2 z2  画方形
      home               回零位
      q / quit           退出
    """

    def __init__(self):
        super().__init__('shape_drawer')
        self._server = TrajectoryServer()
        self.get_logger().info('ShapeDrawer ready')

    def move_to(self, x, y, z):
        self.get_logger().info(f'move_to: ({x:.1f}, {y:.1f}, {z:.1f}) mm')
        return self._server.move_to([x, y, z])

    def circle(self, cx, cy, cz, radius):
        self.get_logger().info(f'circle: center=({cx},{cy},{cz}) r={radius} mm')
        return self._server.draw_circle([cx, cy, cz], radius)

    def square(self, x1, y1, z1, x2, y2, z2):
        self.get_logger().info(f'square: ({x1},{y1},{z1}) to ({x2},{y2},{z2})')
        return self._server.draw_square([x1, y1, z1], [x2, y2, z2])

    def home(self):
        self.get_logger().info('Homing to zero')
        return self._server.set_joints([0.0] * 6)

    def interactive(self):
        print()
        print('=' * 60)
        print('  ShapeDrawer - 机械臂交互控制')
        print('  move x y z       - 直线移动到 (x,y,z) mm')
        print('  circle cx cy cz r - 画圆')
        print('  square x1 y1 z1 x2 y2 z2 - 画方形')
        print('  home             - 回零位')
        print('  q                - 退出')
        print('=' * 60)
        print()

        while rclpy.ok():
            try:
                cmd = input('cmd> ').strip()
                if not cmd:
                    continue
                parts = cmd.split()
                op = parts[0].lower()

                if op in ('q', 'quit', 'exit'):
                    break
                elif op == 'move':
                    x, y, z = map(float, parts[1:4])
                    self.move_to(x, y, z)
                elif op == 'circle':
                    cx, cy, cz, r = map(float, parts[1:5])
                    self.circle(cx, cy, cz, r)
                elif op == 'square':
                    x1, y1, z1, x2, y2, z2 = map(float, parts[1:7])
                    self.square(x1, y1, z1, x2, y2, z2)
                elif op == 'home':
                    self.home()
                else:
                    print(f'Unknown: {op}')
                    print('Available: move, circle, square, home, quit')
            except (ValueError, IndexError) as e:
                print(f'Error: {e} — check arguments')
            except KeyboardInterrupt:
                break


def main():
    rclpy.init()
    drawer = ShapeDrawer()
    try:
        drawer.interactive()
    except KeyboardInterrupt:
        pass
    drawer.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
