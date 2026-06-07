#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool, Float64
import threading
import time
import sys

class MockArena(Node):
    def __init__(self):
        super().__init__('mock_arena_task4')
        self.depth         = 0.0
        self.flare_visible = False
        self.flare_color   = ''
        self.flare_yaw_err = 0.0
        self.flare_dist    = 999.0
        self.ball_dropped  = False
        self.pub_depth  = self.create_publisher(Float64, '/mock/depth',           10)
        self.pub_fvis   = self.create_publisher(Bool,    '/mock/flare_visible',   10)
        self.pub_fcolor = self.create_publisher(String,  '/mock/flare_color',     10)
        self.pub_fyaw   = self.create_publisher(Float64, '/mock/flare_yaw_error', 10)
        self.pub_fdist  = self.create_publisher(Float64, '/mock/flare_dist',      10)
        self.pub_bdrop  = self.create_publisher(Bool,    '/mock/ball_dropped',    10)
        self.pub_order  = self.create_publisher(String,  '/comms/flare_order',    10)
        self.create_timer(0.1, self.publish_all)
        self.get_logger().info('MockArena ready')

    def publish_all(self):
        self.pub_depth.publish(Float64(data=float(self.depth)))
        self.pub_fvis.publish(Bool(data=bool(self.flare_visible)))
        self.pub_fcolor.publish(String(data=str(self.flare_color)))
        self.pub_fyaw.publish(Float64(data=float(self.flare_yaw_err)))
        self.pub_fdist.publish(Float64(data=float(self.flare_dist)))
        self.pub_bdrop.publish(Bool(data=bool(self.ball_dropped)))

def bump_flare(arena, color):
    print(f'[AUTO] showing {color}')
    arena.flare_visible = True
    arena.flare_color   = color
    arena.flare_yaw_err = 20.0
    arena.flare_dist    = 200.0
    time.sleep(1.0)
    for _ in range(4):
        arena.flare_yaw_err *= 0.3
        time.sleep(0.4)
    arena.flare_yaw_err = 0.0
    for _ in range(6):
        arena.flare_dist = max(0.0, arena.flare_dist - 35.0)
        time.sleep(0.3)
    print(f'[AUTO] bumping {color}')
    arena.ball_dropped = True
    time.sleep(0.4)
    arena.ball_dropped = False
    arena.flare_visible = False
    arena.flare_color   = ''
    arena.flare_dist    = 999.0
    time.sleep(2.0)

def auto_demo(arena):
    print('[AUTO] sending order R-B-Y')
    arena.pub_order.publish(String(data='R-B-Y'))
    time.sleep(1.0)
    print('[AUTO] diving')
    for _ in range(6):
        arena.depth += 0.2
        time.sleep(0.4)
    bump_flare(arena, 'R')
    bump_flare(arena, 'B')
    bump_flare(arena, 'Y')
    print('[AUTO] all 3 bumped!')

def keyboard_thread(arena):
    while True:
        try:
            line = input('> ').strip()
        except EOFError:
            break
        if not line:
            continue
        cmd = line[0].lower()
        arg = line[1:].strip()
        if cmd == 'q':
            rclpy.shutdown(); sys.exit(0)
        elif cmd == 'd':
            arena.depth += 0.2; print(f'depth={arena.depth:.2f}m')
        elif cmd == 'r':
            arena.flare_visible=True; arena.flare_color='R'; arena.flare_yaw_err=20.0; arena.flare_dist=200.0; print('RED flare')
        elif cmd == 'y':
            arena.flare_visible=True; arena.flare_color='Y'; arena.flare_yaw_err=20.0; arena.flare_dist=200.0; print('YELLOW flare')
        elif cmd == 'b':
            arena.flare_visible=True; arena.flare_color='B'; arena.flare_yaw_err=20.0; arena.flare_dist=200.0; print('BLUE flare')
        elif cmd == '1':
            arena.flare_yaw_err -= 30.0; print(f'yaw={arena.flare_yaw_err:.0f}')
        elif cmd == '2':
            arena.flare_yaw_err += 30.0; print(f'yaw={arena.flare_yaw_err:.0f}')
        elif cmd == '3':
            arena.flare_dist = max(0.0, arena.flare_dist-30.0); print(f'dist={arena.flare_dist:.0f}')
        elif cmd == '4':
            arena.flare_visible=False; arena.flare_color=''; print('flare hidden')
        elif cmd == '5':
            arena.ball_dropped=True; print('ball dropped!')
            threading.Thread(target=lambda: (time.sleep(0.5), setattr(arena,'ball_dropped',False)), daemon=True).start()
        elif cmd == 'o':
            arena.pub_order.publish(String(data=arg.upper())); print(f'order sent: {arg.upper()}')
        elif cmd == 'a':
            threading.Thread(target=auto_demo, args=(arena,), daemon=True).start()

def main():
    rclpy.init()
    arena = MockArena()
    threading.Thread(target=keyboard_thread, args=(arena,), daemon=True).start()
    try:
        rclpy.spin(arena)
    except KeyboardInterrupt:
        pass
    arena.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
