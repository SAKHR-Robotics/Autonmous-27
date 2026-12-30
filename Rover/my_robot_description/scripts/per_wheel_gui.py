#!/usr/bin/env python3
"""Simple Tkinter GUI to control each MarsRover1 steering and drive joint independently."""
import math
import threading
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


CORNERS = [
    ('left_front', 'Front Left (LF)', 0, 0),
    ('right_front', 'Front Right (RF)', 0, 1),
    ('left_rear', 'Rear Left (LR)', 1, 0),
    ('right_rear', 'Rear Right (RR)', 1, 1),
]


class PerWheelNode(Node):
    def __init__(self):
        super().__init__('per_wheel_gui')
        self.steer_pubs = {}
        self.wheel_pubs = {}
        self.steer_targets = {}
        self.wheel_targets = {}
        self.measured_pos = {}
        self.measured_vel = {}
        self._lock = threading.Lock()

        for corner, _, _, _ in CORNERS:
            self.steer_pubs[corner] = self.create_publisher(
                Float64, f'/mars_rover1/{corner}_steering_joint/command', 10)
            self.wheel_pubs[corner] = self.create_publisher(
                Float64, f'/mars_rover1/{corner}_wheel_joint/command', 10)
            self.steer_targets[corner] = 0.0
            self.wheel_targets[corner] = 0.0

        self.create_subscription(
            JointState, '/joint_states_gz', self._on_joint_state, qos_profile_sensor_data)
        self.create_timer(0.1, self._publish_all)

    def _on_joint_state(self, msg):
        with self._lock:
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    self.measured_pos[name] = msg.position[i]
                if i < len(msg.velocity):
                    self.measured_vel[name] = msg.velocity[i]

    def set_steer_deg(self, corner, deg):
        rad = max(-1.57, min(1.57, math.radians(deg)))
        with self._lock:
            self.steer_targets[corner] = rad

    def set_wheel_speed(self, corner, speed):
        with self._lock:
            self.wheel_targets[corner] = float(speed)

    def get_measured(self, corner):
        with self._lock:
            pos = self.measured_pos.get(f'{corner}_steering_joint', float('nan'))
            vel = self.measured_vel.get(f'{corner}_wheel_joint', float('nan'))
        return pos, vel

    def get_rocker_angles(self):
        with self._lock:
            left = self.measured_pos.get('left_rocker_joint', float('nan'))
            right = self.measured_pos.get('right_rocker_joint', float('nan'))
        return left, right

    def _publish_all(self):
        with self._lock:
            s_items = list(self.steer_targets.items())
            w_items = list(self.wheel_targets.items())
        for corner, rad in s_items:
            self.steer_pubs[corner].publish(Float64(data=rad))
        for corner, vel in w_items:
            self.wheel_pubs[corner].publish(Float64(data=vel))


class PerWheelApp:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        root.title('MarsRover1 — 4-Wheel Independent Control')
        root.configure(padx=12, pady=10)

        header = ttk.Label(
            root,
            text='MarsRover1 Per-Wheel Control  (Steering: +Left / -Right  |  Top View)',
            font=('TkDefaultFont', 11, 'bold'),
        )
        header.grid(row=0, column=0, columnspan=2, pady=(0, 10))

        self.steer_vars = {}
        self.speed_vars = {}
        self.meas_labels = {}

        for corner, label, r, c in CORNERS:
            frame = ttk.LabelFrame(root, text=label, padding=10)
            frame.grid(row=r + 1, column=c, padx=8, pady=6, sticky='nsew')

            s_var = tk.DoubleVar(value=0.0)
            v_var = tk.DoubleVar(value=0.0)
            self.steer_vars[corner] = s_var
            self.speed_vars[corner] = v_var

            ttk.Label(frame, text='Steering Angle (deg):').pack(anchor='w')
            s_scale = tk.Scale(
                frame, from_=-90, to=90, resolution=1, orient='horizontal',
                length=250, variable=s_var,
                command=lambda val, k=corner: self.node.set_steer_deg(k, float(val)),
            )
            s_scale.pack(fill='x')

            ttk.Label(frame, text='Wheel Speed (rad/s):').pack(anchor='w', pady=(6, 0))
            v_scale = tk.Scale(
                frame, from_=-5.0, to=5.0, resolution=0.1, orient='horizontal',
                length=250, variable=v_var,
                command=lambda val, k=corner: self.node.set_wheel_speed(k, float(val)),
            )
            v_scale.pack(fill='x')

            meas = ttk.Label(frame, text='Measured:  angle = --  |  vel = --')
            meas.pack(anchor='w', pady=(6, 4))
            self.meas_labels[corner] = meas

            ttk.Button(
                frame, text='Zero This Wheel',
                command=lambda k=corner: self.zero_corner(k),
            ).pack(anchor='e')

        presets = ttk.LabelFrame(root, text='Quick Presets & Actions', padding=8)
        presets.grid(row=3, column=0, columnspan=2, pady=(8, 0), sticky='ew')

        btns = [
            ('Center Steering (0°)', lambda: self.apply_steer(0, 0, 0, 0)),
            ('Stop All Wheels', lambda: self.apply_speed(0, 0, 0, 0)),
            ('Zero All', self.zero_all),
            ('Ackermann Left', lambda: self.apply_steer(46, 20, -48, -22)),
            ('X-Pivot Shape', lambda: self.apply_steer(-50, 49, 49, -50)),
            ('Crab +35°', lambda: self.apply_steer(35, 35, 35, 35)),
            ('Pivot Spin (w+)', lambda: (self.apply_steer(-50, 49, 49, -50), self.apply_speed(-2.0, 2.0, -2.0, 2.0))),
            ('Crab Drive +2', lambda: (self.apply_steer(35, 35, 35, 35), self.apply_speed(2.0, 2.0, 2.0, 2.0))),
        ]
        for idx, (text, cb) in enumerate(btns):
            ttk.Button(presets, text=text, command=cb).grid(
                row=idx // 4, column=idx % 4, padx=4, pady=3, sticky='ew')
        for col in range(4):
            presets.columnconfigure(col, weight=1)

        self.rocker_label = ttk.Label(
            root,
            text='Rocker Suspension:  Left = --  |  Right = --',
            font=('TkDefaultFont', 10),
        )
        self.rocker_label.grid(row=4, column=0, columnspan=2, pady=(8, 0))

        root.columnconfigure(0, weight=1)
        root.columnconfigure(1, weight=1)
        self._refresh_measured()

    def zero_corner(self, corner):
        self.steer_vars[corner].set(0.0)
        self.speed_vars[corner].set(0.0)
        self.node.set_steer_deg(corner, 0.0)
        self.node.set_wheel_speed(corner, 0.0)

    def apply_steer(self, lf, rf, lr, rr):
        for corner, deg in [('left_front', lf), ('right_front', rf),
                            ('left_rear', lr), ('right_rear', rr)]:
            self.steer_vars[corner].set(deg)
            self.node.set_steer_deg(corner, deg)

    def apply_speed(self, lf, rf, lr, rr):
        for corner, spd in [('left_front', lf), ('right_front', rf),
                            ('left_rear', lr), ('right_rear', rr)]:
            self.speed_vars[corner].set(spd)
            self.node.set_wheel_speed(corner, spd)

    def zero_all(self):
        self.apply_steer(0, 0, 0, 0)
        self.apply_speed(0, 0, 0, 0)

    def _refresh_measured(self):
        for corner, _, _, _ in CORNERS:
            pos, vel = self.node.get_measured(corner)
            p_txt = f'{math.degrees(pos):+5.1f}°' if math.isfinite(pos) else '--'
            v_txt = f'{vel:+5.2f} rad/s' if math.isfinite(vel) else '--'
            self.meas_labels[corner].config(text=f'Measured:  angle = {p_txt}  |  vel = {v_txt}')
        l_r, r_r = self.node.get_rocker_angles()
        l_txt = f'{math.degrees(l_r):+5.1f}°' if math.isfinite(l_r) else '--'
        r_txt = f'{math.degrees(r_r):+5.1f}°' if math.isfinite(r_r) else '--'
        self.rocker_label.config(text=f'Rocker Suspension:  Left = {l_txt}  |  Right = {r_txt}')
        self.root.after(150, self._refresh_measured)


def main():
    rclpy.init()
    node = PerWheelNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    PerWheelApp(root, node)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
