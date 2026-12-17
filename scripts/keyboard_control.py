#!/usr/bin/env python3
"""Terminal keyboard control; match interlock and dead-man timeout."""
import select
import sys
import termios
import tty
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class Keyboard(Node):
    def __init__(self):
        super().__init__('football_keyboard')
        self.pub=self.create_publisher(Twist,'/manual_car/cmd_vel',10)
        self.sub=self.create_subscription(Bool,'/football/play_enabled',self.gate,10)
        self.enabled=False; self.last_gate=0.; self.last_key=0.; self.command=(0.,0.)
    def gate(self,msg):
        self.last_gate=time.monotonic()
        self.enabled=msg.data
        if not self.enabled: self.command=(0.,0.)
    def send(self):
        now=time.monotonic(); m=Twist()
        if self.enabled and now-self.last_gate<.6 and now-self.last_key<.35:
            m.linear.x,m.angular.z=self.command
        self.pub.publish(m)


def main():
    if not sys.stdin.isatty(): raise SystemExit('Run in an interactive terminal.')
    rclpy.init(); node=Keyboard(); fd=sys.stdin.fileno(); old=termios.tcgetattr(fd)
    controls={'w':(.18,0.),'s':(-.15,0.),'a':(0.,1.2),'d':(0.,-1.2),' ':(0.,0.)}
    print('MANUAL CAR: Hold W/S/A/D to drive; Space stops; Q quits.\nWait for PLAYING on scoreboard. Keep this terminal focused.')
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.025)
            if select.select([sys.stdin],[],[],0)[0]:
                key=sys.stdin.read(1).lower()
                if key=='q': break
                if key in controls and node.enabled:
                    node.command=controls[key]; node.last_key=time.monotonic()
            node.send(); time.sleep(.025)
    except KeyboardInterrupt: pass
    finally:
        termios.tcsetattr(fd,termios.TCSADRAIN,old)
        if rclpy.ok(): node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
