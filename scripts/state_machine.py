#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
import math

class RobotStateMachine:
    def __init__(self):
        rospy.init_node('state_machine', anonymous=True)

        # --- 状態定義 ---
        self.STATE_DRIVING = "DRIVING"
        self.STATE_STOP    = "STOP"
        self.STATE_RECOVERY = "RECOVERY"
        
        self.current_state = self.STATE_DRIVING
        self.model_twist = Twist()
        
        # --- オドメトリ・旋回用変数 ---
        self.current_yaw = 0.0
        self.start_yaw = 0.0
        self.turn_goal = math.pi # 180度
        
        # --- チャタリング対策 (5回蓄積) ---
        self.detection_count = 0
        self.THRESHOLD = 3

        # --- パブリッシャー ---
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.replan_pub = rospy.Publisher('/request_replanning', Bool, queue_size=1)

        # --- サブスクライバー (トピック名を「止まれていた時」のものに固定) ---
        rospy.Subscriber('/model_cmd_vel', Twist, self.model_callback)
        rospy.Subscriber('/vlm/obstacle_check', String, self.vlm_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)

        # メインループ (10Hz)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.control_loop)
        
        rospy.loginfo("！！！ステートマシン起動完了！！！")

    def odom_callback(self, msg):
        orientation_q = msg.pose.pose.orientation
        quaternion = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        _, _, yaw = euler_from_quaternion(quaternion)
        self.current_yaw = yaw

    def model_callback(self, msg):
        self.model_twist = msg

    def vlm_callback(self, msg):
        """VLMの結果を受けてカウントを増減させる"""
        text = msg.data
        
        # 肯定・否定の判定
        pos_words = ["はい", "見えます", "あります", "存在", "検出", "物体"]
        neg_words = ["いいえ", "見えません", "ありません", "ない", "存在しない"]
        
        is_positive = any(w in text for w in pos_words) and not any(w in text for w in neg_words)

        if self.current_state == self.STATE_DRIVING:
            if is_positive:
                self.detection_count += 1
                rospy.loginfo(f">>> 検知中: {self.detection_count}/{self.THRESHOLD} | 内容: {text}")
                if self.detection_count >= self.THRESHOLD:
                    rospy.logwarn("！！！障害物確定：STOP状態へ移行します！！！")
                    self.current_state = self.STATE_STOP
                    self.replan_pub.publish(True)
                    self.detection_count = 0
            else:
                if self.detection_count > 0:
                    self.detection_count -= 1 # 1回ミスしてもすぐ0にせず、カウントを下げるだけにする

    def get_angle_diff(self, a, b):
        diff = a - b
        while diff > math.pi: diff -= 2 * math.pi
        while diff < -math.pi: diff += 2 * math.pi
        return abs(diff)

    def control_loop(self, event):
        """現在の状態に応じて cmd_vel を発行"""
        out_vel = Twist()

        if self.current_state == self.STATE_DRIVING:
            out_vel = self.model_twist

        elif self.current_state == self.STATE_STOP:
            # 停止
            out_vel.linear.x = 0.0
            out_vel.angular.z = 0.0
            # 停止を確認して旋回へ（ここでは即座に移行）
            rospy.loginfo("旋回(RECOVERY)を開始します。")
            self.start_yaw = self.current_yaw
            self.current_state = self.STATE_RECOVERY

        elif self.current_state == self.STATE_RECOVERY:
            diff = self.get_angle_diff(self.current_yaw, self.start_yaw)
            if diff < self.turn_goal - 0.15: # 180度弱まで回転
                out_vel.linear.x = 0.0
                out_vel.angular.z = 0.6
            else:
                rospy.loginfo("旋回完了。通常走行に戻ります。")
                self.current_state = self.STATE_DRIVING

        self.cmd_pub.publish(out_vel)

if __name__ == '__main__':
    try:
        RobotStateMachine()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass