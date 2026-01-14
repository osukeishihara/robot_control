#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool

class RobotStateMachine:
    def __init__(self):
        rospy.init_node('state_machine', anonymous=True)

        # --- 状態定義 ---
        self.STATE_DRIVING = "DRIVING"   # 通常走行（学習モデルの指示に従う）
        self.STATE_STOP    = "STOP"      # 障害物検知による停止
        self.STATE_RECOVERY = "RECOVERY" # 回避行動（旋回など）
        
        self.current_state = self.STATE_DRIVING
        self.model_twist = Twist() # 学習モデルから届く速度

        # --- パブリッシャー ---
        # 最終的にロボット（モーター）に送るトピック
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        # シナリオマネージャーへ再計算を依頼するトピック
        self.replan_pub = rospy.Publisher('/request_replanning', Bool, queue_size=1)

        # --- サブスクライバー ---
        # 1. 学習モデルの走行ノード（既存の出力）
        rospy.Subscriber('/model_cmd_vel', Twist, self.model_callback)
        # 2. VLMノードの判定結果
        rospy.Subscriber('/vlm/obstacle_check', String, self.vlm_callback)
        # 3. シナリオマネージャーからの指示（回避ルート計算完了通知）
        rospy.Subscriber('/scenario_command', String, self.scenario_callback)

        # メインループ（10Hzで速度をパブリッシュ）
        self.timer = rospy.Timer(rospy.Duration(0.2), self.control_loop)
        
        rospy.loginfo("StateMachine Node Started. Initial State: DRIVING")

    def model_callback(self, msg):
        """学習モデルからの走行速度を保持"""
        self.model_twist = msg

    def vlm_callback(self, msg):
        """VLMの結果を受けて状態を切り替える"""
        if msg.data == "はい" and self.current_state == self.STATE_DRIVING:
            rospy.logwarn("!!! OBSTACLE DETECTED !!! Switching to STOP state.")
            self.current_state = self.STATE_STOP
            # シナリオマネージャーに「通行止めだからルートを再計算して」と伝える
            self.replan_pub.publish(True)

    def scenario_callback(self, msg):
        """シナリオマネージャーから新しいルート指示が来たら回避行動へ"""
        if self.current_state == self.STATE_STOP:
            rospy.loginfo("New scenario received. Switching to RECOVERY (Turning).")
            self.current_state = self.STATE_RECOVERY

    def control_loop(self, event):
        """現在の状態に応じて cmd_vel を発行"""
        out_vel = Twist()

        if self.current_state == self.STATE_DRIVING:
            # 通常走行：学習モデルの値をそのまま出力
            out_vel = self.model_twist

        elif self.current_state == self.STATE_STOP:
            # 停止状態：速度をすべて 0 にする
            out_vel.linear.x = 0.0
            out_vel.angular.z = 0.0

        elif self.current_state == self.STATE_RECOVERY:
            # 回避行動：例えば、その場でゆっくり旋回する（180度向きを変える想定）
            rospy.loginfo("RECOVERY: Turning...")
            out_vel.linear.x = 0.0
            out_vel.angular.z = 0.6 # 旋回速度
            # 旋回時間などは、実際にはタイマーやIMUで管理するのが理想ですが、
            # ここでは簡単のため、旋回後に自動でDRIVINGに戻る例とします。
            self.cmd_pub.publish(out_vel)
            rospy.sleep(5.0) # 5秒間旋回
            rospy.loginfo("Turn complete. Returning to DRIVING state.")
            self.current_state = self.STATE_DRIVING

        self.cmd_pub.publish(out_vel)

if __name__ == '__main__':
    try:
        RobotStateMachine()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass