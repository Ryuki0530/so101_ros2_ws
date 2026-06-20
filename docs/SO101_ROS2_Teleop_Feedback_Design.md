# SO-101 ROS2 Teleoperation + Servo Feedback Acquisition Initial Design

作成日: 2026-06-18

## 目的
SO-101 follower/leaderを用いて、leaderによるテレオペレーションを行いながら、follower側のサーボフィードバックをROS2 topicとして取得・保存する基盤を構築する。最初の目的は、VLA学習ではなく、接触時に利用可能なサーボ信号を取得・可視化・記録できることを確認することである。

## 初期ゴール
- SO-101 followerからサーボフィードバックを周期的に取得する。
- leader armの関節状態を読み取り、follower armへ指令する。
- followerの現在状態・目標状態・フィードバックをROS2 topicとしてpublishする。
- rosbag2で同期ログを残す。
- 安全停止・速度制限・関節範囲制限を入れる。

## システム構成

```text
[SO-101 Leader Arm]
        |
        v
  so101_leader_node
        |
        | /so101/leader/joint_state
        v
   so101_teleop_node  ---- /so101/emergency_stop
        |
        | /so101/follower/target_joint_state
        v
  so101_follower_node  <---->  [SO-101 Follower Arm]
        |
        | /so101/follower/joint_state
        | /so101/follower/servo_feedback
        v
  rosbag2 / feedback_logger / visualization
```

## ROS2ノード

| ノード | 役割 |
|---|---|
| so101_feedback_probe_node | followerのサーボフィードバック取得のみを単体検証する |
| so101_leader_node | leader armの現在関節角をpublishする |
| so101_follower_node | followerへ指令し、現在状態とフィードバックをpublishする |
| so101_teleop_node | leader joint_stateをfollower targetへ変換する |
| so101_feedback_logger_node | topicをCSV/Parquetへ簡易保存する |

## 主なTopic

| Topic | 型 | 用途 |
|---|---|---|
| /so101/leader/joint_state | sensor_msgs/msg/JointState | leader armの現在関節角 |
| /so101/follower/joint_state | sensor_msgs/msg/JointState | follower armの現在関節角 |
| /so101/follower/target_joint_state | sensor_msgs/msg/JointState | followerへの目標関節値 |
| /so101/follower/servo_feedback | so101_ros2/msg/So101ServoFeedback | サーボ位置・速度・負荷・電流・温度・位置誤差 |
| /so101/task | std_msgs/msg/String | 収集中タスク名 |
| /so101/emergency_stop | std_msgs/msg/Bool | 非常停止 |

## 独自メッセージ

```text
std_msgs/Header header
string[] name
float32[] present_position
float32[] goal_position
float32[] position_error
float32[] present_velocity
float32[] present_load
float32[] present_current
float32[] present_voltage
float32[] present_temperature
bool[] torque_enabled
```

## 実装順序
1. feetech_adapter.pyでfollowerのサーボ値を読む。
2. feedback_probe_node.pyでservo_feedbackとjoint_stateをpublishする。
3. rqt_plotまたはCSVでload/current/errorを確認する。
4. leader_node.pyでleaderのjoint_stateをpublishする。
5. follower_node.pyでtarget_joint_stateを受けてfollowerへ指令する。
6. teleop_node.pyでleader→followerのteleopをROS2 topicで実現する。
7. rosbag2でjoint_state、target、servo_feedback、taskを保存する。
8. 後段でカメラtopicを追加し、SmolVLA dataset変換へ進む。

## 初期検証
- 無接触状態
- 軽い接触
- 押し付け
- 把持成功
- 把持失敗

各条件でload/current/position_errorが変化するかを確認する。

## 完了条件
- follower armからservo_feedbackを安定してpublishできる。
- 接触なし・接触あり・把持成功・把持失敗のログを比較できる。
- leader armによるteleopでfollower armを安全に動かせる。
- teleop中にfeedback、target、現在状態を同時にrosbag保存できる。
- 保存ログからSmolVLA用の拡張observation.stateを生成する見通しが立つ。
