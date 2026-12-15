# 실물 SO-101 ACT 명령 (Part B-2, 5조 g5)

모든 명령은 Jetson의 `lerobot` container 안(`docker exec -it lerobot bash`, 작업 폴더 `/root/so101_lab`)에서 실행했다. follower는 `/dev/ttyACM0`, leader는 `/dev/ttyACM1`이다. 화면은 노트북 Rerun 뷰어(192.168.50.59:9876)로 봤다.

## 1. 보정

```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=follower_g5
lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/ttyACM1 --teleop.id=leader_g5
```

## 2. 원격조작 확인

```bash
lerobot-teleoperate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=follower_g5 --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" --teleop.type=so101_leader --teleop.port=/dev/ttyACM1 --teleop.id=leader_g5 --fps=25 --display_data=true --display_ip=192.168.50.59 --display_port=9876 --display_compressed_images=true
```

## 3. 녹화 (25 에피소드, 학습 위치 P1~P5 순서로 5바퀴)

```bash
lerobot-record --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=follower_g5 --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" --teleop.type=so101_leader --teleop.port=/dev/ttyACM1 --teleop.id=leader_g5 --dataset.repo_id=local/so101_pick_g5_v2 --dataset.root=/root/so101_lab/data/so101_pick_g5_v2 --dataset.single_task="Pick up the cube and put it in the box" --dataset.num_episodes=25 --dataset.episode_time_s=20 --dataset.reset_time_s=15 --dataset.push_to_hub=false --dataset.no_stamp=true --dataset.fps=25 --display_data=true --display_ip=192.168.50.59 --display_port=9876 --display_compressed_images=true
```

설정: 손목 카메라 1대 640×480 25 fps, 에피소드 최대 20 s, 정리 15 s, task "Pick up the cube and put it in the box". 상자는 테이프로 고정, 큐브는 위치판 P1~P5. 새 위치 N1~N5는 녹화하지 않는다.

## 4. 학습 (Colab)

`SO101_ACT_Colab_재학습_v2_g5.ipynb`를 Colab에서 실행한다. 핵심 명령:

```bash
lerobot-train --dataset.repo_id=local/so101_pick_g5_v2 --dataset.root=/content/data/so101_pick_g5_v2 --policy.type=act --policy.device=cuda --policy.push_to_hub=false --batch_size=8 --steps=30000 --save_freq=1000 --output_dir=/content/outputs/train/act_g5_v2
```

ACT 설정은 LeRobot 기본값(chunk_size 100, n_action_steps 100, 학습률 1e-5). Colab L4 약 1시간, 마지막 손실 0.102.

## 5. 평가 (10회, P1 N1 P2 N2 … P5 N5 순서, 제한 30 s)

```bash
lerobot-rollout --strategy.type=episodic --policy.path=outputs/train/act_g5_v2/checkpoints/last/pretrained_model --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=follower_g5 --robot.cameras="{ wrist: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 25} }" --dataset.repo_id=local/rollout_act_g5_v2_final --dataset.push_to_hub=false --dataset.single_task="Pick up the cube and put it in the box" --dataset.num_episodes=10 --dataset.episode_time_s=30 --dataset.reset_time_s=20 --fps=25 --dataset.fps=25 --device=cuda --display_data=false
```

이 Jetson의 LeRobot은 평가 데이터셋 이름이 `rollout_`으로 시작해야 한다. 결과: 학습 위치 2/5, 새 위치 1/5, 전체 3/10.

## 6. 데이터셋·모델

| 자료 | 링크 |
|---|---|
| 데이터셋 `so101_pick_g5_v2.tar.gz` | https://drive.google.com/file/d/1ysZyiuDYcp3qBxgK946FQMr1WPYMayDL/view?usp=sharing |
| 모델 `act_g5_v2_model.tar.gz` (010000~025000, last) | https://drive.google.com/file/d/1C571RFz97FiAWfwmPo8JszBEmwQrwZJo/view?usp=sharing |
