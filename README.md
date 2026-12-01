# Visual_Servoing_project
Robot Programming Final Term Project — 2-link 로봇 비주얼 서보잉 (ROS 2)

## 환경
- Ubuntu 22.04 / **ROS 2 Humble**  ← 팀원 모두 같은 버전 사용
- Python (`ament_python`)

## 패키지 구조
| 패키지 | 역할 | 담당 |
|---|---|---|
| `twolink_description` | 2-link 로봇 URDF / 모델 | TODO |
| `vs_perception` | 카메라 영상에서 특징점 검출 → `/vs/features` | TODO |
| `vs_controller` | IBVS 제어 (`q_dot = -λ J⁺ (s - s*)`) → `/vs/joint_velocity` | TODO |
| `vs_bringup` | launch 파일, 파라미터(`config/params.yaml`) | TODO |

## 노드 / 토픽 흐름
```
/camera/image_raw → [feature_detector] → /vs/features ─┐
                                                       ├→ [ibvs_controller] → /vs/joint_velocity
                                        /joint_states ─┘
```

## 설치 & 빌드
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sun04300/Visual_Servoing_project.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## 실행
```bash
ros2 launch vs_bringup visual_servoing.launch.py
```

## 협업 규칙
1. `main`에는 **빌드되는 코드만** 올립니다. 직접 push하지 않기.
2. 작업은 브랜치에서: `feature/<내용>` (예: `feature/perception-marker`)
3. 작업이 끝나면 Pull Request → 팀원 1명 확인 후 merge
4. 작업 시작 전에 항상 `git pull origin main`
5. `build/ install/ log/`는 올리지 않습니다 (`.gitignore`에 등록됨)
