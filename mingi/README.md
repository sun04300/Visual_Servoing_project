① 설치 (처음 한 번만, 코드 업데이트할 때도 이걸로)

cd ~/Downloads && rm -rf team2_ros2_pkgs && unzip -o team2_ros2_pkgs.zip
cd team2_ros2_pkgs && bash install.sh

install.sh는 패키지 복사, launch 에러 방지, USB 권한 영구 설정, 빌드를 한 번에 해요. 비밀번호를 물어보면 입력하세요.

② 로봇 없이 시뮬레이션 (새 터미널)

source ~/ros2_ws/install/setup.bash
ros2 launch twolink_vs vs_sim.launch.py

③ 실제 로봇 (새 터미널, 리모컨에서 비상정지 해제 → 리셋 → 시작을 먼저)

bash ~/Downloads/team2_ros2_pkgs/run_real.sh

RViz 설정 (②, ③ 공통)
Fixed Frame을 world로 바꾸고, Add로 RobotModel을 추가해 Description Topic을 /robot_description으로 설정하세요. 다시 Add로 MarkerArray를 추가해 Topic을 /vs/markers로 설정하면 돼요.

참고로 install.sh를 다시 돌리면 vs_params.yaml이 초기값으로 덮어써져요. cam_offset 같은 값을 바꿔 뒀다면 다시 넣어주세요.
