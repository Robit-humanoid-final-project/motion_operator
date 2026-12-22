# motion_operator

Refactored scaffold package for the next motion operator implementation.

dynamixel_hardware_interface 실행 후 motion_operator 실행

dynamixel_hardware_interface 실행

motion_operator 실행

```
source /opt/ros/jazzy/setup.bash
source ~/colcon_ws/install/setup.bash
ros2 launch motion_operator motion_operator.launch.py

```

## 로컬 설정

처음 빌드할 때 `config/config.yaml`이 없으면 `config/config.yaml.default`를 복사합니다.
기존 설정은 유지되며 기본값이 바뀌어도 자동으로 덮어쓰지 않습니다.
컴퓨터별 설정은 `config/config.yaml`에서 수정한 뒤 워크스페이스에서
`colcon build --packages-select motion_operator`를 실행하세요.
공유할 기본값은 `config/config.yaml.default`에서 수정합니다.
`motion/` 아래의 YAML 파일은 계속 Git으로 관리합니다.

기존 저장소에서 이 변경을 처음 받기 전에 로컬 설정을 저장소 밖에 백업하세요.
기존 `config/config.yaml`은 Git 추적에서 제거되므로 pull 후 백업을 같은 경로에 복원하세요.
