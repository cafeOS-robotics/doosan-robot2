# wrist_camera_description

RH-P12-RN 그리퍼에 3D 프린트 브래킷으로 단 RealSense D455f의 URDF 자료다. ROS 2 `ament_cmake` 패키지 형태이며 단위는 m, rad, kg이다. 메시는 mm이고 URDF에서 `scale="0.001"`로 줄인다.

## 할 일

1. 기존 로봇 URDF/xacro에서 그리퍼 베이스 링크 이름을 찾는다. ROBOTIS 공식 URDF에서는 `rh_p12_rn_base`다.
2. 이 패키지를 워크스페이스 `src/`에 넣고, 최상위 xacro에 아래를 추가한다.

```xml
<xacro:include filename="$(find wrist_camera_description)/urdf/wrist_camera_d455f.xacro"/>
<xacro:wrist_camera_d455f parent="rh_p12_rn_base" camera_name="camera"/>
```

3. "검증"의 값과 비교한다.

| 매개변수 | 기본값 | 뜻 |
|---|---|---|
| `parent` | (필수) | 그리퍼 베이스 링크 |
| `camera_name` | `camera` | `realsense2_camera` 노드의 `camera_name`과 같아야 한다 |
| `mount_yaw` | `pi/2` | 카메라가 `parent`의 +X 쪽이면 `pi/2`, -X 쪽이면 `-pi/2` |
| `use_nominal_extrinsics` | `false` | 실제 카메라 없이 시뮬레이션할 때만 `true` |

## 프레임

```
<parent>
└─ camera_bracket_link            브래킷
   └─ camera_bottom_screw_frame   1/4-20 삼각대 나사
      └─ camera_link              왼쪽 이미저의 뎁스 원점 (X 앞, Y 왼쪽, Z 위)
         └─ camera_*_frame, camera_*_optical_frame   (use_nominal_extrinsics일 때만)
```

- `camera_bracket_link`: 원점은 그리퍼 바닥면 중심이다. X는 핑거가 움직이는 방향, Z는 핑거 끝 방향, -Y는 카메라 쪽이다.
- `camera_bottom_screw_frame`과 `camera_link`는 `realsense2_description`의 `sensor_d455` 매크로와 같은 정의다.
- 광축은 그리퍼 Z축에서 그리퍼 쪽으로 25° 기울어 있다. RGB 렌즈는 핑거 이동 방향의 중앙에 있다.

## 주의

- `realsense2_description`의 `sensor_d455` 매크로를 함께 넣지 않는다. 같은 이름의 프레임이 겹친다.
- 실물 카메라에서는 `use_nominal_extrinsics`를 `false`로 둔다. 드라이버가 `camera_link` 아래 TF를 발행한다.
- 이 패키지는 모양과 좌표만 담는다. Gazebo 카메라 센서 플러그인은 없다.
- MoveIt을 쓰면 SRDF에서 서로 붙어 있는 링크의 충돌 검사를 끈다.

```xml
<disable_collisions link1="rh_p12_rn_base" link2="camera_bracket_link" reason="Adjacent"/>
<disable_collisions link1="camera_bracket_link" link2="camera_link" reason="Adjacent"/>
```

- 핑거 링크와의 충돌 검사는 끄지 않는다.
- USB 케이블은 충돌 형상에 없다. 커넥터는 `camera_link`의 -Z 방향으로 나온다.

## 검증

`use_nominal_extrinsics:=true`, `mount_yaw = pi/2`일 때 그리퍼 베이스에서 본 `camera_color_optical_frame`:

| | X | Y | Z |
|---|---|---|---|
| 위치 (m) | 0.05698 | 0.00000 | 0.03435 |

회전 행렬 (행 우선):

```
 0        0.90631  -0.42262
-1        0         0
 0        0.42262   0.90631
```

```bash
ros2 run tf2_ros tf2_echo rh_p12_rn_base camera_color_optical_frame
```

그리퍼 패드 중심은 이 광학 프레임에서 다음 위치에 보인다. 패드 중심은 핑거 끝에서 10 mm 안쪽으로 잡았다.

| 핑거 | X | Y | Z |
|---|---|---|---|
| 완전히 벌림 | 0 | -0.0212 | 0.0895 |
| 완전히 닫음 | 0 | -0.0091 | 0.1152 |

## 값의 근거

| 값 | 근거 | 확실한 정도 |
|---|---|---|
| 브래킷 형상 | CAD 원본 | 정확 |
| 카메라 외형 | 공식 메시, 데이터시트 337029-017 도면 | 표면 차이 중앙값 약 0.02 mm. 내부, USB 구멍 깊이, 필터 접착층은 추정 |
| 카메라 질량 0.116 kg | 데이터시트 (±10%) | 공칭값 |
| 브래킷 질량 0.081 kg | PETG 73 g 추정 + 볼트 8 g | **출력물을 달아 보고 고칠 것** |
| 관성 | 균일 밀도로 계산 | 근사 |
| 카메라 장착 자세 | 설계값 | **실제 비전 작업에는 핸드아이 캘리브레이션 결과로 `camera_joint`의 origin을 바꿀 것** |
| `mount_yaw` | 가정 | **실물에서 카메라가 어느 쪽에 있는지 확인할 것** |

## 파일

- `urdf/wrist_camera_d455f.xacro`: 매크로
- `urdf/view_wrist_camera.urdf.xacro`: 단독 확인용
- `meshes/visual`: 표시용. 브래킷과 볼트는 `camera_bracket_link`, 카메라는 `camera_link` 기준
- `meshes/collision`: 충돌용 볼록 형상
- `cad`: 브래킷과 전체 조립체의 STEP

통합 모델에서는 `e0509_gripper_description/urdf/e0509_rh_p12_rn_a.urdf.xacro`가 이 매크로를 포함한다 (`wrist_camera`, `camera_name`, `camera_mount_yaw`, `camera_use_nominal_extrinsics` 인자).
