# OMX 양팔 수건 4등분 접기 (OpenMANIPULATOR-X + LeRobot ACT)

ROBOTIS **OpenMANIPULATOR-X(OMX)** 리더·팔로워 2세트로 사람이 원격조작해 시범을 녹화하고,
Hugging Face **LeRobot ACT** 정책을 학습시켜 **두 팔이 수건을 반 → 4등분으로 접게** 만든 프로젝트입니다. (05팀, 2026-12)

| 항목 | 내용 |
|---|---|
| 로봇 | OMX 리더 2 + 팔로워 2 (OpenRB-150 보드, DYNAMIXEL ID 리더 1~6 / 팔로워 11~16) |
| 카메라 | 세트마다 위쪽 USB 캠 1 + 손목 캠 1 → 총 4대 (640×480, 30fps) |
| 소프트웨어 | ROBOTIS `open-manipulator` Docker (ROS 2 Jazzy + Zenoh), ROBOTIS Cyclo Intelligence(녹화·변환), LeRobot 0.7.0 |
| 정책 | ACT, 입력 = 관절 12(L 6 + R 6) + 카메라 4대, 출력 = 관절 12 × 100스텝 묶음 |
| 데이터 | 4등분 접기 73 에피소드 (양팔 동시 녹화 후 병합) |
| 학습 | batch 8, 120k 스텝, RTX 5070 Ti 12GB 노트북 약 15시간 |
| 결과 | 반 접기 약 14초, **4등분 접기 성공률 약 2/10** (`act_infer/run_policy.py`, 아래 명령) |

```
 [리더 L] [리더 R]  ← 사람이 조작
     │        │      ROS 2 (세트 L = 도메인 31, 세트 R = 도메인 30)
 [팔로워 L] [팔로워 R] + 카메라 4대
     │                     │
 Cyclo 녹화(rosbag) ×2 ─→ LeRobot v3.0 변환 ×2 ─→ tools/merge_bimanual.py ─→ 양팔 데이터셋
                                                                         │
                                                       lerobot-train --policy.type=act
                                                                         │
 [팔로워 L/R] ← bridge.py ×2 ← HTTP ← act_infer/run_policy.py (모델 추론) ┘
```

---

## 폴더 구조

```
.
├── docker-compose.yml        # 두 세트 원격조작 + 카메라 4대 + Cyclo 2개 + 녹화 + 대시보드를 한 번에 실행
├── .env.example              # PC마다 바꾸는 장치 경로·보정값 (복사해서 .env 로)
├── images/
│   ├── om/                   # ROBOTIS open-manipulator 이미지 위에 얹는 변경분
│   │   ├── files/open_manipulator_bringup/
│   │   │   ├── launch/omx_ai_slow.launch.py   # 팔로워가 리더 자세로 '천천히' 간 뒤 따라가는 원격조작 런치
│   │   │   └── scripts/omx_slow_start.py      # 슬로우 스타트 + 그리퍼 비례 매핑 + 그리퍼 과부하(stall) 방지
│   │   ├── files/fold_dashboard_v2/           # ★ 통합 대시보드 (아래 설명)
│   │   ├── entry/                             # 컨테이너 실행 스크립트, USB 끊김 자동 복구(link_watchdog.py)
│   │   └── patch_follower.py
│   └── cyclo/                # ROBOTIS Cyclo Intelligence 이미지 위에 얹는 변경분
│       ├── files/omx_auto_record.py           # L+R 동시 녹화(버튼/스페이스바), 에피소드 버리기
│       ├── files/analyze_episode.py 등         # 에피소드 품질 점검
│       ├── patch_camera2.py                   # 손목 카메라(camera2)도 녹화하도록 설정 수정
│       └── zenoh_ros2_sdk/                    # ROBOTIS 이미지에 비어 있는 서브모듈 (Apache-2.0, 원본 그대로)
├── act_infer/                # 양팔 ACT 추론 (Cyclo 추론 화면은 한 팔 전용이라 직접 작성)
│   ├── run_policy.py         # 모델 실행기: check / wiggle / home / dry / run
│   ├── bridge.py             # 세트별 관절·카메라 ↔ HTTP 다리 (R 8301, L 8302)
│   ├── follower_only.sh      # 리더 없이 팔로워만 켜기
│   ├── docker-compose.infer.yml
│   ├── demo.sh               # 시연용: 홈 → Enter → 실행 → 자동 정지 반복 (노트북 최종본)
│   └── eval_offline.py       # 데이터셋 위에서 오프라인 L1 오차 계산
├── tools/
│   ├── find_devices.sh       # 이 PC의 보드·카메라 경로 찾기 → .env 채우기
│   ├── merge_bimanual.py     # 세트 L, R 단일팔 데이터셋 → 양팔 데이터셋 1개로 병합
│   ├── dxl_scan.py, grab_frame.py, startend.py
│   └── diagnostics/          # 그리퍼·통신 문제 진단용 스크립트 (현장 디버깅에 썼던 것)
├── sim/omx_towel_sim/        # MuJoCo 수건 반 접기 시뮬레이션 (초기 검증용)
└── docs/                     # 시뮬레이션 가이드, 작업대 배치도, 변경 이력
```

---

## 1. 원격조작 + 녹화 (두 세트 한 번에)

준비: Ubuntu 24.04, Docker + Docker Compose v2.

```bash
git clone <이 저장소> omx-towel-fold && cd omx-towel-fold
docker compose build                 # ROBOTIS 공식 이미지(용량 큼)를 받아 변경분을 얹음
cp .env.example .env
./tools/find_devices.sh              # 출력된 보드 4개·카메라 4개 경로를 .env 에 입력
docker compose up -d                 # ⚠ 팔로워 2대가 움직임. 리더를 접은 자세로 두기
```

| | ROS 도메인 | Cyclo | 대시보드 |
|---|---|---|---|
| 세트 R (오른쪽) | 30 | http://localhost:7080 | http://localhost:8090 |
| 세트 L (왼쪽) | 31 | http://localhost:7180 | http://localhost:8092 |
| **통합 화면** | | | **http://localhost:8090/all** |

- 녹화: 통합 화면의 **L+R 녹화 버튼 / 스페이스바**로 시작·저장, **Q(L) / P(R)** 로 망친 에피소드 버리기.
  Task 번호·이름은 `.env` 의 `TASK_NUM`, `TASK_NAME`.
- 종료: 팔을 테이블에 내려놓고 `docker compose down` (팔로워 힘이 풀림).
- 다른 PC에서 IP로 보기: 방화벽에서 8090, 8092, 8190, 8191, 7080, 7180/tcp 허용.

## 2. 통합 대시보드 (`images/om/files/fold_dashboard_v2`)

ROS 2 노드 + 표준 라이브러리만 쓰는 웹 서버(`server.py`, `ops.py`)와 한국어 웹 UI(`static/`).
`docker compose up` 하면 `dashboard` 서비스로 같이 뜹니다.

- `/all`: 카메라 4대 + 양팔 관절 상태 + 녹화 버튼 + 에피소드 수 + 경고음을 한 화면에
- 준비 상태 점검(노드·토픽 중복, 카메라 위치 변화, 녹화 가능 여부), 에피소드 품질 점검(시작·끝 정지, 그리퍼 미사용, 프레임 끊김, 관절 튐)
- 10회 평가 기록 + 실패 태그 → 개선 조언, 실패 직전 15초 멀티캠 클립 자동 저장
- 수건 기준 위치 저장 / 겹쳐보기 / 일치 % 표시
- 로봇 없이 화면만: `python3 server.py --demo`

자세한 사용법: [`images/om/files/fold_dashboard_v2/README.md`](images/om/files/fold_dashboard_v2/README.md)

## 3. 데이터셋 만들기 + 학습

1. Cyclo 화면(세트 R, L 각각)에서 녹화본을 **LeRobot v3.0 으로 변환**
2. 두 데이터셋을 양팔 하나로 병합 (같은 버튼으로 동시에 녹화했으므로 에피소드 순서가 같음)
   ```bash
   # *_starts.txt = 에피소드별 rosbag 시작 시각(ns, metadata.yaml 의 starting_time), 한 줄에 하나
   # → 두 데이터셋을 같은 순간 기준으로 맞추고 겹치는 구간만 남겨 병합
   python3 tools/merge_bimanual.py <L_데이터셋> <R_데이터셋> <L_starts.txt> <R_starts.txt> <출력 폴더> [repo_id]
   ```
   상태·동작 12차원 = **앞 6개 L**(관절 1~5, 그리퍼) + **뒤 6개 R**, 카메라 `left_top / left_wrist / right_top / right_wrist`
3. 학습 (LeRobot 0.7.0)
   ```bash
   lerobot-train --policy.type=act \
     --dataset.repo_id=<팀>/omx_towel_quarter_fold_bimanual --dataset.root=<데이터셋 경로> \
     --batch_size=8 --steps=120000 --save_freq=10000 \
     --output_dir=outputs/act_quarter --policy.device=cuda --policy.push_to_hub=false
   ```
   12GB GPU에서 640×480 카메라 4대는 batch 16이 메모리 부족 → 8 사용.
   진행 확인은 로그 끝줄(tqdm)보다 `outputs/.../checkpoints/` 폴더를 보는 게 정확합니다.

## 4. 양팔 추론 (실제 로봇)

자세한 순서: [`act_infer/README_추론_실행순서.md`](act_infer/README_추론_실행순서.md)

```bash
# 1) 리더 없이 팔로워 + 카메라 + 브리지
docker compose -f docker-compose.yml -f act_infer/docker-compose.infer.yml up -d \
  zenoh robot_r robot_l cam_r_top cam_r_wrist cam_l_top cam_l_wrist bridge_r bridge_l

# 2) 호스트 파이썬 환경 (예: uv venv + lerobot==0.7.0), 모델은 act_infer/models/ 에
python act_infer/run_policy.py --mode check   --model act_infer/models/<모델>/pretrained_model
python act_infer/run_policy.py --mode home    --model act_infer/models/<모델>/pretrained_model

# 3) 가장 잘 된 설정 (4등분 접기 성공 영상 기준)
python act_infer/run_policy.py --mode run --model act_infer/models/<모델>/pretrained_model \
  --hz 30 --exec_steps 100 --vmax 1.0 --blend 0 --off_l 0,0,-0.025,0,0,0
```

- `--exec_steps 100`: 모델이 내놓은 100스텝 묶음을 끝까지 실행 (30이면 묶음 사이 망설임·흔들림이 커짐)
- `--off_l`: L 팔 관절 3에 -0.025 rad 보정 (L 그리퍼 고무가 테이블을 눌러 못 잡던 문제)
- 실행마다 `act_infer/runs/<시각>_run/` 에 영상·로그 자동 저장, 홈 자세로 돌아오면 자동 정지
- 수건 모서리를 녹화 때와 같은 위치(테이블 흰 테이프)에 두는 것이 성공률에 가장 큰 영향

## 5. 시뮬레이션 (`sim/omx_towel_sim`)

로봇이 없을 때 쓴 MuJoCo 수건(flex) 반 접기 환경. 스크립트 정책으로 성공 에피소드만 LeRobot v3.0 데이터셋으로 저장 →
ACT 학습·평가 흐름을 미리 검증. 잡기를 '달라붙기'로 단순화해서 실제 로봇으로 정책이 옮겨가지는 않습니다.
사용법: [`docs/OMX_수건접기_시뮬레이션_가이드.md`](docs/OMX_수건접기_시뮬레이션_가이드.md)

---

## 올리지 않은 것

`.env`(장치 시리얼·포트), 녹화 데이터(`data/`), 데이터셋, 학습된 모델·체크포인트, 실행 영상. 데이터셋과 모델은 Hugging Face Hub(비공개)로 공유합니다.

## 라이선스·출처

- `sim/omx_towel_sim/omx.xml`, `meshes/`: [ROBOTIS-GIT/open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator) (Apache-2.0, `LICENSE_ROBOTIS`)
- `images/cyclo/zenoh_ros2_sdk/`: ROBOTIS Cyclo Intelligence 서브모듈 (Apache-2.0, 원본 그대로)
- Docker 베이스 이미지: `robotis/open-manipulator:5.1.4`, `robotis/cyclo-intelligence:1.5.1`
- 정책·학습: [Hugging Face LeRobot](https://github.com/huggingface/lerobot)
