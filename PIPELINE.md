# 5-Step Pipeline: 3DGS Object → Isaac Sim Teleop

3D Gaussian Splatting 으로 만든 객체를 Isaac Sim 안에서 Franka 로 잡을 수 있는
물리 객체로 변환하는 전체 파이프라인. 각 단계는 다음 단계의 산출물을 입력으로 삼는다.

리팩토링 후 규칙:
- 모든 스텝이 `--object_name <name>` 한 가지를 공통 진입점으로 받는다.
- 입력 데이터 디렉토리: `<repo>/issac_sim_urdf/<object_name>/`
- 출력 디렉토리: `<repo>/<object_name>/` (옛 `_vhacd` 접미사 제거)
- 옛 STL 단일-mesh collision path (`collision_v2`) 와 monkeypatch wrapper 는 모두 제거됨.
  활성 collision prim 은 항상 `/<link>/vhacd_collision/part_XXX`.

```bash
conda activate /mnt/users/inrol/conda_envs/isaac-sim51   # Step 2~5
# Step 1 만 별도 환경:
# conda activate /mnt/users/inrol/.conda/envs/3dgrut
```

작업 디렉토리: `/mnt/users/inrol/kt_ws/issacsim_forclaude`

---

## Step 1 — Gaussian USDZ + VHACD Collision Parts 생성
**스크립트**: `pipeline_step1_prepare_physics_ready_vhacd.py`
**환경**: `3dgrut` conda env (3dgrut.export.scripts.ply_to_usd 호출 때문)

### 무슨 일을 하나
1. **URDF 파싱** — `<data_dir>/urdf/object.urdf` 의 link/joint 메타 추출 (mesh 파일 경로 포함)
2. **링크별 Gaussian PLY → USDZ 변환** — 3dgrut subprocess
3. **링크별 collision STL → VHACD 분해** — `trimesh.decomposition.convex_decomposition`
4. **URDF + meshes 복사** — `<data_dir>/urdf/` 를 `<output_dir>/urdf/` 로 그대로 복사
5. **`pipeline_info.json` 저장**

### 입력
- `--object_name` (str, **필수**) — 입력/출력 디렉토리 도출 키
- `--data_dir` (Path, 옵션) — 기본 `<repo>/issac_sim_urdf/<object_name>`
- `--output_dir` (Path, 옵션) — 기본 `<repo>/<object_name>`
- `--threedgrut_dir` (Path, 기본: `3dgrut`)
- `--max_hulls` (int, 기본: `16`)
- `--resolution` (int, 기본: `100000`)

### 산출물 (`<output_dir>/`)
- `gaussians/<link>.usdz`, `gaussians/<link>_final.usdz`
- `gaussians/<link>_collision.ply`
- `gaussians/<link>_collision_watertight.ply`
- `gaussians/<link>_collision_watertight_parts/part_***.ply`
- `urdf/object.urdf`, `urdf/meshes/*`
- `pipeline_info.json` (`collision_mode: "vhacd_compound_convex"`)

---

## Step 2 — Isaac Sim USD 변환 (URDF sanitize + VHACD collision 부착)
**스크립트**: `pipeline_step2_isaacsim_physics_ready.py`

(VHACD wrapper 는 제거되었고, 이 파일이 정식 단일 진입점이다.)

### 무슨 일을 하나
1. **VHACD 산출물 검증** — `pipeline_info.json` 의 `collision_mode == "vhacd_compound_convex"` 확인 + link 별 part PLY 존재 확인
2. **장면 셋업** — `/World/PhysicsScene` (gravity Z=-9.81), `/World/GroundPlane`, DomeLight + DistantLight
3. **URDF sanitize** — 깨진 값을 자동 보정해서 `urdf/object_fixed.urdf` 생성:
   - floating joint → fixed joint
   - axis 없는 revolute → fixed (또는 기본 axis `0 0 1`)
   - base 링크 mass=0 → 0.001, inertia ≤0 → 1e-6
   - 모든 링크의 음수 inertia → `abs()`
   - base 와 끊어진 root link → base 에 fixed joint 로 자동 연결
   - (옵션) `--mass_scale` 적용
4. **URDF importer** 로 articulation 생성
5. **`/colliders/` 자동 생성 collision 비활성화** (VHACD compound 와 이중 충돌 방지)
6. **링크별 Gaussian USDZ + VHACD parts 부착** — Step1 의 `part_*.ply` 들을 `<link>/vhacd_collision/part_XXX` 로 등록 (convexHull approximation)
7. **Joint debug marker** 추가 (`--show_collision` 이면 시각화)
8. **USD export**

### 입력
- `--object_name` (str) — `--output_dir` 미지정 시 `<repo>/<object_name>` 으로 도출
- `--output_dir` (Path) — Step1 산출 디렉토리
  (둘 중 하나는 반드시 지정)
- `--headless` (flag)
- `--show_collision` (flag) — VHACD collision mesh 를 visible 로 author
- `--free_base` (flag) — base 를 fixed 가 아닌 자유 강체로 (출력 파일명 `articulated_gaussian_pickable.usd`)
- `--exit_after_export` (flag)
- `--mass_scale` (float, 기본: `1.0`)

### 산출물 (`<output_dir>/`)
- `articulated_gaussian_pickable.usd` (── `--free_base`)
- `articulated_gaussian_physics_ready.usd` (── `--free_base` 안 켰을 때, base fixed)
- `urdf/object_fixed.urdf` (sanitize 가 실제로 뭔가 고쳤을 때만)

---

## Step 3 — Density Auto-compute Patch
**스크립트**: `patch_scene_density_autocompute.py`

### 무슨 일을 하나
1. **객체 자동 탐색** — stage 내 `PhysicsArticulationRootAPI` prim 의 부모를 객체 root 로 인식
2. **각 객체의 rigid body 수집** — collision Mesh 자식이 있는 RigidBody 만 패치 대상
3. **link 별 부피 계산** — divergence theorem
4. **density 결정** — `--density` 직접 지정 또는 `--target-mass / total_volume`
5. **각 link 패치** — 기존 mass/inertia/CoM/principalAxes 제거 + density 만 author + linear/angular damping
6. **Articulation solver 보강** — `solverVelocityIterationCount` 를 `--velocity-iter` 이상으로
7. **USD export** — 입력 덮어쓰기 모드면 `.bak` 자동 생성

### 입력
- `--object_name` (str, 옵션) — 지정 시 `--stage` 와 `--output` 자동 도출
  - `--stage` 기본 = `<repo>/<object_name>/articulated_gaussian_pickable.usd`
  - `--output` 기본 = `<stage_dir>/<stem>_patched.usd`
- `--stage` (Path) — 직접 지정 가능 (object_name 없을 때 필수)
- `--output` (Path) — 직접 지정 가능
- `--object-root` (str, 기본: 자동)
- `--density` (float, 기본: `700`) — kg/m³
- `--target-mass` (float, 옵션) — ⚠️ Step4 wrapper scale ≠ 1.0 이면 정확도 떨어짐
- `--linear-damping` (float, 기본: `0.05`)
- `--angular-damping` (float, 기본: `0.05`)
- `--velocity-iter` (int, 기본: `4`)
- `--dry-run`, `--no-backup`, `--no-damping` (flags)

### 객체별 권장 density 시작값 (spawn scale 0.1 기준)
| 객체 | density | mesh-local 부피 | 실제 PhysX mass (× scale³) |
|---|---|---|---|
| wifi    | 700 | – | – |
| bottle  | 200 | 0.571 m³ | ≈ 0.114 kg |
| spray   | 400 | 0.098 m³ | ≈ 0.039 kg |
| toolbox | 300 | 0.452 m³ | ≈ 0.135 kg |

너무 가벼우면 density 를 ×5~×10 올려 재패치.

---

## Step 4 — Spawn (Wrapper + 위치/스케일 적용)
**스크립트**: `spawn_articulated_gaussian_object.py`

### 무슨 일을 하나
1. **World + ground plane** 셋업
2. **Wrapper Xform 생성** — `/World/<object_name>_Spawn` 정의 후 그 아래 Step3 patched USD 를 reference
3. **Wrapper scale 결정** — `--object_size_cm` 가 주어지면 spawned subtree bbox 에서 가장 긴 축을 찾아 그 길이를 cm 목표값에 맞추는 uniform scale 자동 계산. 안 주어지면 `--object_scale` 사용.
4. **Wrapper transform 적용** — translate/rotate(yaw)/scale
5. **그리퍼 friction material 부착**
6. **워밍업 step** (60 프레임, exit_after_setup 시 5 프레임)
7. **USD export** — `<output_dir>/<object_name>_spawn_scene.usd`

### 입력
- `--object_name` (str, **필수**)
- `--output_dir` (Path, 옵션) — 기본 `<repo>/<object_name>`
- `--source_stage` (Path, 옵션) — 미지정 시 자동 선택 우선순위: `_patched.usd` > `_pickable.usd` > `_physics_ready.usd`
- `--source_object_path` (str, 기본: `/object`)
- `--wrapper_path` (str, 기본: `/World/<object_name>_Spawn`)
- `--object_x / --object_y / --object_z` (float, 기본: `0.62 / 0.10 / 0.30`)
- `--object_yaw_deg` (float, 기본: `0.0`)
- `--object_scale` (float) **또는** `--object_size_cm` (float) — **상호 배타**, 둘 다 안 주면 scale=1.0
  - `--object_size_cm 15` 처럼 주면, "가장 긴 축이 15cm 가 되도록" uniform scale 자동 역산. 콘솔에 어느 축이 가장 길었는지 출력됨.
- `--save_scene` (Path, 기본: `<output_dir>/<object_name>_spawn_scene.usd`)
- `--headless`, `--exit_after_setup` (flags)

### 산출물
- `<output_dir>/<object_name>_spawn_scene.usd`

---

## Step 5 — Franka Teleop UI (단일 파일)
**스크립트**: `franka_teleop_ui.py`

(옛 `franka_teleop_ui_only.py` / `franka_teleop_ui_6dof.py` 두 변종은 통합되어 삭제됨.
손목 override 는 UI 토글로 항상 켜고 끌 수 있고, 토글 OFF 가 기본 → 옛 `_only` 와 동일한
3-DOF 위치 teleop 거동.)

### 무슨 일을 하나
1. **Stage open** (`--stage` 또는 `--object_name` 으로 도출)
2. **World 생성 + ground plane 보장**
3. **Franka 로봇 prim 생성** (`FrankaExperimental`)
4. **Gripper prismatic joint drive 설정** (stiffness 2400, damping 180, max_force 1800)
5. **객체 자동 탐색** — `PhysicsArticulationRootAPI` 의 부모 prim 을 wrapper 로 인식
6. **Friction material 바인딩** — 그리퍼 + 객체 link 별
7. **Object home 스냅샷**
8. **TeleopUI 빌드** (omni.ui)
9. **메인 루프**:
   - 매 프레임 `world.step()` + UI 입력 소비
   - Follow Target ON: differential IK 로 위치 추종 (downward orientation 고정)
   - Override Wrist ON: IK 결과의 joint 5/6/7 을 슬라이더 값으로 덮어쓰기
   - Pick/Place 버튼: scripted sequence
   - Object Home 버튼: wrapper transform 복원 + 속도 0 + gripper drive 재설정

### 입력
- `--object_name` (str, 옵션) — `--stage` 미지정 시 `<repo>/<object_name>/<object_name>_spawn_scene.usd` 로 도출
- `--stage` (Path, 옵션) — Step4 산출 scene USD
- `--headless` (flag)
- `--exit_after_setup` (flag)

### 산출물
- (없음 — 실시간 시뮬레이션만)

---

## 실행 예시 (wifi 풀 파이프라인 — object_name 기반)

```bash
# Step 1 (3dgrut env)
conda activate /mnt/users/inrol/.conda/envs/3dgrut
cd /mnt/users/inrol/kt_ws/issacsim_forclaude
python pipeline_step1_prepare_physics_ready_vhacd.py --object_name wifi

# Step 2~5 (isaac-sim env)
conda activate /mnt/users/inrol/conda_envs/isaac-sim51

python pipeline_step2_isaacsim_physics_ready.py \
    --object_name wifi --show_collision --free_base --headless --exit_after_export

python patch_scene_density_autocompute.py --object_name wifi --density 700

python spawn_articulated_gaussian_object.py \
    --object_name wifi \
    --object_x 0.72 --object_y 0.20 --object_z 0.30 --object_size_cm 15 \
    --headless --exit_after_setup

python franka_teleop_ui.py --object_name wifi
```

---

## 데이터 흐름 요약

```
issac_sim_urdf/<obj>/                 (3DGS raw: urdf + gaussian PLY)
        │
        ▼ Step 1 (3dgrut env)
<obj>/
  urdf/object.urdf
  gaussians/<link>.usdz
  gaussians/<link>_collision_watertight_parts/part_*.ply
  pipeline_info.json
        │
        ▼ Step 2
<obj>/
  articulated_gaussian_pickable.usd
  urdf/object_fixed.urdf  (sanitize 한 경우)
        │
        ▼ Step 3
<obj>/articulated_gaussian_pickable_patched.usd
<obj>/articulated_gaussian_pickable.usd.bak  (in-place 덮어쓸 때)
        │
        ▼ Step 4 (--object_size_cm 15)
<obj>/<obj>_spawn_scene.usd
        │
        ▼ Step 5
[ Isaac Sim 시뮬레이션 — 산출물 없음 ]
```
