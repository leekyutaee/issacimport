# 3DGS Object → Isaac Sim Teleop Pipeline

3D Gaussian Splatting 으로 재구성한 객체를 Isaac Sim 안에서
Franka Panda 로 집을 수 있는 물리 객체로 변환하는 5-단계 파이프라인.

각 스텝은 `--object_name <name>` 한 가지를 공통 진입점으로 받고,
이전 스텝의 산출물을 다음 스텝이 입력으로 그대로 받는다.

```
issac_sim_urdf/<obj>/  ─Step1─►  <obj>/gaussians + vhacd parts
                       ─Step2─►  <obj>/articulated_gaussian_pickable.usd
                       ─Step3─►  <obj>/..._patched.usd      (density 자동 계산)
                       ─Step4─►  <obj>/<obj>_spawn_scene.usd
                       ─Step5─►  Isaac Sim teleop (실시간)
```

상세 스펙(입력 인자, 산출물, 자동 sanitize 규칙 등)은 [`PIPELINE.md`](./PIPELINE.md) 참고.

## 구성 파일

| 파일 | 역할 |
|---|---|
| `pipeline_step1_prepare_physics_ready_vhacd.py` | Gaussian USDZ + VHACD collision parts 생성 (3dgrut env) |
| `pipeline_step2_isaacsim_physics_ready.py` | URDF sanitize + VHACD compound collision 부착 → USD |
| `patch_scene_density_autocompute.py` | mass/inertia 제거, density 기반 자동 계산 패치 |
| `spawn_articulated_gaussian_object.py` | 위치/yaw/스케일 적용된 spawn scene 저장 |
| `franka_teleop_ui.py` | Franka teleop UI (3-DOF 위치 + 옵션 손목 override) |
| `PIPELINE.md` | 단계별 상세 문서 |
| `gotchas.md` | 누적된 실수/주의사항 메모 |

## 환경

```bash
# Step 1 만 별도 환경
conda activate <3dgrut env>

# Step 2~5
conda activate <isaac-sim env>
```

## 빠른 실행 예시

```bash
# Step 1 (3dgrut env)
python pipeline_step1_prepare_physics_ready_vhacd.py --object_name wifi

# Step 2~5 (isaac-sim env)
python pipeline_step2_isaacsim_physics_ready.py \
    --object_name wifi --show_collision --free_base --headless --exit_after_export

python patch_scene_density_autocompute.py --object_name wifi --density 700

python spawn_articulated_gaussian_object.py \
    --object_name wifi \
    --object_x 0.72 --object_y 0.20 --object_z 0.30 --object_size_cm 15 \
    --headless --exit_after_setup

python franka_teleop_ui.py --object_name wifi
```

## 데이터 디렉토리 규칙

- 입력 (원본 3DGS + URDF): `issac_sim_urdf/<object_name>/`
- 출력 (모든 스텝 산출물): `<object_name>/`
- 이 두 경로는 모두 `.gitignore` 로 제외되어 있다 — 코드/문서만 버전 관리한다.

## 참고

객체별 권장 density 시작값(spawn scale 0.1 기준), URDF 자동 sanitize 규칙,
VHACD compound collision 부착 방식 등은 `PIPELINE.md` 의 각 스텝 절에 자세히 적혀 있다.
