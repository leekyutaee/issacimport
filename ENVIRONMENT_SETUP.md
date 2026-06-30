<!-- ABOUTME: 두 conda 환경(3dgrut, isaac-sim51) 재현 가이드. pip 핀 목록 기반. -->
<!-- ABOUTME: 다른 머신에서 파이프라인을 돌리기 위한 환경 구성 순서를 설명한다. -->

# 환경 재현 가이드 (3dgrut / isaac-sim51)

이 파이프라인은 **두 개의 분리된 conda 환경**을 쓴다.

| 환경 | 스텝 | Python | 핵심 |
|------|------|--------|------|
| `3dgrut` | Step 1 | 3.11 | torch 2.11.0+cu128, 3dgrut(CUDA 빌드) |
| `isaac-sim51` | Step 2~5 | 3.11 | Isaac Sim 5.1.0, torch 2.7.0+cu128, IsaacLab |

> 원본 머신 기준: Ubuntu / RTX 5090 / 드라이버 580 / 시스템 CUDA 13.0.
> GPU·드라이버가 다르면 CUDA 휠(`+cu128`) 호환 여부를 먼저 확인할 것.

---

## 1. 3dgrut (Step 1)

```bash
conda create -n 3dgrut python=3.11 -y
conda activate 3dgrut
pip install -r requirements-3dgrut.txt
```

주의:
- `requirements-3dgrut.txt` 안의 `git+` 패키지 3개(`fused_ssim`, `ppisp`, `threedgrut`)는
  설치 시 **CUDA 익스텐션을 컴파일**한다. `nvcc`(CUDA toolkit)와 빌드 도구가 필요하다.
- `threedgrut` 는 editable(`-e`) 설치라 pip 가 해당 commit 을 clone 한 뒤 빌드한다.

## 2. isaac-sim51 (Step 2~5)

```bash
conda create -n isaac-sim51 python=3.11 -y
conda activate isaac-sim51
pip install -r requirements-isaac-sim51.txt
```

주의:
- `isaacsim==5.1.0.0` 계열 패키지는 **NVIDIA pypi 인덱스**(`https://pypi.nvidia.com`)에서 받는다.
  requirements 파일 상단에 `--extra-index-url` 로 명시돼 있다.
- IsaacLab 6개 서브패키지(`isaaclab`, `isaaclab_assets`, ...)는 editable `git+` 설치라
  IsaacLab 레포를 clone 한 뒤 설치한다. 시간이 오래 걸릴 수 있다.

---

## 동봉 파일

- `requirements-3dgrut.txt` / `requirements-isaac-sim51.txt` — pip 전체 핀 목록 (권장)
- `environment-3dgrut.yml` / `environment-isaac-sim51.yml` — conda `--from-history` 내보내기
  (conda 로 직접 설치한 패키지만 담겨 있어 그 자체로는 불완전. 참고용)

## 알려진 한계

- pip 핀은 **같은 OS·같은 CUDA 계열**을 가정한다. 환경이 많이 다르면 Docker 사용을 권장.
- Isaac Sim 본체와 IsaacLab clone 은 용량이 크다(수십 GB). 디스크 여유 확보 필요.
