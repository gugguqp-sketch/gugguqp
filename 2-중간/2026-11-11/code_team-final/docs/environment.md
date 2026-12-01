# 환경 진단 기록

이 문서는 프로젝트 구조 생성 전에 수행한 읽기 전용 진단 결과를 보존합니다. RAM·swap 사용량과 저장 공간은 당시의 반올림된 값이며, 현재 값으로 다시 측정한 결과가 아닙니다. 첫 운영체제·CPU 점검의 정확한 실행 시각은 별도로 기록하지 않았습니다. 나머지 진단은 대화 환경 날짜 2026-09-08 기준으로 진행했습니다.

## 사용자가 제공한 환경

- 노트북: Lenovo IdeaPad Slim 5 16AHP9
- Windows 11과 Ubuntu 22.04.5 LTS 듀얼 부팅
- 제품 사양상 메모리 약 16GB, Ubuntu 할당 공간 약 200GB
- NVIDIA 외장 GPU 없음
- 팀원 GPU 컴퓨터, 연구실 GPU 서버 또는 별도 서버 사용 불가

노트북 모델, Windows 구성 및 제품 사양은 사용자 제공 정보입니다. Windows·EFI·복구 파티션을 검사하거나 변경하지 않았습니다.

## 실제 출력으로 확인한 항목

GiB는 2의 거듭제곱을 기준으로 계산하는 용량 단위이며 제품 표기의 GB와 다릅니다. 아래 용량은 `free -h`와 `df -hT` 출력의 반올림된 값입니다.

| 항목 | 결과 | 확인 근거 |
|---|---|---|
| 운영체제 | Ubuntu 22.04.5 LTS | `/etc/os-release` |
| Ubuntu 코드명 | `jammy` | `/etc/os-release` |
| CPU | AMD Ryzen 7 8845HS w/ Radeon 780M Graphics | `lscpu` |
| CPU 구조 | `x86_64`, 8코어, 코어당 2스레드, 논리 CPU 16개 활성 | `lscpu` |
| RAM 전체 | 약 13GiB | `free -h`의 `total` |
| RAM 사용 중 | 2.3GiB | `free -h`의 `used` |
| RAM 빈 공간 | 8.9GiB | `free -h`의 `free` |
| RAM 사용 가능 추정치 | 약 10GiB | `free -h`의 `available` |
| swap | 전체 2.0GiB, 사용 0B, 남음 2.0GiB | `free -h` |
| Ubuntu 파일시스템 | `/dev/nvme0n1p5`, `ext4` | `df -hT` |
| Ubuntu 저장 공간 | 전체 196GiB, 사용 13GiB, 사용 가능 174GiB, 사용률 7% | `df -hT` |
| 홈 폴더 저장 공간 | Ubuntu와 같은 파일시스템 | `/`와 `/home/jm8973` 조회 결과 |
| GPU 장치 위치·식별 번호 | `04:00.0`, AMD `[1002:1900]`, revision `cc` | `lspci -nnk` |
| 사용 중인 GPU 커널 드라이버 | `amdgpu` | `Kernel driver in use` |
| 커널 | `6.8.0-138-generic` | `uname -r` |
| 화면 세션 | Wayland | `XDG_SESSION_TYPE=wayland` |
| 화면 연결 값 | `DISPLAY=:0`, `WAYLAND_DISPLAY=wayland-0` | 지정한 환경 변수만 조회 |

RAM 전체 13GiB와 제품 사양 약 16GB의 차이는 단위 차이만으로 설명하거나 내장 그래픽 예약량이라고 확정하지 않았습니다. 원인과 GPU용 메모리 할당량은 미확인입니다.

Ubuntu와 홈 폴더는 동일한 공간이므로 남은 용량을 더하지 않습니다. CPU의 논리 처리 단위 16개를 물리 코어 16개로 해석하지 않습니다.

## GPU 모델 확인 근거와 미확인 항목

GPU 제품명은 **AMD Radeon 780M**으로 기록합니다. 근거는 실제 `lscpu` 모델 문자열과 [AMD Ryzen 7 8845HS 공식 사양](https://www.amd.com/en/support/downloads/drivers.html/processors/ryzen/ryzen-8000-series/amd-ryzen-7-8845hs.html)의 Graphics Model 항목입니다. `lspci` 자체는 제품명 대신 `AMD/ATI Device [1002:1900]`을 표시했습니다.

| 항목 | 상태 | 제한 |
|---|---|---|
| OpenGL 렌더러·버전 | 확인 도구 미설치 | `glxinfo`가 명령 검색 경로에서 발견되지 않음 |
| Vulkan 지원·장치 이름 | 확인 도구 미설치 | `vulkaninfo`가 명령 검색 경로에서 발견되지 않음 |
| 실제 GPU 가속 및 CARLA 실행 성능 | 미확인 | 프로그램 실행 시험을 하지 않음 |
| 전체 소프트웨어 버전 호환 조합 | 미확정 | 설치 전 공식 자료 조사 필요 |

OpenGL과 Vulkan은 프로그램이 GPU에 그래픽 작업을 요청하는 인터페이스입니다. 도구가 없다는 사실은 해당 기능이 지원되지 않는다는 뜻이 아닙니다. `amdgpu` 연결 확인만으로 Vulkan이 정상 작동한다고 판단할 수도 없습니다.

## 실행한 진단 명령

아래는 실행 이력이며, 설치 절차가 아닙니다. 각 명령을 개별 실행했습니다.

```bash
cat /etc/os-release
lscpu
free -h
df -hT / /home/jm8973
command -v lspci glxinfo vulkaninfo
lspci -nnk
uname -r
printf 'XDG_SESSION_TYPE=%s\nDISPLAY=%s\nWAYLAND_DISPLAY=%s\n' "$XDG_SESSION_TYPE" "$DISPLAY" "$WAYLAND_DISPLAY"
```

`command -v`의 출력에는 `/usr/bin/lspci`만 있었습니다. `lspci -nnk`는 내부 장치 `0000:00:08.3`의 `label`을 읽을 권한이 없다는 메시지를 냈지만 GPU와 사용 중인 드라이버 정보는 출력했습니다. 권한을 높이거나 설정을 바꾸지 않았습니다.

## 공식 자료와 실행 가능성 판단

- [CARLA 0.9.15 설치 안내](https://carla.readthedocs.io/en/0.9.15/start_quickstart/): GPU 메모리 최소 6GB·권장 8GB와 디스크 약 20GB를 안내합니다. 이는 프로젝트 전체 용량이나 이 노트북의 실행 보장이 아닙니다.
- [CARLA 0.9.15 그래픽 설정](https://carla.readthedocs.io/en/0.9.15/adv_rendering_options/): Linux에서 Vulkan을 사용하는 구성입니다. Low는 그림자·후처리 등을 줄입니다. `RenderOffScreen`은 창 없이 영상 계산을 계속하며, `no-rendering`은 영상 계산을 끄므로 카메라 등 GPU 기반 센서가 빈 데이터를 반환합니다.
- [Autoware 설치 안내](https://docs.autoware.org/main/installation/): 조회 당시 일반적인 하드웨어 기준은 8코어 CPU·16GB RAM입니다. CARLA까지 포함한 합산 요구량이 아닙니다. `main` 문서는 향후 선택할 고정 버전의 호환 증거로 취급하지 않습니다.
- [CUDA 없이 Autoware 실행하기](https://docs.autoware.org/main/tutorials/others/running-autoware-without-cuda/): 일부 인지 기능의 대안을 설명합니다. CUDA는 NVIDIA GPU용 계산 기술이며 Radeon에서 CUDA 의존 구성을 그대로 실행할 수는 없습니다. 대안의 적용 여부는 선택할 Autoware 버전에서 재확인해야 합니다.

| 검토 대상 | 현재 판단 |
|---|---|
| CARLA 0.9.15 화면 모드 Low | 최소 구성 시험 후보. Vulkan 작동·실행 성공·속도는 미확인 |
| CARLA RenderOffScreen | 창 표시 문제의 대안 후보. GPU 성능·메모리·Vulkan 문제 해결을 보장하지 않음 |
| CARLA와 Autoware 전체 기능 동시 실행 | RAM과 GPU 호환성·처리 여력 때문에 안정 실행을 전제하기 어려움 |
| 남은 174GiB로 프로젝트 진행 | 작은 구성부터 시작할 여지는 있음. 전체 설치·기록 용량은 미확정 |

권장 방향은 CARLA 실행 패키지 한 버전, 작은 맵, 차량 한 대, 낮은 해상도, 최소 센서로 단독 시험한 뒤 실제 RAM 사용량과 안정성에 따라 Autoware를 추가하는 것입니다. 아직 버전·설치 방식·최소 성공 기준을 확정하거나 프로그램을 설치하지 않았습니다.
