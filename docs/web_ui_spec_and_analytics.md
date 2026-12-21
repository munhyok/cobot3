# BerryBot 웹 관제 UI 정의서 및 분석툴 설계서

본 문서는 `frontend/` 및 `backend/`에 구현된 **BerryBot 3D 웹 관제 HMI(Human-Machine Interface)**의 화면·기능 정의서와, 웹 UI 내 **분석툴(통계·구역별 평가·세션 비교·수확 위치·실패 추적)**의 구조, 도출 인사이트 및 이를 뒷받침하는 시스템 설계를 정리한 문서입니다.

---

## 1. 시스템 개요 및 실행 구조

### 1.1 기술 스택 및 모듈 구성
- **프론트엔드 (`frontend/`)**: 별도 빌드 도구 없는 **Vanilla JS ES Modules** 기반 SPA([index.html](file:///home/ubuntu/cobot3/frontend/index.html), [app.js](file:///home/ubuntu/cobot3/frontend/app.js), [styles.css](file:///home/ubuntu/cobot3/frontend/styles.css))
  - **3D 렌더링**: 로컬 번들 `Three.js` (`frontend/vendor/three/three.module.js`) + 온실/로봇 에셋(`assets/farm_shapes.bin`)
  - **2D 차트·맵**: 네이티브 **SVG** 기반 인터랙티브 차트(`session_stats.js`) 및 구역별 평면도(`zone_map.js`)
- **백엔드 API (`backend/` + `frontend/hmi_server.py`)**:
  - 기본 FastAPI 서버([backend/app/main.py](file:///home/ubuntu/cobot3/backend/app/main.py))의 `/api/v1/hmi/*` (ROS 2 텔레메트리/제어/MJPEG) 및 `/api/v1/analytics/*` ([analytics.py](file:///home/ubuntu/cobot3/backend/app/route/analytics.py))
  - 웹 UI 전용 읽기 라우터([frontend/hmi_server.py](file:///home/ubuntu/cobot3/frontend/hmi_server.py)): 백엔드 코어 코드를 수정하지 않고 `/api/v1/ui/*` 엔드포인트를 동적으로 추가 주입하여 실행

### 1.2 상단 공통 HMI 바 및 세션 재생 제어
모든 페이지 상단(`top-bar`)에는 산업용 관제 콘솔 형태의 공통 제어/상태 영역이 배치됩니다.

| UI 요소 | ID / 모듈 | 기능 설명 |
| :--- | :--- | :--- |
| **세션 선택기** | `#session-button` ([session_menu.js](file:///home/ubuntu/cobot3/frontend/session_menu.js)) | 현재 실시간(`LIVE`) 또는 최근 세션 표시. 클릭 시 DB에 저장된 과거 세션 목록을 열어 재생 모드로 전환 |
| **페이지 탭** | `.page-tabs` ([app.js](file:///home/ubuntu/cobot3/frontend/app.js)) | `종합 현황`, `딸기 정보`, `카메라`, `통계`, `세션` 5개 화면 전환 |
| **하드웨어 LED** | `#led-ready`, `#led-outrigger` | 로봇 정상/에러/E-STOP 상태(`READY` / `ERR` / `E-STOP`) 및 아웃리거 전개(`OUTRIGGER LOCK`) 표시 |
| **긴급 정지 / 재개** | `#btn-estop`, `#btn-resume` | `E-STOP` 긴급 정지 명령 전송 및 `RESUME`(`/nav/resume_patrol`) 작업 재개 |
| **세션 재생 바** | `#replay-bar` ([replay.js](file:///home/ubuntu/cobot3/frontend/replay.js)) | 과거 세션 선택 시 노출. `1× / 10× / 30× / 60×` 배속 재생, 타임라인 슬라이더 및 수확 결과 마커(초록=성공, 빨강=실패) 표시, `현재 세션으로` 복귀 |

---

## 2. 웹 UI 페이지별 상세 기능 정의

### 2.1 종합 현황 (`#page-overview`)
실시간 수확 현황과 3D 온실 디지털 트윈을 한눈에 모니터링하는 메인 관제 화면입니다.

1. **세션 수확 결과 패널 (`#harvest-result`)** — [donut.js](file:///home/ubuntu/cobot3/frontend/donut.js), [harvest_results.js](file:///home/ubuntu/cobot3/frontend/harvest_results.js)
   - `/api/v1/ui/harvest-counts`를 5초 주기로 폴링하여 현재 세션의 수확 시도 중 완료된 결과를 도넛 차트와 표로 표시합니다.
   - **표시 항목**: 성공 딸기의 숙도 등급별 개수·비율(`숙도 70`, `숙도 80`, `숙도 90`), `실패` 건수, 현재 `수확 중(picking)` 안내.
2. **3D 온실 맵 (`#map-3d`)** — [map3d.js](file:///home/ubuntu/cobot3/frontend/map3d.js), [farm_layout.js](file:///home/ubuntu/cobot3/frontend/farm_layout.js), [loader_fleet.js](file:///home/ubuntu/cobot3/frontend/loader_fleet.js)
   - **공간 모델**: `Greenhouse A-2` 규격(4개 고설 베드, 3개 통로, 통로당 11구역 총 33개 구역 `aisle1~3_z1~11`, `Y-Station` 도킹/대기 구역, S자 주행 경로)을 3D로 렌더링합니다.
   - **시점 및 KPI**: 상단 미니 KPI(`세션 수확`, S자 경로 기반 `진행률`)와 3가지 카메라 뷰(`쿼터뷰`, `탑뷰`, `로봇 추종`) 제공.
   - **다중 로봇 편대 및 6축 로봇팔 모션 표시 (`fleet-panel`, `ArmOverlay3D`)**: 수확 로봇 1대(`harvester`)와 적재 로봇 2대(`loader_front`, `loader_back`)의 상태·적재 상자 수확량(`loaded_count`) 및 위치 출처 배지(`LIVE`, `DB`, `추정`, `보고`, `재생`, `끊김`)를 실시간 갱신합니다. 또한 `ArmOverlay3D`가 `M0609` 6축 링크(`arm_link_1~6`)의 관절 각도(`joints`)를 실시간 및 세션 재생(`armAt` 보간) 시 3D로 그대로 재현해 움직임 이상을 육안으로 확인할 수 있습니다.
3. **수확 위치 모드 (`#spots-panel`)** — [harvest_spots.js](file:///home/ubuntu/cobot3/frontend/harvest_spots.js)
   - 맵 우측 상단 `3D 맵` / `수확 위치` 토글로 전환하며, `/api/v1/ui/harvest-map`을 조회해 수확 시도 좌표를 3D 맵 위에 점으로 오버레이합니다(빨강=성공, 회색=실패).
   - `현재 세션`과 `전체 세션` 범위 전환을 지원하며, 실패 건수가 많은 **실패 다발 구역 Top 3**(`worstZones`)를 자동 집계해 표시합니다.

### 2.2 딸기 정보 (`#page-berry`)
개별 수확 대상 딸기의 영상, 메타데이터, 실패 원인을 정밀 추적하는 화면입니다. — [berry_page.js](file:///home/ubuntu/cobot3/frontend/berry_page.js), [scan_photo.js](file:///home/ubuntu/cobot3/frontend/scan_photo.js)

- **영상 패널**: 선택된 딸기의 확대 이미지와 스캔 당시 원본 RGB 사진(`scan_image_id`)을 표시하며, 스캔 사진 클릭 시 전체 크기로 확대/축소 토글됩니다.
- **상세 정보 카드**:
  - **일련번호(`berry_id`)**, **숙도 등급(`70 / 80 / 90`)**, **그리퍼 시도 횟수(`cut_retry_count`)**, **결과(`수확 성공 / 수확 중 / 수확 실패`)** 표시.
  - **실패 원인 필터 (`fail-reasons`)**: `CUT_FAILED`(절단 실패), `DROPPED_IN_TRANSIT`(이송 중 낙하), `PLACE_FAILED`(적재 실패), `OTHER`(기타)별 건수를 집계하고, 특정 원인을 클릭하면 해당 원인으로 실패한 딸기만 목록에 필터링합니다.
  - **세션 딸기 목록**: 최근 200건 목록 제공 및 `최신 딸기 따라가기` 버튼으로 실시간 수확 대상을 자동 추적합니다.

### 2.3 카메라 (`#page-camera`)
실시간 영상 스트림과 로봇의 기구학 텔레메트리를 확인하는 화면입니다. — [cctv.js](file:///home/ubuntu/cobot3/frontend/cctv.js)

- **3채널 CCTV 전환 (단축키 `1`, `2`, `3`)**:
  - `CAM 1 수확`: `/api/v1/hmi/camera.mjpeg`
  - `CAM 2 온실 전경`: `/api/v1/hmi/overview.mjpeg`
  - `CAM 3 상자 교환`: Y-Station 상단 3D 가상 카메라(`#exchange-3d`) 또는 `/api/v1/hmi/ystation_top.mjpeg`
  - `MjpegParser`로 스트림을 직접 파싱하여 프레임 수신 간격을 감시하고, 3초 이상 프레임이 없으면 `NO SIGNAL`을 표시합니다.
- **LCD 텔레메트리 (`.lcd-telemetry`)**: 차체 위치·속도(`X`, `Y`, `Yaw`, `Vel`) 및 M0609 6축 관절 각도(`J1~J6`, 실시간 또는 세션 재생 시 표시)를 출력합니다.

### 2.4 통계 (`#page-stats`) — 핵심 분석툴
세션 추이 그래프, 구역별 평가 맵, 세션 비교의 3개 하위 분석 모드로 구성됩니다. 상세 내용은 **3장**에서 다룹니다.

### 2.5 세션 (`#page-sessions`)
DB에 축적된 실험·운영 세션을 관리하는 화면입니다. — [session_page.js](file:///home/ubuntu/cobot3/frontend/session_page.js)

- **세션 목록 테이블**: 시작 시각, 세션 이름, **메모**(백엔드 `PATCH /api/v1/ui/sessions/{id}` 지원 시 DB 저장, 미지원 시 브라우저 `localStorage` 폴백), 진행 시간, 수확 시도, 수확 성공 수를 표시합니다.
- **안전 삭제**: 현재 실행 중인 세션(최근 60초 이내 로봇 위치 기록 존재)은 삭제를 차단하고, 과거 세션만 확인 다이얼로그를 거쳐 DB 내 관련 로그·이미지까지 일괄 삭제합니다.

---

## 3. 분석툴 심층 분석 및 도출 인사이트

웹 UI의 **통계 페이지(`#page-stats`)**와 **보조 분석 기능(`수확 위치`, `딸기 정보`, `세션 재생`)**은 단순 모니터링을 넘어, 로봇 수확 파이프라인의 병목을 진단하고 모델·정책 개선 효과를 정량 검증하는 **분석툴** 역할을 수행합니다.

### 3.1 분석툴 3대 핵심 뷰 구조

#### ① 세션 추이 그래프 (`그래프` 탭 — [session_stats.js](file:///home/ubuntu/cobot3/frontend/session_stats.js), [session_detail.js](file:///home/ubuntu/cobot3/frontend/session_detail.js))
모든 수확 기록 보유 세션(`attempts > 0`)을 시간순 X축에 배치한 3개의 연동 SVG 차트입니다. 한 차트에 마우스를 올리면 3개 차트의 동일 세션 컬럼과 툴팁이 동기화됩니다.
1. **세션별 수확 결과**: 성공(하단)과 실패(상단)를 누적 막대로 표시하여 세션별 절대 작업량을 파악.
2. **세션별 수확률과 실패 원인**: `수확률`과 4가지 실패 원인(`절단 실패`, `이송 중 낙하`, `적재 실패`, `기타`) 비율을 꺾은선으로 중첩 표시. 범례 체크박스로 특정 선을 끄면 Y축 눈금이 남은 선의 최대치에 맞춰 **자동 리스케일링**되어 미세한 실패 원인 변동도 정밀하게 관찰 가능.
3. **세션별 숙도 비율**: 수확에 성공한 딸기의 숙도(`90`, `80`, `70`) 구성을 100% 누적 막대로 표시.
4. **세션 상세 드릴다운 (`SessionDetail`)**: 특정 세션 막대 클릭 시 우측 패널에 성공률/실패율, 숙도별 비율, 실패 원인별 비율을 가로 막대 차트로 상세 출력.

#### ② 구역별 평가 맵 (`구역별 맵` 탭 — [zone_map.js](file:///home/ubuntu/cobot3/frontend/zone_map.js), [zone_steps.js](file:///home/ubuntu/cobot3/frontend/zone_steps.js))
온실 33개 구역(`aisle1~3_z1~11`)의 평면도 위에 **4단계 수확 퍼널(Funnel)** 지표를 시각화하는 공간 분석툴입니다.

```text
[실제 익은 딸기 (ripe)] ──(스캔 인식률)──▶ [인식해서 시도 (tried)] ──(수확 절단 성공률)──▶ [절단 성공 (cut)] ──(적재 성공률)──▶ [상자에 적재 (placed)]
```

- **4가지 전환 가능 지표 (`METRICS`)**:
  - `전체 수확 완료율` = `placed / ripe` (기본 핵심 KPI)
  - `스캔 인식률` = `tried / ripe`
  - `수확 절단 성공률` = `cut / tried`
  - `적재 성공률` = `placed / cut`
- **시각화 및 드릴다운**:
  - 구역별 달성률을 4단계 색상(`85% 이상`, `70~84%`, `50~69%`, `50% 미만`)으로 표시하고, 개별 딸기 위치 점(성공/실패 원인별 색상 구분)을 중첩 렌더링.
  - 특정 구역을 클릭하면 해당 구역으로 부드럽게 줌인(`viewBox` 애니메이션)되며, 우측 패널에서 **직전 단계 대비 손실 개수(`놓침`, `실패`)**와 **구역 내 실패 원인 분해**를 확인.
  - 미선택 상태의 우측 패널에는 **완료율이 낮은 구역**을 오름차순으로 정렬해 우선 개선 대상을 즉시 노출.

#### ③ 세션 비교 (`세션 비교` 탭 — [session_compare.js](file:///home/ubuntu/cobot3/frontend/session_compare.js))
최대 5개 세션을 체크박스로 선택하여 나란히 비교하는 실험 대조 뷰입니다.
- 선택된 세션만으로 `수확 결과` 막대 차트와 `수확률·실패 원인` 꺾은선 차트를 재구성.
- 하단 **평가 지표 비교 표**에 4대 퍼널 지표(`전체 수확 완료율`, `스캔 인식률`, `수확 절단 성공률`, `적재 성공률`)와 운영 규모 지표(`상자에 적재`, `전체 진행 시간`, `진행한 구역`)를 병렬 배치.

### 3.2 분석툴을 통해 도출할 수 있는 핵심 인사이트

1. **수확 실패의 단계별 병목 분리 (Perception vs Control vs Logistics)**
   - 전체 수확 완료율(`placed / ripe`)만 보면 원인이 모호하지만, `구역별 평가 맵`과 `세션 비교`의 4단계 퍼널을 통해 **인식 누락(`tried / ripe` 저하)**인지, **절단 제어 실패(`cut / tried` 저하, `CUT_FAILED`)**인지, **파지 후 이송·적재 손실(`placed / cut` 저하, `DROPPED_IN_TRANSIT`·`PLACE_FAILED`)**인지를 정량적으로 분리하여 개선 우선순위를 결정할 수 있습니다.
2. **온실 내 공간적 취약 구역(Hotspot) 식별**
   - `구역별 맵`의 `완료율이 낮은 구역` 정렬과 `수확 위치`의 `실패가 많은 구역 Top 3`를 결합하면, 특정 통로·구역(예: 베드 잎 가림이 심한 구역, 주행 경로 회전 직후 정렬 오차가 남는 구역)에서 유독 실패가 집중되는 공간적 패턴을 즉시 포착할 수 있습니다.
3. **알고리즘·모델·파라미터 변경의 정량적 A/B 검증**
   - 비전 모델 재학습, 그리퍼 제어 파라미터 튜닝, 또는 Rule 기반 vs HRL(`Option-Critic`) 정책 변경 후 실행한 세션을 `세션 비교`에 올리면, 수확률 변화뿐 아니라 **어떤 실패 원인이 줄고 늘었는지**, **진행 시간 대비 적재 효율이 개선되었는지**를 객관적으로 검증할 수 있습니다.
4. **미인식 구역 누락으로 인한 인식률 과대평가 방지**
   - 로봇이 구역을 지나갔으나 딸기를 하나도 인식하지 못한 경우(`harvest_logs`에 시도 기록 0건), 로그만 집계하면 해당 구역이 분모에서 빠져 인식률이 실제보다 높게 왜곡됩니다. `zone_steps.js`의 `stoppedZones()`가 이동 로그(`nav_logs`)에서 `HARVESTING` 상태로 10초 이상 정지한 구역을 찾아 분모(`ripe`)에 강제 포함시킴으로써 **실제 현장 기준의 정확한 스캔 인식률**을 산출합니다.
5. **실패 사례의 시공간·시각·모션 통합 역추적**
   - `통계`에서 문제 세션/구역을 특정한 뒤, `딸기 정보`에서 해당 실패 원인(`CUT_FAILED` 등)으로 필터링해 **스캔 원본 사진(비전 문제 여부)**을 확인합니다.
   - 동시에 `세션 재생`의 `로봇 추종` 뷰에서 3D 로봇팔(`ArmOverlay3D`)의 접근·절단·회수 궤적과 `카메라` 페이지의 `J1~J6` 관절 각도를 교차 확인하여, 실패가 **비전 인식 오차** 때문인지 **로봇팔 움직임 이상(특이점·관절 한계, 비정상 급회전, 베드/줄기 간섭, 그리퍼 개폐 타이밍 어긋남)** 때문인지 명확히 분리·진단할 수 있습니다.

---

## 4. 분석툴을 고려한 시스템 설계

분석툴이 요구하는 정확성·실시간성·비교 가능성을 보장하기 위해 백엔드와 프론트엔드는 다음과 같이 설계되었습니다.

### 4.1 비침습적 읽기 전용 UI 계층 분리 (`hmi_server.py` + `analytics_repo.py`)
- **계층 분리**: 로봇 제어 및 DB 로깅을 담당하는 코어 백엔드(`backend/app/main.py`)를 수정하지 않고, `frontend/hmi_server.py`가 앱을 임포트해 `/api/v1/ui/*` 읽기 전용 라우터를 앞에 마운트합니다. 이를 통해 관제·분석 기능이 수확 루프의 트랜잭션 안정성에 영향을 주지 않도록 격리했습니다.
- **서버 측 집계 파이프라인 (`analytics_repo.py`)**:
  - `/api/v1/analytics/sessions/{session_id}/breakdown`: 단일 호출로 구역별(`by_zone`), 숙도별(`by_ripeness`), 실패 원인별(`by_fail_reason`), 접근 방식별(`by_approach_mode`) 지표를 일괄 집계.
  - `/api/v1/analytics/berries/{berry_id}/trace`: `berry_id` 하나로 `strawberry → detection → capture → harvest_logs → harvest_results`를 역추적해 디버깅 경로를 단일화.
  - `/api/v1/analytics/damage-rate`: 상자 적재 완료(`inside_crate: true`) 딸기 기준 손상률(`quality_status == "DAMAGED"`) 산출.

### 4.2 좌표 정합 및 구버전 데이터 방어 설계
- **3D/2D 맵 좌표 역변환 (`berry_spot` in `hmi_server.py`)**:
  - `harvest_logs.stem_pose_base`는 로봇팔 베이스(`m0609_base`) 기준 상대 좌표이므로, 수확 시각 기준 `±20초` 이내의 `nav_logs`에서 로봇의 위치·방향(`robot_x`, `robot_y`, `yaw`)을 조회해 회전 변환 후 `/odom` 좌표를 복원하고, 프론트엔드에서 `ODOM_ORIGIN(-1.5, 1.92)`을 더해 온실 맵 좌표와 일치시킵니다.
  - 한 번 계산된 좌표는 `spot_cache`에 메모이제이션하여 반복 폴링 시 DB 조회 부하를 줄입니다.
- **구역 체류 판정 및 정합성 필터 (`zone_steps.js`)**:
  - `HARVESTING` 상태가 첫 구역 진입 후 유지되는 특성을 고려해, 구역 중심 반경(`x: ±0.12 m`, `y: ±0.30 m`), 속도(`≤ 0.05 m/s`), 체류 시간(`≥ 10 s`) 조건으로 실제 작업 구역을 판별(`stoppedZones`)합니다.
  - 통로 번호 체계가 변경되기 전의 구버전 세션은 `hasOldAisles()`로 자동 탐지(통로 내 딸기의 절반 이상이 구역 y범위 밖으로 매핑되는 경우)하여 비율 계산에서 제외, 분석 지표 오염을 방지합니다.
  - 아직 수확이 진행 중인 현재 구역(`workingZone`)은 완료 전까지 전체 합계(`this.sum`)에서 분리(`this.partial`)하여 실시간 진행 중 수치가 완료율을 왜곡하지 않도록 설계했습니다.

### 4.3 프론트엔드 성능·동시성·상태 관리 설계
- **증분 캐싱 및 점진적 렌더링 (`session_stats.js`)**:
  - 각 세션의 캐시 키를 `${attempts}/${success}`로 두어, 완료 건수가 변하지 않은 과거 세션은 `breakdown` 및 `harvest-counts`를 재요청하지 않습니다.
  - 다수 세션의 상세 데이터를 순차 로드할 때도 `REDRAW_MS(300ms)` 간격으로 차트를 점진 갱신해 UI 블로킹을 방지합니다.
- **활성 페이지 기반 폴링 및 레이스 컨디션 방지**:
  - `setShown(shown)` 콜백을 통해 사용자가 실제로 보고 있는 탭에서만 DB 폴링 타이머를 가동합니다.
  - 비동기 요청마다 고유 토큰(`this.request = {}`)을 발급해, 응답 도착 전 탭이나 세션이 전환되면 이전 응답을 즉시 폐기합니다.
- **실시간 관제와 세션 재생의 상태 격리 (`session_menu.js`, `replay.js`)**:
  - `카메라` 및 `통계` 페이지 진입 시 `setSuspended(true)`로 재생 타이머를 일시 정지해 실시간·과거 데이터 혼선을 막고, 재생 모드에서는 `SessionRecord`가 메모리 내 타임스탬프 이진 탐색(`indexAt`)과 선형 보간(`poseAt`, `armAt`)으로 DB 추가 요청 없이 부드러운 배속 재생을 제공합니다.
