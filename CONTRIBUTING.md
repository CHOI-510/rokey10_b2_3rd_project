# 협업 규칙

## 흐름

1. 위임 범위, 관련 이슈, 담당 브랜치 및 열린 PR을 확인한다. 작업 하나에 이슈·브랜치·PR을 각각 하나씩 두고, 큰 작업은 이슈를 나눈다.
2. 담당 브랜치에서 구현하고 관련 단위·회귀·통합 시험을 실행한다.
3. 실제 변경 내용과 스테이징 대상을 검토하고 `git diff --check` 및 `git diff --cached --check`를 실행한다.
4. 필요한 파일만 커밋하고 담당 브랜치에 Push한다.
5. 상세 PR을 생성하거나 기존 열린 담당 PR의 본문과 커밋을 갱신한다.
6. 원격 브랜치 SHA와 PR HEAD가 검증한 커밋과 일치하는지 확인하고 PR 링크를 확보한다.
7. 검증 근거, 병합 판단, 남은 필수 조건을 인간 PM에게 전달하고 검토를 요청한다. 에이전트 작업은 병합 전에 종료한다.

## 에이전트 권한

- 위임 범위 안에서 담당 브랜치와 독립 worktree 생성, 구현·수정, 단위·회귀·통합 테스트, 실험과 증거 기록,
  로컬 커밋, 담당 브랜치 Push, 새 PR 생성, 담당 PR 본문 갱신과 수정 커밋 추가, 리뷰 반영, Draft PR 생성·유지를 허용한다.
  개별 작업에서 사용자가 제한한 Push·PR 생성은 그 제한을 우선한다.
- 모든 원격 PR의 직접 병합을 금지한다. `gh pr merge`, GitHub API, 웹 UI, Squash Merge, Rebase Merge,
  Auto-merge 활성화, Merge Queue 등록을 포함한다. 테스트가 모두 통과해도 최종 병합은 인간 PM 또는 지정된 인간 관리자만 수행한다.
  로컬 통합 시험용 임시 브랜치에서의 merge는 허용한다.
- `main`과 보호 브랜치에 직접 Push하거나 Force Push 및 `--force-with-lease`를 사용하지 않는다.
  브랜치 보호·Ruleset 변경, 필수 리뷰·검사 우회, 자기 작업 승인을 위한 리뷰 조작을 금지한다.
- 다른 담당자의 브랜치나 worktree를 무단 수정하거나 미커밋 변경을 초기화하지 않는다. 허가 없이 원격 브랜치를 삭제하지 않는다.

## 브랜치 이름

```
{type}-{이슈번호}-{짧은-설명}
```

| type | 언제 |
|---|---|
| `feat` | 기능 개발 |
| `fix` | 버그 수정 |
| `docs` | 문서 · 주석 |
| `chore` | 설정 · launch · yaml 좌표 · 빌드 · .gitignore 처럼 기능도 버그도 아닌 것 |

예) `feat-12-move-to-server` · `fix-15-detect-tf-frame` · `docs-3-readme` · `chore-20-locations-yaml`

사용자가 작업 브랜치를 지정하면 해당 이름을 사용한다.

## 커밋 메시지

```
{type}({scope}): {내용}
```

- type 은 브랜치와 같은 4가지. 내용은 한글로, "무엇을 했는지" 한 줄.
- 한 커밋에는 한 가지 변경만. 사용자가 커밋 메시지나 PR 제목을 지정하면 그대로 사용한다.

| scope | 패키지 · 폴더 |
|---|---|
| `interfaces` | repair_interfaces |
| `common` | repair_common (names.py · yaml) |
| `control` | repair_control |
| `database` | repair_database (SQLite · db_report) |
| `gui` | repair_gui (관리자 PyQt) |
| `web` | repair_web (작업자 웹) |
| `nav` | repair_navigation |
| `manip` | repair_manipulator |
| `vision` | repair_vision |
| `bringup` | repair_bringup |
| `equipment` | repair_equipment (리프트 · 지게차 · 차량 서버 · fake · Isaac bridge) |
| `isaac` | isaacpjt |
| `repo` | README · docs/ · 규칙 · 스크립트 등 레포 전체 |

```
feat(control): 작업 요청 시 로봇 자동 배정
feat(nav): 도착 후 정차 보정 추가
fix(vision): base_link 좌표 변환 오류 수정
chore(common): locations.yaml 실제 좌표 반영
docs(repo): PC별 실행 순서 추가
```

## PR

- 제목은 기본적으로 커밋 규칙을 따른다. 이슈를 함께 닫아야 할 때 `Closes #이슈번호`를 사용한다.
- [PR 템플릿](.github/pull_request_template.md)의 모든 섹션을 검토와 재현을 위한 기술 인수인계 자료로 작성한다.
  [PR #35](https://github.com/CHOI-510/rokey10_b2_3rd_project/pull/35)의 실행 단계, 구성도, 구체적인 명령, 정량 결과, 실패 조건을 상세도 기준으로 삼는다.
  복잡한 기능은 몇 줄짜리 요약만으로 제출할 수 없다. 작은 변경은 해당 없는 섹션에 `N/A`와 이유를 쓰고 분량을 위한 서술은 피한다.
- 필수 검증이 미완료이거나 외부 의존성으로 막혔다면 새 PR은 Draft로 생성하고, 기존 담당 PR에도 미검증·차단 사유와 남은 조건을 기록한다.
- 병합 전 `./test.sh` 통과와 은정·지환 중 1명의 승인이 필요하다. `repair_interfaces` 변경은 은정 리뷰를 권장한다.

## 실험과 증거

- [AGENTS.md의 실험 기록 규칙](AGENTS.md#experiment--validation-documentation)과
  [실험 기록 절차](experiments/README.md)를 따르고 PR에 관련 Run ID와 증거 위치를 남긴다.
- 장시간 raw log, 모델, 영상, DB, 생성 USD, 캐시는 외부 저장소에 보존한다. 필요한 외부 에셋의 경로, 버전, 해시, 접근 방법을 기록하고 비밀정보는 Git에 넣지 않는다.
- 공용 GPU 노트북에서는 담당 worktree와 별도 빌드·로그 경로를 사용하고, 예약된 ROS 도메인과 에셋 경로를 확인한다.
  다른 담당자의 프로세스, ROS 도메인, 빌드 산출물, 외부 에셋을 점유하거나 수정하지 않는다.

## 통합에 꼭 지킬 것

- 검토 지연이 예상되면 남은 조건을 PM에게 공유한다. 병합된 원격 브랜치 정리는 인간 관리자 또는 명시적으로 위임받은 담당자가 수행한다.
- **`repair_interfaces` 가 바뀌면** 머지 후 단톡 공지 → 모두 pull · `rm -rf build install log` · 클린 빌드. 세 PC 커밋이 같아야 통신된다.
- **장면 USD 는 바이너리라 병합 불가** → 고치기 전에 단톡 공지 · 한 번에 한 사람. 새 에셋은 상대경로 · 100 MB 이하.
- **로봇 URDF 는 한 곳이 원본** (Isaac · MoveIt 이 같이 씀) → 에셋 수정은 URDF 에서 ([로드맵](docs/ROADMAP.md)).
- 이름은 `names.py` · 장소는 `locations.yaml` · 장비는 `equipment.yaml` 에서만. 하드코딩 금지.
- PR 전 `./test.sh` (yaml · 관제 로직 · DB). 노드를 건드렸으면 `./test.sh --smoke` 도.
- 도메인: 통합 136 · 개인 테스트는 본인 번호 (README 표). 같은 네트워크에서 같은 번호로 robot1 을 두 명이 띄우면 섞인다.

## 새 패키지를 추가할 때

PR 하나에 같이 넣는다: 패키지 README (담당 · PC · 실행 · 완료 기준), 루트 README 의 「구성 및 담당」 표 한 줄,
이 문서의 scope 표 한 줄, `.github/CODEOWNERS` 한 줄, `test.sh` 에 테스트 폴더가 있으면 경로 추가.

## 이슈

`.github/ISSUE_TEMPLATE` 의 feat · fix · docs 템플릿을 쓴다. 담당자(Assignees)를 꼭 지정한다.

## GitHub 보호 설정 (인간 관리자)

- Settings의 Branch protection 또는 Rulesets에서 `main` 및 보호 대상 브랜치에 PR 경유, 승인 1명 이상,
  Code Owner 승인, 리뷰 대화 해결을 요구한다. 코드 변경 후 기존 승인 무효화를 적용하고, 실제 CI가 제공하는 검사만 필수 검사로 등록한다.
- Force Push와 삭제를 차단하고 관리자까지 규칙을 적용한다. 필수 승인·검사 우회 권한은 부여하지 않는다.
  수동 병합 정책에 맞춰 Auto-merge를 비활성화하고 Merge Queue를 필수로 설정하지 않는다.
- 에이전트 전용 계정 또는 앱은 담당 브랜치 Push와 PR 작업에 필요한 최소 권한만 부여하고 관리자와 우회 권한을 제외한다.
  지원되는 저장소에서는 보호 브랜치 갱신 권한을 인간 PM·지정 관리자에게만 부여하고 같은 PR 요건을 적용한다.
  개인 소유 저장소처럼 사용자별 제한 기능을 쓸 수 없는 경우 에이전트에 원본 저장소 쓰기 권한을 주는 대신
  작업용 fork에 Push하고 원본을 대상으로 PR을 여는 방식으로 권한을 분리한다.
  CODEOWNERS 승인만으로 병합 실행 권한이 제한되지는 않으므로 일반 에이전트 계정으로 차단 여부를 검증한다.
