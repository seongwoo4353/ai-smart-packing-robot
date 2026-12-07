# 계획 구체화 멀티에이전트 — 설계 문서

- 작성일: 2026-11-27
- 상태: 사용자 승인 대기

## 1. 의도와 이유

거친 아이디어나 초안 계획을 넣으면, 역할이 나뉜 4개 에이전트가 협업해 **실행 가능한 프로젝트 계획서**로 구체화한다.
사람이 매번 "목표가 뭐지? 범위는? 이게 가능한가? 일정은?"을 반복해 묻는 과정을 자동화하되,
**최종 결정권은 사용자**에게 남긴다(중간 확인 단계).

## 2. 목표 / 비목표 / 반목표

**목표**
- 역할 분리: Orchestrator(의도 파악) → Researcher(세부 조사) → Planner(일정·구조화) → Critic(검증·보완)
- 공유 State로 컨텍스트를 공유하되, 각 에이전트에는 필요한 조각만 전달해 토큰 최적화
- 모든 에이전트 출력은 스키마로 강제 → 양식 통일
- 무한 루프·환각 방지, 명확한 정지 조건
- 사용자가 조건을 수정하거나 승인하는 중간 확인 단계
- 모든 계획에 기본 점검 항목 적용:
  - 목표와 범위 명확화(결과물, 포함·제외 범위 → 범위 확장 방지)
  - 타당성(수익성·실현 가능성·법적/규제 요건·팀 역량 적합성)
  - 이해관계자 정렬(주요 이해관계자와 기대치)

**비목표**
- 계획을 실제로 실행(이슈 생성, 일정 등록 등)하지 않는다.
- 원격 서버 배포·다중 사용자·로그인 없음 — 내 PC에서 혼자 쓰는 로컬 앱.

**반목표 (돌아가도 실패로 보는 것)**
- 출처 없는 주장이 "사실"처럼 계획서에 들어감
- Critic ↔ Planner가 끝없이 왕복하거나, 사용자 확인 없이 범위가 몰래 늘어남
- 에이전트마다 출력 양식이 달라 결과물을 기계적으로 읽을 수 없음

## 3. 접근 방식 (Approaches)

| 방식 | 장점 | 단점 |
|---|---|---|
| ① 순차 파이프라인 + 제한된 비평 루프 | 단순, 비용 예측, 정지 조건을 코드로 보장 | 순서 고정, 앞 단계 오류 전파 |
| ② 오케스트레이터 지휘형 | 유연 | LLM 라우팅 → 루프 위험·비용 예측 불가 |
| ③ 블랙보드(공유 상태판) | 부분 갱신으로 토큰 효율 | 구현 복잡, 흐름이 안 보임 |
| ④ 생성-비평 토론형 | 품질 최고 | 비용·정체 위험, 조사 1회뿐 |

**선택: ① + ③ 혼합 (사용자 결정).**
흐름은 ①처럼 코드가 고정 순서로 통제하고, 데이터는 ③처럼 하나의 공유 State에 쌓는다.
Critic이 지적한 이슈는 `target` 필드로 담당 에이전트에 라우팅되어 **그 부분만** 재작업한다.

## 4. 흐름

```
입력(아이디어/초안)
  │
  ▼
[Orchestrator] 의도·목표·범위 추출 ─▶ ⏸ 확인 #1: 범위 확인 (승인/수정)
  │
  ▼
[Researcher] 타당성·이해관계자·리스크 조사 (웹 검색, 출처 필수)
  │
  ▼
[Planner] 단계·WBS·마일스톤·일정
  │
  ▼
[Critic] 검증 → pass? ──아니오──▶ issues를 target별로 라우팅
  │ 예                         (research 이슈 → Researcher 부분 재조사,
  │                             plan 이슈 → Planner 부분 수정,
  │                             intent 이슈 → 사람에게 질문)
  │                            → 다시 Critic (최대 N회)
  ▼
⏸ 확인 #2: 초안 확인 (승인 / 조건 수정 / 중단)
  │ 수정 → Orchestrator가 intent 갱신 → 영향받은 섹션만 stale 표시 → 해당 단계부터 재실행
  ▼
최종 산출물: state.json + plan.md
```

## 5. 공유 State (블랙보드)

Pydantic 모델 하나(`PlanState`)를 단일 진실 원천으로 사용한다. 매 단계 후 `output/<run_id>/state.json`에 저장(중단 후 재개 가능).

```
PlanState
├─ meta: run_id, version, iteration, tokens_used, stale_sections[]
├─ request: 원문 입력, user_feedback[]
├─ intent            (Orchestrator 작성)
│   goal, deliverables[], in_scope[], out_of_scope[],
│   success_criteria[], constraints[], assumptions[]
├─ research          (Researcher 작성)
│   feasibility: {profitability, technical, legal_regulatory, team_capability}
│       각 항목 = Finding[]: {id, claim, source_url|null, is_assumption, confidence}
│   stakeholders[]: {name, role, expectations, influence}
│   risks[]: {id, description, likelihood, impact, mitigation}
├─ plan              (Planner 작성)
│   phases[], wbs[]: {id, task, owner_role, duration_days, depends_on[], deliverable, evidence_ids[]}
│   milestones[]: {name, date_or_week, exit_criteria}
├─ review            (Critic 작성)
│   verdict: pass|revise, score(0~10),
│   issues[]: {id, target: intent|research|plan, severity: high|med|low, description, fix_hint}
└─ open_questions[]  (사람이 답해야 하는 것)
```

**컨텍스트 최적화 — 에이전트별로 받는 조각**

| 에이전트 | 읽기 | 쓰기 |
|---|---|---|
| Orchestrator | request, user_feedback | intent, open_questions |
| Researcher | intent (+ 재작업 시 research 이슈만) | research (부분 갱신) |
| Planner | intent, research 요약(id·claim만) (+ plan 이슈만) | plan (부분 갱신) |
| Critic | intent, research, plan | review |

전체 대화 기록은 넘기지 않는다. 프롬프트 앞부분(시스템 프롬프트·스키마)은 고정해 프롬프트 캐싱을 적용한다.

## 6. 구조화 출력 강제

- 각 에이전트는 `client.messages.parse(..., output_format=<Pydantic 모델>)`로 호출 → API 차원에서 스키마 보장.
- 파싱/검증 실패 시 오류 내용을 붙여 1회 재시도, 다시 실패하면 실행 중단 + 상태 저장.
- 최종 `plan.md`는 State에서 **템플릿으로 렌더링**(LLM이 자유 서술하지 않음) → 양식 완전 통일.

## 7. 무한 루프·환각 방지와 정지 조건

**정지 조건 (코드로 강제, 하나라도 걸리면 확인 #2로 이동)**
1. 합격: `score ≥ 8.5` 이고 `severity=high` 이슈 0개
2. 최대 비평 루프 3회 도달
3. 정체: 직전 라운드 대비 점수 상승 < 0.5
4. 반복 이슈: 같은 이슈(설명 유사)가 2라운드 연속 등장 → 자동 수정 포기, 사람에게 질문으로 전환
5. 토큰 예산 초과(실행당 상한, 기본값 설정 파일)

확인 #2에 도달하면 어떤 조건으로 멈췄는지 사용자에게 표시한다.

**환각 방지**
- Researcher의 모든 Finding은 `source_url`이 있거나 `is_assumption=true`여야 함(스키마 + 코드 검사).
  출처 없이 `is_assumption=false`인 Finding은 코드가 자동으로 high 이슈 생성.
- Planner의 WBS 항목은 근거로 `evidence_ids`(research의 id)만 참조 가능 → 존재하지 않는 id는 코드가 검출.
- Critic 체크리스트에 "근거 없는 주장", "out_of_scope 항목이 plan에 등장(범위 확장)" 포함.
- plan.md에서 가정(assumption)은 별도 표시해 사실과 구분.

## 8. 중간 확인 단계 (Human-in-the-loop)

- **확인 #1 (범위 확인)**: Orchestrator가 뽑은 목표·포함/제외 범위·성공 기준을 보여주고 승인/수정. 잘못된 범위로 조사·계획 비용을 쓰는 것을 막기 위함. *(Claude 제안 — 원하지 않으면 끌 수 있게 `--no-scope-check`)*
- **확인 #2 (초안 확인)**: 계획 초안 + Critic 요약 + 정지 사유 + open_questions 표시.
  - `a` 승인 → 최종 저장
  - `e` 조건 수정(자유 텍스트) → Orchestrator가 intent에 반영, 영향받는 섹션을 stale로 표시하고 그 단계부터 재실행
  - `q` 중단(상태 저장, 나중에 `--resume`)

## 9. 기술 결정

- 언어/SDK: Python 3.10+, `anthropic` SDK, `ollama` Python 라이브러리, `pydantic` v2.

### 9.1 하이브리드 실행: Anthropic + Ollama (사용자 결정)

토큰을 많이 쓰는 에이전트만 Anthropic API로 실행하고, 나머지는 로컬 Ollama로 실행한다. 에이전트마다 쓸 모델은 파라미터로 선택한다.

**Provider 추상화** (`plan_agents/llm/`)
```
LLMProvider (인터페이스)
  parse(system, user, schema: type[BaseModel]) -> BaseModel   # 구조화 출력
  research(system, user) -> (text, sources[])                   # 웹 검색 (지원 시)
  supports_web_search: bool
├─ AnthropicProvider  messages.parse(output_format=schema), web_search 서버 툴
└─ OllamaProvider     chat(format=schema.model_json_schema()) → pydantic 검증, 웹 검색 없음
```
양쪽 모두 같은 Pydantic 스키마를 쓰므로 출력 양식은 provider와 상관없이 동일하다.

**기본 배정** *(Claude 제안 — 토큰 사용량 기준)*

| 에이전트 | 기본 provider | 이유 |
|---|---|---|
| Orchestrator | ollama | 입력이 짧고 출력도 짧음 |
| Researcher | anthropic | 웹 검색 + 긴 조사 결과 → 토큰 최다, 출처 확보 필수 |
| Planner | ollama | 조사 요약(id·claim)만 입력, 구조화 작업 |
| Critic | anthropic | State 전체를 읽음(입력 최다), 합격 판정의 품질이 루프 정지를 좌우 |

**모델 선택 파라미터** (`provider:model` 형식, CLI > config.yaml > 기본값 순으로 적용)
```
python -m plan_agents "아이디어" \
  --orchestrator ollama:qwen3:8b \
  --researcher anthropic:claude-opus-5-5 \
  --planner ollama:qwen3:8b \
  --critic anthropic:claude-opus-5-5

python -m plan_agents "아이디어" --all ollama:qwen3:8b    # 전부 로컬 (테스트용, 비용 0)
```

**provider별 주의점**
- Ollama에는 웹 검색이 없다. Researcher를 Ollama로 돌리면 모든 Finding이 `is_assumption=true`가 되고 plan.md에 "출처 미확인" 경고를 붙인다. 출처 없음 자동 이슈는 이 경우 high가 아니라 low로 낮춰서, 테스트할 때 루프가 무한히 돌지 않게 한다.
- 로컬 소형 모델은 스키마를 어길 수 있다. 검증에 실패하면 오류를 붙여 재시도한다(Ollama는 2회, Anthropic은 1회). 그래도 실패하면 중단하고 상태를 저장한다.
- Ollama 기본 모델은 `qwen3:8b`(한국어 성능, RTX 4060 8GB VRAM에 맞음). 주소는 `OLLAMA_HOST`, 기본값 `http://localhost:11434`.
- Anthropic: `claude-opus-5-5`, adaptive thinking. effort는 Researcher `medium`, Critic `high`. 거절(refusal) 대비 server-side `fallbacks: "default"`를 쓴다.
- Researcher 웹 검색(Anthropic): `web_search_20260209` 서버 툴. 인용과 구조화 출력은 한 호출에 같이 쓰기 어려우므로 **2단계**로 호출한다: ① 검색 호출(자유 서술 + 출처) → ② parse 호출로 스키마 변환. *(Claude 결정)*
- State의 `meta`에 에이전트별 provider·모델·토큰 사용량을 기록한다. 토큰 예산은 Anthropic 호출에만 적용한다.

### 9.2 기타

- 인터페이스: 웹 UI(§12)와 CLI 두 가지. 둘 다 같은 코어(`pipeline.py`)를 호출한다. CLI: `python -m plan_agents "아이디어"` 또는 `--file 초안.md`, `--resume <run_id>`, `--no-scope-check`.
- 출력 언어: 한국어(스키마 필드명은 영어). *(Claude 결정)*
- 인증: SDK 기본 자격 증명 해석(`ANTHROPIC_API_KEY` 또는 `ant auth login`).
- 설정: `config.yaml` (에이전트별 provider:model, effort, 최대 루프, 합격 점수 8.5, 토큰 예산).

### 9.3 테스트

| 종류 | 실행 | 비용 |
|---|---|---|
| 단위 테스트 | `pytest` — FakeProvider로 정지 조건·이슈 라우팅·가드·렌더링 검증 | 0 |
| Ollama 통합 테스트 | `pytest -m ollama` — 전 에이전트 로컬 모델로 파이프라인 끝까지 실행, 스키마 준수 확인 | 0 (로컬) |
| UI 테스트 | `streamlit.testing.v1.AppTest`로 FakeProvider를 쓴 상태 전이 화면 확인 | 0 |
| Anthropic 스모크 테스트 | `pytest -m anthropic` — 1회 실행, 사용자가 명시적으로 돌릴 때만 | 유료 |

Ollama가 없거나 모델이 받아져 있지 않으면 `ollama` 마크 테스트는 skip한다.

## 10. 실행 환경: Windows + Ubuntu (사용자 결정)

두 OS를 모두 정식으로 지원한다(WSL은 부가 안내).

- Windows 10/11과 Ubuntu 22.04/24.04에서 같은 코드로 동작한다. 순수 Python 코드만 쓰고 셸에 의존하지 않는다.
- 경로는 모두 `pathlib`으로 다룬다. 파일 읽기/쓰기는 항상 `encoding="utf-8"`을 지정한다. Windows 기본 인코딩(cp949)에서 한글이 깨지는 것을 막기 위해서다.
- 실행 스크립트: `run.sh`(Ubuntu), `run.bat`(Windows). 처음 실행하면 venv를 만들고 `pip install -r requirements.txt`를 한 뒤 UI를 띄운다.
- Ollama: Windows는 설치 프로그램, Ubuntu는 공식 install.sh로 설치한다. 앱이 시작할 때 `OLLAMA_HOST`에 연결해 보고, 실패하면 UI에 "Ollama 미실행" 경고를 띄운다. 이 경우 Ollama 에이전트는 선택할 수 없다.
- WSL(Windows 안의 Ubuntu)에서 앱을 돌리고 Ollama는 Windows 쪽에서 돌리는 경우, `OLLAMA_HOST`에 Windows 호스트 주소를 넣으면 된다. README에 안내한다.
- API 키: 환경 변수 `ANTHROPIC_API_KEY` 또는 프로젝트의 `.env` 파일(`python-dotenv`로 읽음, git에서 제외). UI는 키가 있는지만 표시하고 키 값은 표시하지 않는다.

## 11. 폴더 구조 (예정)

```
plan-agents/
├─ docs/                       설계·계획 문서
├─ plan_agents/
│  ├─ __main__.py              CLI
│  ├─ ui/app.py                Streamlit 메인 화면(사이드바 포함)
│  ├─ ui/pages/설정.py          전체 설정 화면
│  ├─ settings.py              Settings 모델, config.yaml 읽기/쓰기·검증
│  ├─ state.py                 PlanState 및 하위 스키마
│  ├─ agents/                  orchestrator.py researcher.py planner.py critic.py
│  ├─ llm/                     base.py anthropic_provider.py ollama_provider.py fake.py registry.py("provider:model" 해석)
│  ├─ prompts/                 에이전트별 시스템 프롬프트 (.md)
│  ├─ pipeline.py              흐름 제어, 이슈 라우팅, 정지 조건
│  ├─ guards.py                출처 검사, evidence_id 검사, 반복/정체 감지
│  ├─ checkpoint.py            사용자 확인 단계
│  └─ render.py                State → plan.md 템플릿
├─ tests/                      LLM 모킹 기반 단위 테스트(정지 조건·라우팅·가드)
├─ config.yaml  requirements.txt  run.sh  run.bat  .env.example  README.md
└─ output/<run_id>/            state.json, plan.md
```

## 12. 웹 UI

**기술 선택: Streamlit** *(Claude 결정)*. Python만으로 만들 수 있고 Windows와 Ubuntu에서 똑같이 동작한다. 실행하면 브라우저가 `localhost:8501`로 열린다. 다른 방식을 고려하지 않은 이유: 데스크톱 GUI(PySide)는 개발량이 많고 OS별 패키징 문제가 생긴다. FastAPI+직접 만든 HTML은 이 목적에 비해 작업량이 과하다.

**코어를 단계별로 실행하는 상태 머신으로 만든다.** 사용자 확인 단계에서 파이프라인이 멈춰야 하므로, `pipeline.advance(state, on_event)`는 다음 확인 지점이나 종료 지점까지만 실행하고 `state.meta.status`를 남긴다. 상태 값은 `running | awaiting_scope | awaiting_draft | done | failed`이다. UI와 CLI는 이 상태를 보고 화면을 그리거나 입력을 받은 뒤 다시 `advance`를 호출한다. State가 파일로 저장되므로 브라우저를 새로고침하거나 앱을 다시 켜도 이어서 할 수 있다.

**화면 구성**
```
┌ 사이드바 ─────────────────┐┌ 메인 ───────────────────────────────────────┐
│ ● Ollama 연결됨           ││ ① 입력: [아이디어/초안 텍스트]  [파일 업로드] │
│ ● Anthropic 키 있음       ││          [▶ 실행]                            │
│ 에이전트 모델              ││ ② 진행: O ✔ → R ⏳ → P · → C ·  루프 1/3     │
│  Orchestrator [ollama:qwen3:8b ▾]│   점수 추이 6.0 → 7.8 → …   실시간 로그    │
│  Researcher [anthropic:…  ▾]││ ③ ⏸ 범위 확인: 목표/포함/제외/성공기준       │
│  Planner      [ollama:…   ▾]││    (표로 수정 가능) [승인] [수정 반영]        │
│  Critic       [anthropic:…▾]││ ④ ⏸ 초안 확인: 정지 사유 배지                │
│ 합격 점수 [8.5] 최대 루프[3]││    탭: 개요|타당성|이해관계자|WBS|마일스톤|   │
│ 토큰 예산 [ ]  범위확인 ☑ ││        리스크|Critic 지적|미해결 질문         │
│ ── 실행 기록 ──           ││    [승인] [조건 수정: ____] [중단]           │
│  run_1127_0930 (완료)     ││ ⑤ 결과: plan.md 미리보기  [⬇ .md] [⬇ .json] │
│  run_1127_1012 (확인 대기)││                                              │
└───────────────────────────┘└──────────────────────────────────────────────┘
```
- 사이드바의 모델 목록은 Ollama 쪽은 `ollama list` 결과로, Anthropic 쪽은 config에 적힌 모델로 채운다. 직접 입력도 가능하다.
- 가정(출처 없음)으로 표시된 Finding은 노란 배지, 출처가 있는 것은 링크로 보여준다.
- 진행 이벤트(`on_event`)를 `st.status`로 실시간 표시한다. 실행은 동기 방식으로 하고, 몇 분 걸리는 실행은 진행 표시로 대응한다.

## 13. 설정 (사용자 결정: 조정 가능한 옵션은 모두 설정 화면에서 바꿀 수 있고, 중요한 옵션은 사이드바에도 둔다)

**저장 방식**
- 모든 옵션은 `config.yaml` 하나로 관리한다. 설정 화면(Streamlit `pages/설정.py`)에서 바꾼 값은 [저장]을 누르면 기록된다.
- 각 탭에 [기본값 복원] 버튼이 있다.
- 사이드바에서 바꾼 값은 *이번 실행에만* 적용된다. 계속 쓰려면 사이드바의 [기본값으로 저장]을 누른다. *(Claude 결정)*
- 저장할 때 Pydantic `Settings` 모델로 값을 검증한다(범위, 형식). 잘못된 값은 해당 칸에 오류를 표시하고 저장하지 않는다.
- 실행할 때 사용한 설정 전체를 `state.meta.settings`에 남긴다. 나중에 같은 조건으로 재현하기 위해서다.

**사이드바 (중요 옵션)**
- 연결 상태: Ollama, Anthropic 키
- 에이전트 4개의 provider:model
- 합격 점수, 최대 비평 루프
- 토큰 예산
- 범위 확인 켜기/끄기
- 실행 기록(이어하기)

**설정 화면 (전체 옵션, 탭별)**

| 탭 | 옵션 |
|---|---|
| 모델 | 에이전트별 provider:model, Anthropic effort(low~max), max_tokens, Ollama temperature·num_ctx, 요청 timeout, 스키마 검증 실패 재시도 횟수(provider별), refusal fallback 켜기/끄기, 프롬프트 캐싱 켜기/끄기 |
| 루프·정지 | 합격 점수(0~10, 기본 8.5), high 이슈 0개 필수 여부, 최대 비평 루프(기본 3), 정체 판정 점수 상승폭(기본 0.5), 반복 이슈 판정 연속 횟수(기본 2), 토큰 예산(Anthropic 호출만 적용) |
| 환각 방지 | 출처 필수 여부, 출처 없는 Finding의 이슈 심각도(Anthropic·Ollama 각각), 웹 검색 최대 횟수(max_uses), 허용·차단 도메인 목록, evidence_id 검사 켜기/끄기 |
| 계획 기본값 | 기본 점검 항목(목표·범위 / 타당성 4가지 / 이해관계자)별 켜기/끄기, 사용자 점검 항목 추가, 일정 단위(일/주), 프로젝트 시작일, WBS 최대 항목 수, 리스크 최소 개수 |
| 확인 단계 | 범위 확인 켜기/끄기, 초안 확인 켜기/끄기(끄면 경고: 자동 승인됨), 확인 화면에 Critic 상세 표시 여부 |
| 연결 | OLLAMA_HOST(+[연결 테스트]), Ollama 모델 목록 새로고침, Anthropic API 키(가려진 입력칸, `.env`에 저장, 값은 다시 표시하지 않음), 기본 Anthropic 모델 목록 |
| 프롬프트 | 에이전트별 시스템 프롬프트 편집(고급), 기본 프롬프트로 복원 |
| 출력 | 출력 언어, 출력 폴더, 내보내기 형식(.md/.json), 실행 기록 보관 개수 |

## 14. 빌더에게 맡기는 것

- 각 프롬프트의 구체 문구, plan.md 템플릿의 세부 디자인
- 이슈 "유사도" 판정 방식(간단한 정규화 문자열 비교로 시작)
- 토큰 예산 기본값(사용량 측정 후 조정)
