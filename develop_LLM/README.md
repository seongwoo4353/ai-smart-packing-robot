# 팀 작업 폴더 사용법

음성 기반 협동로봇 포장 시스템 팀 프로젝트의 공용 저장소입니다.
누가 어떤 AI를 쓰든 **같은 맥락에서 이어서 작업**하고, **각자 한 일을 history로 남기는 것**이 목적입니다.

**git 사용법(저장소 만들기 · 브랜치 · 작업 순서)은 `docs/규약/git-workflow.html`을 브라우저로 열어 보세요.**

| 문서 | 내용 |
|---|---|
| `docs/설계/결정사항.md` | 팀 확정 내용 (최우선) |
| `docs/흐름도/Phase별_흐름도.md` | Phase 1 ~ 4 개발 단계 · 흐름도 · 통신 방식 · 상자 규격 |
| `docs/규약/인터페이스.md` | 파트 간 데이터 형식 (제안) |
| `docs/흐름도/초기_흐름도.md` | 초기 설계안 |

## 처음 한 번

```bash
git clone <저장소 주소>
cd <저장소 폴더>
git checkout develop
chmod +x tools/*.sh
```

## 매 작업 순서

```bash
git checkout develop && git pull origin develop    # 1. 최신 기록 받기
git checkout -b 사용자명_기능명                     # 2. 작업 브랜치
```

3. AI로 작업합니다.

| 쓰는 AI | 방법 |
|---|---|
| Claude Code | 저장소 폴더에서 실행 (`CLAUDE.md`가 자동으로 `프롬프트.md`를 따르게 함) |
| Codex CLI 등 `AGENTS.md`를 읽는 도구 | 저장소 폴더에서 실행 |
| Gemini CLI | 저장소 폴더에서 실행 (`GEMINI.md` 자동 적용) |
| 웹 채팅 (ChatGPT, Claude.ai, Gemini 웹 등) | `tools/컨텍스트_합치기.sh` 실행 → `_전체컨텍스트.md`를 첨부하거나 붙여 넣기 |

   AI가 현황과 전체 흐름도를 보여주고 **"맡은 파트가 무엇인가요?"**라고 묻습니다.
   작업이 끝나면 **"기록해줘"**라고 하면 history 파일을 만들고 커밋 명령어를 알려줍니다.

```bash
git add .                                          # 4. 작업물 + history 같이
git commit -m "object-detect: YOLO seg 모델 비교"
git push origin 사용자명_기능명
```

5. GitHub에서 `사용자명_기능명` → `develop` PR 생성, 팀원 확인 후 병합. **병합돼야 다른 팀원 AI가 기록을 봅니다.**

## 코드 빌드 (ROS 2)

코드는 저장소 안 `ws/src/<패키지명>/`에 둡니다. 빌드는 사람이 직접 합니다 (AI는 명령만 안내).

```bash
cd ws
colcon build --packages-select <패키지명>
source install/setup.bash
```

API 키는 `ws/src/<패키지>/resource/.env`에 각자 넣습니다. (`.gitignore`가 막아서 git에 올라가지 않음)

## history 직접 만들기

```bash
tools/새기록.sh 인지 객체인식모델선정
# → history/history_인지/2026-11-26_1430_객체인식모델선정.md
```

파트 이름: `공통` `음성LLM` `인지` `DB온톨로지` `계획` `제어` `통합` `UI`

## 규칙 요약
- 브랜치: `사용자명_기능명` / 커밋: `기능명: 설명` / history: `작업일자_시각_기능.md`
- 팀 결정이 바뀌면: `history_공통`에 기록 + `docs/설계/결정사항.md` 갱신
- 인터페이스가 바뀌면: `docs/규약/인터페이스.md` 갱신 + `history_통합`에 기록
- 코드는 `ws/src/`에서 개발, `colcon build` · 커밋은 사람이 직접
- 다른 파트 history는 읽기만 하기
- `main` · `develop` 직접 push, `git push --force` 금지
