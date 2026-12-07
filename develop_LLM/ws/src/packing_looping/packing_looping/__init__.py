"""packing_looping: 새 구조(docs/설계/새구조.html) 골격.

층 (위 → 아래, 하향식):
    conductor.py  작업 지휘 상태기계. 이벤트만 받고 이벤트만 낸다.
    monitor.py    감시 루프 (주기). 인지 → 상황판단 → 모드 명령(상태 + TTL) · 판정 변화(이벤트)
    judge.py      상황판단 규칙 (순수 함수 + 히스테리시스)
    gate.py       동작 쪽 모드 게이트: 만료 · 계획 버전 검사 (데드맨)
    workers.py    포트(인지 · 계획 · 동작 · 기록)를 버스에 잇는 얇은 어댑터
    ports.py      모듈 경계 (Protocol). 실제 구현은 나중에 끼운다
    bus.py        이벤트 버스. InProcBus = 동기 · 재현 가능 (시뮬 · 시험)
    contracts.py  메시지 · 상태 · 모드 정의 (모든 층이 공유하는 계약)
"""
