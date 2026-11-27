"""음성·LLM 공통 설정: API 키 로드, 기본 모델, 물건 목록."""
import os

from dotenv import load_dotenv

# 기본 모델 (ROS 파라미터 / CLI 인자로 바꿀 수 있음)
# 현재 API 프로젝트는 gpt-4o-mini-transcribe 접근 권한이 없음(403) → whisper-1 사용.
# 권한이 생기면 "gpt-4o-mini-transcribe" 로 바꿔 비교한다.
DEFAULT_STT_MODEL = "whisper-1"
DEFAULT_LLM_MODEL = "gpt-4o"

# 적재 물건 4종 (확정: docs/결정사항.md, 2026-11-27 공통). 이름은 DB Product.product_name 과 같게 쓴다
DEFAULT_ITEM_NAMES = ["빼빼로", "오레오", "몽쉘", "마이쮸"]

# TTS 엔진: "console"(로그만) / "openai"(미검증). tts.py 참고
DEFAULT_TTS_BACKEND = "console"

# 되묻기 최대 횟수 N (제안)
MAX_CLARIFY = 2

# 응답 문구 (docs/대화흐름.md). TTS 와 UI 에 같은 문장을 쓴다.
RESPONSES = {
    "wake": "네, 말씀하세요.",
    "start": "시작하겠습니다.",
    "not_order": "포장할 물건이나 '포장 진행해 줘'라고 말씀해 주세요.",
    "no_speech": "말씀이 없어서 대기할게요. 다시 '헬로 로키'라고 불러 주세요.",
    "clarify_over": "요청을 이해하지 못했어요. 다시 '헬로 로키'라고 불러 주세요.",
    "error": "음성 처리 중 문제가 생겼어요. 잠시 후 다시 불러 주세요.",
    "stop": "정지 명령을 받았습니다.",
    "cancel": "취소 명령을 받았습니다.",
}


def _candidate_env_paths():
    here = os.path.dirname(os.path.abspath(__file__))
    # 소스 트리에서 직접 실행할 때: <pkg>/resource/.env
    yield os.path.join(here, "..", "resource", ".env")
    # colcon 설치 후: share/voice_processing/resource/.env
    try:
        from ament_index_python.packages import get_package_share_directory

        yield os.path.join(
            get_package_share_directory("voice_processing"), "resource", ".env"
        )
    except Exception:
        pass


def load_api_key():
    """OPENAI_API_KEY 환경변수 → resource/.env 순서로 찾는다."""
    if os.getenv("OPENAI_API_KEY"):
        return os.getenv("OPENAI_API_KEY")
    for path in _candidate_env_paths():
        if os.path.isfile(path):
            load_dotenv(dotenv_path=path)
            if os.getenv("OPENAI_API_KEY"):
                return os.getenv("OPENAI_API_KEY")
    raise RuntimeError(
        "OPENAI_API_KEY 를 찾지 못했습니다. 환경변수나 resource/.env 에 넣어 주세요."
    )
