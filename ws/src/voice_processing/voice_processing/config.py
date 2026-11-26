"""음성·LLM 공통 설정: API 키 로드, 기본 모델, 물건 목록."""
import os

from dotenv import load_dotenv

# 기본 모델 (ROS 파라미터 / CLI 인자로 바꿀 수 있음)
# 현재 API 프로젝트는 gpt-4o-mini-transcribe 접근 권한이 없음(403) → whisper-1 사용.
# 권한이 생기면 "gpt-4o-mini-transcribe" 로 바꿔 비교한다.
DEFAULT_STT_MODEL = "whisper-1"
DEFAULT_LLM_MODEL = "gpt-4o"

# 적재 물건은 아직 미정 (docs/결정사항.md). 예시 후보만 둔다.
DEFAULT_ITEM_NAMES = ["계란", "우유"]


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
