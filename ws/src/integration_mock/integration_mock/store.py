"""가짜 DB: 컬렉션별 JSON 파일 (MongoDB 대신). ROS 없이 테스트 가능.

저장 위치: <out_dir>/<컬렉션>.json  (기본 ~/.ros/integration_mock_db)
컬렉션 이름은 MongoDB 실제 스키마와 같게: Order, PackingResult, ProductInstance
"""
import json
import os
import threading


class JsonStore:
    def __init__(self, out_dir):
        self.out_dir = os.path.expanduser(out_dir)
        os.makedirs(self.out_dir, exist_ok=True)
        self._lock = threading.Lock()

    def _path(self, coll):
        return os.path.join(self.out_dir, f"{coll}.json")

    def all(self, coll):
        p = self._path(coll)
        if not os.path.isfile(p):
            return []
        with open(p, encoding="utf-8") as f:
            return json.load(f)

    def _write(self, coll, docs):
        tmp = self._path(coll) + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(docs, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self._path(coll))

    def upsert(self, coll, key, doc):
        """key 값이 같은 문서가 있으면 필드를 덮어쓰고(None 인 값은 기존 값 유지), 없으면 새로 넣는다.
        반환: "inserted" | "updated"."""
        with self._lock:
            docs = self.all(coll)
            for d in docs:
                if d.get(key) == doc.get(key):
                    d.update({k: v for k, v in doc.items() if v is not None})
                    self._write(coll, docs)
                    return "updated"
            docs.append(doc)
            self._write(coll, docs)
            return "inserted"

