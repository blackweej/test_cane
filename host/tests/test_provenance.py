"""결과 출처 기록(cane_log.provenance): 레지스트리 버전·해시와 커밋이 결과 폴더에 남는다."""
import json

from cane_log.params import REGISTRY_SHA256, REGISTRY_VERSION
from cane_log.provenance import FILE_NAME, write_provenance


def test_writes_registry_and_commit(tmp_path):
    path = write_provenance(tmp_path, "ref.walk", {"out": tmp_path, "seeds": 3})
    doc = json.loads(path.read_text(encoding="utf-8"))["ref.walk"]
    assert path.name == FILE_NAME
    assert doc["registry_version"] == REGISTRY_VERSION and doc["registry_sha256"] == REGISTRY_SHA256
    assert doc["args"] == {"out": str(tmp_path), "seeds": 3}
    assert "git_commit" in doc and "git_dirty" in doc and doc["created_utc"]


def test_stages_in_one_folder_are_kept(tmp_path):
    write_provenance(tmp_path, "ref.diag_v3", {"stage": "alpha"}, name="ref.diag_v3:alpha")
    write_provenance(tmp_path, "ref.diag_v3", {"stage": "b"}, name="ref.diag_v3:b")
    doc = json.loads((tmp_path / FILE_NAME).read_text(encoding="utf-8"))
    assert set(doc) == {"ref.diag_v3:alpha", "ref.diag_v3:b"}
