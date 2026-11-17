"""YAML 로더: YAML 1.1의 on/off/yes/no를 불리언으로 바꾸지 않는다.

PyYAML의 SafeLoader는 YAML 1.1 규칙이라 `{on: 80, off: 120}`을 `{True: 80, False: 120}`으로 읽는다.
레지스트리의 VIB.MIN.on/off, PWR.KEEPALIVE.on이 그렇게 깨지면 정적 단언 `VIB.MIN.off >= VIB.STOP`이
키를 찾지 못한다(registry meta.codegen.yaml_keys). true/false만 불리언으로 인정한다.
"""
from __future__ import annotations

import re

import yaml


class StrictBoolLoader(yaml.SafeLoader):
    pass


StrictBoolLoader.yaml_implicit_resolvers = {
    first: [(tag, rx) for tag, rx in resolvers if tag != "tag:yaml.org,2002:bool"]
    for first, resolvers in yaml.SafeLoader.yaml_implicit_resolvers.items()
}
StrictBoolLoader.add_implicit_resolver(
    "tag:yaml.org,2002:bool",
    re.compile(r"^(?:true|True|TRUE|false|False|FALSE)$"),
    list("tTfF"),
)


def load_text(text: str):
    return yaml.load(text, Loader=StrictBoolLoader)


def load_file(path) -> object:
    with open(path, encoding="utf-8") as f:
        return load_text(f.read())
