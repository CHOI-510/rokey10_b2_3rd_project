"""ManipTask ↔ arm_cmd/arm_result 번역 규칙 (ROS 없이 시험 가능)."""

CODES = ('OK', 'NOT_FOUND', 'TABLE_FULL', 'NO_ITEMS', 'UNSUPPORTED', 'FAILED', 'CANCELED')


def arm_command(cid: str, skill: str, item: str, location: str) -> str:
    """빈 칸은 '-' 로 채워 공백 구분 형식을 유지한다."""
    return f'{cid} {skill} {item or "-"} {location or "-"}'


def parse_result(text: str):
    """"ok [a,b]" → (True, 'OK', ['a','b'], '') · "fail CODE msg" → (False, CODE, [], msg)."""
    word, _, rest = text.strip().partition(' ')
    if word == 'ok':
        return True, 'OK', [i for i in rest.split(',') if i], ''
    if word == 'fail':
        code, _, msg = rest.partition(' ')
        return False, (code if code in CODES else 'FAILED'), [], (msg if code in CODES else rest)
    return False, 'FAILED', [], text


def forced_code(spec: str, skill: str):
    """"a=X,b=Y" 에서 skill 의 강제 코드 · 없으면 None."""
    for part in (spec or '').split(','):
        k, _, v = part.partition('=')
        if k.strip() == skill and v.strip():
            return v.strip()
    return None
