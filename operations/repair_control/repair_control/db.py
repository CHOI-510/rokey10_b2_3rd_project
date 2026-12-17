"""호환 경로. 저장소 구현은 repair_database에 있다."""
from repair_database.db import SCHEMA, RepairDB, default_path

__all__ = ['SCHEMA', 'RepairDB', 'default_path']
