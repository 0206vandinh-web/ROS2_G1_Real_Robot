"""Persistent SYNTHETIC map version registry. Never import into physical Nav2."""
import sqlite3,json
from contextlib import closing
from pathlib import Path
from .core import Fault

class MapStore:
    def __init__(self,path,mode):
        if mode not in ('mock','offline'):raise ValueError('synthetic registry only')
        self.path=str(path);self.mode=mode;Path(path).parent.mkdir(parents=True,exist_ok=True)
        with closing(sqlite3.connect(self.path)) as db, db:db.execute('CREATE TABLE IF NOT EXISTS maps(mode TEXT, map_id TEXT, version TEXT, data TEXT NOT NULL, PRIMARY KEY(mode,map_id,version))')
    def load_all(self):
        with closing(sqlite3.connect(self.path)) as db:
            result={(m,v):json.loads(data) for m,v,data in db.execute('SELECT map_id,version,data FROM maps WHERE mode=?',(self.mode,))}
        if any(x.get('synthetic') is not True for x in result.values()):raise RuntimeError('Non-synthetic entry refused')
        return result
    def save(self,m):
        if m.get('synthetic') is not True:raise ValueError('Non-synthetic entry refused')
        try:
            with closing(sqlite3.connect(self.path)) as db, db:db.execute('INSERT INTO maps VALUES (?,?,?,?)',(self.mode,m['map_id'],m['map_version'],json.dumps(m,allow_nan=False)))
        except sqlite3.IntegrityError:raise Fault('ID_CONFLICT','Map version immutable')
