"""Diario MASTER assincrono e duravel, sem I/O de disco no ciclo de controle."""
from datetime import datetime
from pathlib import Path
import threading,time,uuid
from _log_assincrono_ir import EventLog

class RegistroMaster:
    def __init__(self,pasta):
        pasta=Path(pasta);pasta.mkdir(parents=True,exist_ok=True)
        self.sessao_id=uuid.uuid4().hex
        self.path=pasta/(datetime.now().strftime('%Y%m%d_%H%M%S_')+self.sessao_id[:8]+'.jsonl')
        self.log=EventLog(self.path)
        self.lock=threading.Lock();self.seq=0;self.closed=False
    def check(self):
        self.log.check()
        if self.closed:raise RuntimeError('Log da sessao ja encerrado')
    def send(self,evento,**dados):
        with self.lock:
            self.check();self.seq+=1
            self.log.send(dict(sessao_id=self.sessao_id,sequencia=self.seq,
                data=datetime.now().astimezone().isoformat(),monotonic=time.monotonic(),evento=evento,**dados))
    def close(self):
        with self.lock:
            if self.closed:return
            try:self.log.close()
            finally:self.closed=True
