"""Gravacao duravel fora do ciclo de controle, com fila limitada e falha visivel."""
import json
import os
import queue
import threading


class EventLog:
    def __init__(self, path, writer=None):
        self.path = path
        self.writer = writer
        self.queue = queue.Queue(maxsize=64)
        self.error = None
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name='ir-log-writer')
        self.thread.start()
        if not self.ready.wait(1):
            self.queue.put_nowait(None)
            raise RuntimeError('Log nao abriu em 1 segundo; armamento cancelado')
        self.check()

    def check(self):
        if self.error is not None:
            raise RuntimeError('Falha de log: '+str(self.error))

    def send(self, record):
        self.check()
        try: self.queue.put_nowait(record)
        except queue.Full: raise RuntimeError('Fila de log cheia; parar movimento') from None

    def _write(self, file, record):
        file.write(json.dumps(record)+'\n')
        file.flush()
        os.fsync(file.fileno())

    def _run(self):
        try:
            if self.writer is None:
                with self.path.open('a',encoding='utf-8') as file:
                    self.ready.set()
                    self._drain(lambda record:self._write(file,record))
            else:
                self.ready.set()
                self._drain(self.writer)
        except Exception as exc:
            self.error = exc
            self.ready.set()

    def _drain(self, write):
        while True:
            record = self.queue.get()
            if record is None:return
            write(record)

    def close(self):
        self.check()
        try:self.queue.put_nowait(None)
        except queue.Full:raise RuntimeError('Log final pendente: fila cheia') from None
        self.thread.join(2)
        self.check()
        if self.thread.is_alive():raise RuntimeError('Log final pendente: armazenamento sem resposta')
