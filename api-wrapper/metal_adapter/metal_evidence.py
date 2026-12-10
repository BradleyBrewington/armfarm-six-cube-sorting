"""Timestamped JPEG sequences and telemetry on the Pi CLOCK_MONOTONIC timeline.
Frames are timestamped at receipt, NOT sensor exposure. Request/receipt bounds
are retained because network/buffer latency prevents exact exposure alignment.
SQLite WAL + FULL synchronous commits keep completed records crash recoverable.
"""
import json, sqlite3, threading, time, shutil
from contextlib import closing
from pathlib import Path
from urllib.request import build_opener, ProxyHandler

class Evidence:
    def __init__(self,root,boot,stack=None):
        self.root=root;self.boot=boot;self.path=root/(boot+'.sqlite3')
        self.lock=threading.RLock();self.latest={};self.status={}
        self.stop_event=threading.Event();self.capture_threads=[]
        self.db=sqlite3.connect(self.path,check_same_thread=False)
        self.db.execute('PRAGMA journal_mode=WAL');self.db.execute('PRAGMA synchronous=FULL')
        self.db.executescript('''CREATE TABLE IF NOT EXISTS metadata(key TEXT PRIMARY KEY,value TEXT);
CREATE TABLE IF NOT EXISTS frames(id INTEGER PRIMARY KEY,camera TEXT,request_monotonic_s REAL,receive_monotonic_s REAL,receive_unix_s REAL,jpeg BLOB);
CREATE INDEX IF NOT EXISTS frames_time ON frames(camera,receive_monotonic_s);
CREATE TABLE IF NOT EXISTS telemetry(monotonic_s REAL PRIMARY KEY,unix_s REAL,data_json TEXT);
CREATE TABLE IF NOT EXISTS events(monotonic_s REAL,unix_s REAL,camera TEXT,description TEXT);''')
        self.db.execute('INSERT OR REPLACE INTO metadata VALUES (?,?)',('format',json.dumps(dict(schema_version=1,boot_id=boot,clock='Python time.monotonic seconds on this boot',video_format='JPEG frame sequence',timestamp_basis='HTTP receipt, not sensor exposure',target_frames_per_second=5))))
        if stack is not None:
            self.db.execute('INSERT OR IGNORE INTO metadata VALUES (?,?)',('stack',json.dumps(stack)))
        self.db.commit()
    def telemetry(self,row):
        with self.lock:
            if self.stop_event.is_set():return
            self.db.execute('INSERT OR REPLACE INTO telemetry VALUES (?,?,?)',(row['sample_monotonic_time_second'],row['sample_unix_time_second'],json.dumps(row)))
            self.db.commit()
    def start(self,cameras):
        for camera in cameras:
            url=camera['url'].rstrip('/')+camera['frame_path']
            thread=threading.Thread(target=self.capture,args=(camera['id'],url),daemon=True)
            self.capture_threads.append(thread)
            thread.start()
    def stop(self):
        self.stop_event.set()
        for thread in self.capture_threads:thread.join(timeout=4)
        with self.lock:self.db.close()
    def capture(self,camera,url):
        opener=build_opener(ProxyHandler({}));previous_error=None
        while not self.stop_event.is_set():
            start=time.monotonic()
            try:
                if shutil.disk_usage(self.root).free<1024**3:raise RuntimeError('Recording stopped: less than 1 GiB free; existing evidence retained')
                with opener.open(url,timeout=3) as response:data=response.read(8*1024*1024)
                end=time.monotonic();wall=time.time()
                if not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):raise ValueError('Incomplete or non-JPEG frame')
                with self.lock:
                    if self.stop_event.is_set():return
                    self.db.execute('INSERT INTO frames(camera,request_monotonic_s,receive_monotonic_s,receive_unix_s,jpeg) VALUES (?,?,?,?,?)',(camera,start,end,wall,data));self.db.commit()
                    self.latest[camera]=(end,data)
                    self.status[camera]=dict(recording=True,last_frame_unix_s=wall,request_duration_s=end-start)
                previous_error=None
            except Exception as exc:
                error=str(exc)
                with self.lock:
                    if self.stop_event.is_set():return
                    self.status[camera]=dict(recording=False,error=error)
                    if error!=previous_error:
                        try:self.db.execute('INSERT INTO events VALUES (?,?,?,?)',(time.monotonic(),time.time(),camera,error));self.db.commit()
                        except sqlite3.Error:pass
                previous_error=error
                self.stop_event.wait(1)
            self.stop_event.wait(max(0,.2-(time.monotonic()-start)))

def read_evidence(root,session,at=None,camera=None):
    path=root/(session+'.sqlite3')
    if not path.is_file():return None
    with closing(sqlite3.connect(path.as_uri()+'?mode=ro',uri=True)) as db:
        if at is None:
            bounds=db.execute('SELECT MIN(t),MAX(t) FROM (SELECT receive_monotonic_s t FROM frames UNION ALL SELECT monotonic_s t FROM telemetry)').fetchone()
            counts=dict(db.execute('SELECT camera,COUNT(*) FROM frames GROUP BY camera').fetchall())
            row=db.execute("SELECT value FROM metadata WHERE key='stack'").fetchone()
            stack=json.loads(row[0]) if row else {}
            cameras={c['id']:c for c in stack.get('cameras',[])}
            for key in counts:cameras.setdefault(key,dict(id=key,name=key))
            return dict(start=bounds[0],end=bounds[1],frames=counts,cameras=list(cameras.values()),
                        arm=stack.get('arm'),joints=stack.get('joints'),
                        timestamp_basis='HTTP receipt; exposure time unavailable')
        if camera:
            row=db.execute('SELECT receive_monotonic_s,jpeg FROM frames WHERE camera=? AND receive_monotonic_s<=? ORDER BY receive_monotonic_s DESC LIMIT 1',(camera,at)).fetchone()
            return row if row and at-row[0]<=1 else None
        row=db.execute('SELECT monotonic_s,data_json FROM telemetry WHERE monotonic_s<=? ORDER BY monotonic_s DESC LIMIT 1',(at,)).fetchone()
        return dict(sample_time=row[0],data=json.loads(row[1]),stale=at-row[0]>1.5) if row else dict(data={},stale=True)
