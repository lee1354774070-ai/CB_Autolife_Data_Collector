"""Run as a script. Linux integration uses installed upload-raw with fake COS."""
import os,sys,json,time,runpy,tempfile,tarfile,io,hashlib,logging
from pathlib import Path
from types import SimpleNamespace
PYFILE=Path(__file__).resolve().parent/'test-live'
if not __debug__:raise SystemExit('Assertions required')
u=runpy.run_path(str(PYFILE))
B=u['Batch']
def fixture(d,size=4340000):
    ds=d/'dataset'
    def put(path,val):
        f=ds/path;f.parent.mkdir(parents=True,exist_ok=True)
        f.write_bytes(val if isinstance(val,bytes) else json.dumps(val).encode())
    cams=['observation.images.'+v for v in ['hand_left','hand_right','rgbd_head_color','rgbd_head_depth']]
    info=dict(total_frames=2,total_episodes=1,features={k:dict(dtype='video') for k in cams})
    info['features']['action']=dict(dtype='float32',shape=[35])
    put('meta/info.json',info)
    for name in ['meta/collector_schema.json','meta/tasks.parquet','meta/stats.json','meta/episodes/chunk-000/file-000.parquet','data/chunk-000/file-000.parquet']:
        put(name,b'{}')
    for a in ['left','right','head']:put('first_frame/%s_frame/%s_episode_00000.png'%(a,a),b'example')
    for j,k in enumerate(cams):put('videos/'+k+'/chunk-000/file-000.mp4',os.urandom(size) if j==0 else b'synthetic')
    save=dict(event='episode_saved',job_id='probe',episode_index=0,frames=2,success=True,wall_time=time.time())
    put('annotations/background/probe.json',save)
    frames=[dict(event='frame',episode_index=0,anchor_stamp_sec=time.time()+j/30,sync_deltas_ms={'image:hand_right':8,'image:rgbd_head_color':2,'image:rgbd_head_depth':2}) for j in range(2)]
    log=ds/'sync_log.jsonl'
    log.write_text(''.join(json.dumps(x)+'\n' for x in frames))
    assert not u['confirmed'](d,0)
    with log.open('a') as fp:print(json.dumps(save),file=fp)
    assert u['confirmed'](d,0)
def seal(d):
    ds=d/'dataset'
    (ds/'meta/collection_seal.json').write_text(json.dumps(dict(total_episodes=1,wall_time=time.time())))
    with (ds/'sync_log.jsonl').open('a') as fp:print(json.dumps(dict(event='quit_requested',reason='command:quit',wall_time=time.time())),file=fp)
class Fake:
    def __init__(self):self.parts={};self.objects={};self.n=0
    def head(self,k):
        if k in self.objects:
            data=self.objects[k]
            return {'Content-Length':len(data),'x-cos-hash-crc64ecma':u['crc'](data,len(data),0)}
    def create_multipart_upload(self,**kw):return {'UploadId':'x'}
    def list_parts(self,**kw):return {'Part':[dict(PartNumber=k,Size=len(data),ETag=hashlib.md5(data).hexdigest()) for k,data in self.parts.items()]}
    def upload_part(self,PartNumber,Body,**kw):
        self.n+=1
        self.parts[PartNumber]=b''.join(iter(lambda:Body.read(8192),b''))
        return {'ETag':hashlib.md5(self.parts[PartNumber]).hexdigest()}
    def complete_multipart_upload(self,Key,**kw):self.objects[Key]=b''.join(self.parts.values())
    def put_object(self,Key,Body,**kw):self.objects[Key]=Body
    def get_object(self,Key,**kw):return dict(Body=SimpleNamespace(get_raw_stream=lambda:io.BytesIO(self.objects[Key])))
import fcntl
from unittest.mock import patch
import socket
real_host=socket.gethostname()
with patch('socket.gethostname',return_value='autolife-robot-347'):
    m=runpy.run_path(str(PYFILE.with_name('afterq366.py')))
assert m['valid']('test_347_trial') and not m['valid']('test_366_trial')
assert not m['robot_id']('laptop-347') and m['unit']('abc').startswith('afterq347-')
assert m['sha'](PYFILE)==m['PILOT']
rid=m['robot_id'](real_host) or '347'
with patch('socket.gethostname',return_value='robot-'+rid):
    m=runpy.run_path(str(PYFILE.with_name('afterq366.py')))
prefix=f'ZJZ/robots/{rid}/raw_data/'
if sys.platform!='linux':
    # macOS has no /proc/locks. Test contention on the fixture lock directly.
    def fixture_busy(root):
        return any(not m['no_writer'](p.parent) for p in root.glob('*/.official_session.lock'))
    m['collecting']=m['ship'].__globals__['collecting']=fixture_busy
def reject(fn,*args):
    try:fn(*args)
    except m['Problem']:return
    raise AssertionError('missing rejection')
class CheckCloud(Fake):
    def upload_part(self,PartNumber,Body,**kw):
        if isinstance(Body,bytes):Body=io.BytesIO(Body)
        return super().upload_part(PartNumber,Body,**kw)
    def head_object(self,Key,**kw):return self.head(Key)
def connect():pass
def checks(tmp):
    global c
    expiry=time.time()+3600
    root=tmp/'collector_data';root.mkdir()
    cache=tmp/'tmpcache';cache.mkdir()
    for n in ['../test_366_x','test_366_/x','hotel_scene_dataset_invalid','hotel_scene_dataset_261225_w/1']:
        assert not m['valid'](n)
    for name in [f'test_{rid}_trial','hotel_scene_dataset_'+time.strftime('%y%m%d')+'_sample']:
        c=CheckCloud()
        d=root/name;job=tmp/name;job.mkdir()
        m['fresh'](name,job,root);armed=m['read'](job/'armed.json')['at']
        assert not m['ready'](d,u,armed)
        fixture(d,4300000)
        reject(m['fresh'],name,tmp,root)
        assert not m['ready'](d,u,armed)
        lf=d/'.official_session.lock';lf.touch()
        with lf.open('rb') as held:
            fcntl.flock(held,fcntl.LOCK_EX)
            assert m["collecting"](root)
            seal(d)
            assert not m['ready'](d,u,armed)
        assert not m["collecting"](root)
        assert m['ready'](d,u,armed)
        reject(m['ready'],d,u,time.time()+5)
        sealfile=d/'dataset/meta/collection_seal.json'
        seal_data=sealfile.read_bytes();sealfile.unlink()
        reject(m['ready'],d,u,armed)
        sealfile.write_bytes(seal_data)
        with m['lock'](job):reject(m['lock'],job)
        if sys.platform=='linux':
            engine=u['getengine'](rid)
            gl=engine['connect'].__globals__
            gl.update(ROOT=root,cache=cache,c=c,alt=c,head=c.head)
            engine.update(ROOT=root,cache=cache,head=c.head)
        else:
            if name.startswith('hotel'):continue
            engine=dict(BUCKET='fake',PREFIX=prefix,head=c.head,connect=connect,cache=cache,inspect=lambda d:dict(name=name,n=1,frames=2,bytes=2,stamp='v'))
        with (cache/'upload.lock').open('a') as held:
            fcntl.flock(held,fcntl.LOCK_EX)
            try:m['ship'](job,d,u,engine)
            except BlockingIOError:pass
            else:raise AssertionError('lock collision')
        assert not c.objects
        m['ship'](job,d,u,engine)
        original=c.n
        assert original>0 and len(c.objects)==2
        m['ship'](job,d,u,engine)
        assert c.n==original
        reject(m['freeze'],job,dict(stamp='changed'))
        (job/'STOP').touch();reject(m['paused'],job)
        print('OK',name,'new only, locks, Q, seal, duplicate, source change, stop')
    print('PASS')
with tempfile.TemporaryDirectory() as tmp:checks(Path(tmp))
from unittest.mock import patch
with tempfile.TemporaryDirectory() as tmp:
    dis=Path(tmp)/f'test_{rid}_proof_deadbeef';dis.mkdir()
    c=CheckCloud()
    env=dict(connect=connect,head=c.head,BUCKET='fake',PREFIX=prefix)
    with patch('time.sleep',lambda n:None):
        m['smoke'](dis,u,env)
    assert all(k.startswith(prefix) for k in c.objects)
    assert c.n==4 and m['read'](dis/'verified.json')['size']==3146752
    print('OK simulated proof / size / CRC64 / receipt')
with patch.dict(os.environ, {'SSH_CONNECTION':'test'}):
    reject(m['worker'],'test_366_dummy',Path('/'))
print('OK reject attached session')
if sys.platform=='linux':
    from unittest.mock import Mock
    eng=u['getengine'](rid)
    g=eng['connect'].__globals__
    now=[time.time()]
    start=now[0]
    calls=[]
    def grant():
        calls.append(now[0]-start)
        if len(calls) in (1,3,4):raise RuntimeError('temporary network failure')
        return dict(id='mock',key='mock',token='mock',expires=now[0]+21600)
    def delay(n):
        now[0]+=36000 if n==1 else n
    def transfer(job,d,t,engine):
        client=g['c']
        if len(calls)==5:client.head_object();return
        client.head_object()
        assert len(calls)==2
        now[0]+=21000
        client.head_object()
        assert len(calls)==3
        now[0]+=700
        client.head_object()
    with tempfile.TemporaryDirectory() as tmp:
        job=Path(tmp)
        m['put'](job/'armed.json',dict(at=start))
        w=m['worker'].__globals__
        mocksdk=SimpleNamespace(CosConfig=Mock(),CosS3Client=Mock())
        with patch.dict(sys.modules,qcloud_cos=mocksdk),patch.dict(os.environ,INVOCATION_ID='mock',SSH_CONNECTION=''),patch.dict(w,manager=lambda:None,tools=lambda:(u,eng),collecting=lambda root:False,ready=lambda *a:now[0]-start>=36000,ship=transfer),patch.dict(g,request_grant=grant,ROOT=job),patch.dict(eng,ROOT=job),patch('time.time',lambda:now[0]),patch('time.sleep',delay):
            m['worker']('test_366_day',job)
            assert calls[0]==36000 and len(calls)==5,calls
            print('PASS 10h recording, offline at Q, renewal outage, expired, regrant',calls)
