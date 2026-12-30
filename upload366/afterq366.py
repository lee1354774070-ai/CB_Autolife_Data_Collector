#!/usr/bin/python3 -IBu
"""One explicitly selected new batch on the local robot. Never runs or changes the collector."""
import os,sys,subprocess as sp,hashlib,json,runpy,time,socket,fcntl,logging,sysconfig
from pathlib import Path
import re,secrets,tarfile
os.umask(0o077)
logging.disable(logging.CRITICAL)
HOME=Path.home()
SELF=Path(__file__).resolve()
def robot_id(host):
    match=re.fullmatch(r'(?:autolife-robot-|robot-)?([0-9]{3,10})',host)
    return match[1] if match else ''
RID=robot_id(socket.gethostname())
TEST_PREFIX=f'test_{RID}_'
STATE=HOME/'Documents'/f'afterq{RID}-jobs'
PILOT='e73e538b932b1380d1e8ef6ef111e85602041fa95e8f963092035bb60084aeb1'
UPLOAD='cbcba5cc142dc6d2475abe29d5f13b091a484049c09c35c8e1daf61f1bd62c4e'
class Problem(Exception):pass
def ensure(ok,msg):
    if not ok:raise Problem(msg)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
def put(p,v):
    tmp=p.with_name(p.name+'.'+secrets.token_hex(5))
    with tmp.open('x') as out:
        json.dump(v,out,ensure_ascii=False);out.flush();os.fsync(out.fileno())
    tmp.replace(p)
def init():
    ensure(__debug__ and os.getuid()!=0 and RID and os.getenv('ROBOT_ID',RID)==RID,'请核对主机编号与普通采集账号')
    ensure(not STATE.is_symlink(),'拒绝链接状态目录')
    STATE.mkdir(mode=0o700,parents=True,exist_ok=True)
    ensure(STATE.stat().st_uid==os.getuid() and STATE.stat().st_mode&0o077==0,'状态目录属主或权限不正确')
def valid(name):
    return bool(re.fullmatch(r'(?:'+TEST_PREFIX+r'[A-Za-z0-9_\-]{1,48}|hotel_scene_dataset_[0-9]{6}_[A-Za-z0-9_\-]{1,145})',name))
def unit(name):return f'afterq{RID}-'+hashlib.sha256(name.encode()).hexdigest()[:20]
def output(args):
    try:
        z=sp.run(args,stdin=sp.DEVNULL,capture_output=True,text=True,timeout=6)
        return z.stdout.strip() if z.returncode==0 else ''
    except (OSError,sp.TimeoutExpired):return ''
def manager():
    ensure(Path('/proc/1/comm').read_text().strip()=='systemd' and not Path('/.dockerenv').exists(),'当前是临时会话。请在机器人原生采集终端执行，不会退回 SSH 后台运行。')
    if output(['systemctl','--user','is-active','default.target'])=='active' and output(['loginctl','show-user',str(os.getuid()),'-p','Linger','--value'])=='yes':
        return '--user'
    # A transient system unit running under the same unprivileged UID is an
    # alternative on managed hosts. Never modify linger, SSH or boot settings.
    return '--system'
def tools():
    base=HOME/'robot_workspace/shared/raw-tools'
    pilot=SELF.with_name('test-live')
    ensure((base/'upload-raw').is_file(),'请先安装机器人直传工具')
    ensure(sha(pilot)==PILOT and sha(base/'upload-raw')==UPLOAD,'上传组件指纹变化，停止')
    t=runpy.run_path(str(pilot))
    return t,t['getengine'](RID)
def show(job):
    p=job/'status.json'
    if not p.exists():print('尚无任务状态');return
    s=read(p)
    print(job.name,s['state'],time.strftime('%F %T',time.localtime(s['at'])),s.get('detail',''))
    if (job/'verified.json').exists():
        r=read(job/'verified.json')
        print('已校验',r.get('n',0),'条',r.get('frames',0),'帧',r['size'],'字节')
    elif (job/'progress.json').exists():
        r=read(job/'progress.json')
        print('最近进度',r['phase'],r.get('bytes') or 0,'字节')
    if s['state'] in ('接单','等待封口和退出','上传中','等待重试') and all(output(['systemctl',scope,'is-active',unit(job.name)])!='active' for scope in ('--user','--system')):
        print('当前会话查不到活动服务。请以最终回执为准。')
def mark(job,state,detail=''):
    put(job/'status.json',dict(state=state,detail=detail,at=time.time()))
def fresh(name,job,root):
    ensure(valid(name),'批次名不符合本机规则')
    ensure(not root.is_symlink() and root.is_dir() and not job.is_symlink(),'采集或任务目录异常')
    if (job/'armed.json').is_file():
        ensure(read(job/'armed.json')['name']==name,'任务名称不一致')
        return
    ensure(not (root/name).exists() and not (root/name).is_symlink(),'拒绝自动处理已有批次，请在开始新采集前接单')
    if name.startswith('hotel_'):
        ensure(not re.search(r'(^|_)test(_|$)',name,re.I),f'测试批次应使用 {TEST_PREFIX} 开头，避免进正式库')
        ensure(name.startswith('hotel_scene_dataset_'+time.strftime('%y%m%d')+'_'),'正式批次必须为当天新名称')
    put(job/'armed.json',dict(name=name,at=time.time()))
def no_writer(d):
    p=d/'.official_session.lock'
    if not p.exists():return False
    ensure(not p.is_symlink() and p.is_file(),'采集会话锁异常')
    with p.open('rb') as f:
        try:fcntl.flock(f,fcntl.LOCK_SH|fcntl.LOCK_NB)
        except BlockingIOError:return False
        return True
def ready(d,t,armed):
    if not d.is_dir():return False
    t['check_paths'](d,d/'dataset')
    done=t['closed'](d)
    if not done or not no_writer(d):return False
    seal=d/'dataset/meta/collection_seal.json'
    t['check_paths'](d,seal)
    ensure(seal.is_file(),'未封口。只接受已完成 F 并正常 Q 退出的批次')
    ensure(armed<=read(seal)['wall_time']<=done,'封口时间不属于本次采集')
    return True
def lock(job):
    f=(job/'worker.lock').open('a')
    try:fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise Problem('该批已有服务处理')
    return f
def freeze(job,rec):
    p=job/'frozen.json'
    if p.exists():ensure(read(p)==rec,'同批文件指纹有变化，拒绝二次发布')
    else:put(p,rec)
def paused(job):
    ensure(not (job/'STOP').exists(),'操作员已停止本批')
def formal_check(d,t,inspect):
    closed,check_paths,records=t['closed'],t['check_paths'],t['records']
    quit_time=closed(d)
    ensure(quit_time,'未看到 Q 正常退出')
    seal=d/'dataset/meta/collection_seal.json'
    check_paths(d,seal)
    ensure(seal.is_file(),'未封口，保留已传分片，不合并。下次先按 F，等封口成功后再按 Q')
    rec=inspect(d);s=read(seal)
    ensure(0<rec['n']==s['total_episodes'] and 0<s['wall_time']<=quit_time,'封口数量或时间异常')
    saved={}
    for x in records(d/'dataset/sync_log.jsonl'):
        if x['event']=='episode_saved':
            ensure(x.get('success',True) and x['episode_index'] not in saved,'落盘回执异常')
            saved[x['episode_index']]=x['frames']
    ensure(sorted(saved)==list(range(rec['n'])) and sum(saved.values())==rec['frames'],'实际保存条数或帧数不符')
    return rec

def collecting(root):
    # Observe locks without taking a competing lock during recorder startup.
    live={line.split()[5] for line in Path('/proc/locks').read_text().splitlines()
          if ' FLOCK ' in line and ' WRITE ' in line and '->' not in line}
    for path in root.glob('*/.official_session.lock'):
        try:st=path.lstat()
        except FileNotFoundError:continue
        if f'{os.major(st.st_dev):02x}:{os.minor(st.st_dev):02x}:{st.st_ino}' in live:return True
    return False

def ship(job,d,t,u):
    next_check=0
    def yield_to_collector():
        nonlocal next_check
        if time.monotonic()<next_check:return
        waiting=False
        while collecting(d.parent):
            if not waiting:mark(job,'等待采集结束')
            waiting=True
            paused(job)
            time.sleep(2)
        if waiting:mark(job,'上传中')
        next_check=time.monotonic()+1
    yield_to_collector()
    rec=t['final_check'](d,u['inspect']) if d.name.startswith(TEST_PREFIX) else formal_check(d,t,u['inspect'])
    freeze(job,rec)
    ensure(no_writer(d),'该批重新开始采集')
    u['cache'].mkdir(mode=0o700,exist_ok=True)
    with (u['cache']/'upload.lock').open('a') as f:
        try:fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise BlockingIOError('上传繁忙')
        paused(job)
        mark(job,'上传中',f"{rec['n']} 条，{rec['frames']} 帧")
        if d.name.startswith(TEST_PREFIX):
            # Same isolated archive and checks as the prior 366 trial.
            b=t['Batch'](d,job,u)
            baseguard=b.guard
            def guard():
                if time.monotonic()>=b.checked_at:
                    ensure(no_writer(d),'同批重新开采，上传暂停')
                yield_to_collector()
                baseguard()
            b.guard=guard
            b.finish()
        else:
            # Preserve the manual uploader's object name, manifest and resume cache.
            # One worker limits CPU and IO competition; do not change global collector settings.
            gl=u['upload'].__globals__
            orig=gl['put']
            def guarded(n,args,data):
                paused(job)
                ensure(no_writer(d),'同批重新开采，暂停传输')
                yield_to_collector()
                res=orig(n,args,data)
                t['progress'](job,'已确认分片 '+str(n),min(n*max(1,(rec['bytes']+8192*1048576-1)//(8192*1048576))*1048576,rec['bytes']))
                return res
            gl['put']=guarded
            oldcf=gl['cf']
            class Serial:
                @staticmethod
                def ThreadPoolExecutor(*args,**kw):return oldcf.ThreadPoolExecutor(1)
            gl['cf']=Serial
            try:r=u['upload'](rec)
            finally:gl['put']=orig;gl['cf']=oldcf
            u['verified'](r)
            key=r['key'][:-4]+'.json'
            raw=gl['c'].get_object(Bucket=u['BUCKET'],Key=key)['Body'].get_raw_stream()
            try:back=json.loads(raw.read(65536))
            finally:raw.close()
            ensure(back==r and r['stamp']==rec['stamp'],'回执内容不一致')
            put(job/'verified.json',r)
    mark(job,'已完成','COS 大小、CRC64、回执核对成功')
def smoke(job,t,u):
    # Real COS multipart on random bytes only, with no local dataset or controller.

    mark(job,'接单','独立传输验证，15 秒后上传合成分片。现在可退出这个终端。')
    time.sleep(15)
    paused(job)
    b=t['Batch'](Path(job.name),job,u)
    b.fast=True
    mark(job,'上传中','无采集数据')
    for i in range(3):
        h=tarfile.TarInfo('NOT_FOR_TRAINING/part-%d.bin'%i)
        h.size=1048576-512
        b.part(h.tobuf()+os.urandom(h.size))
        time.sleep(2)
    b.part(bytes(1024))
    ensure(b.inventory()==dict(enumerate(b.parts,1)) and not b.head(b.key),'测试分片不一致')
    r=dict(key=b.key,crc=b.crc,size=b.size,sha256=b.sha.hexdigest(),n=0,frames=0,test_only=True)
    b.c.complete_multipart_upload(**b.args,MultipartUpload={'Part':[dict(PartNumber=i,ETag='"'+tag+'"') for i,(_,tag) in enumerate(b.parts,1)]})
    b.verify(r)
    mark(job,'已完成','独立验证分片与 COS 回执通过')
def worker(name,job):
    ensure(os.environ.get('INVOCATION_ID') and not os.environ.get('SSH_CONNECTION'),'必须由独立服务启动')
    manager()
    ensure(os.getuid()==job.stat().st_uid and job.stat().st_mode&0o077==0,'任务目录权限错误')
    with lock(job):
        try:
            t,u=tools()
            if name.startswith(TEST_PREFIX+'proof_'):
                u['connect']()
                smoke(job,t,u);return
            armed=read(job/'armed.json')['at']
            d=u['ROOT']/name
            mark(job,'等待封口和退出','请在采集完成后按 F 确认封口，再按 Q')
            idle_since=time.monotonic()
            while True:
                paused(job)
                if ready(d,t,armed):break
                # Only bound abandoned launches, never a live recording.
                if time.monotonic()-idle_since>590 and (d/'.official_session.lock').exists() and not no_writer(d):
                    idle_since=time.monotonic()
                ensure(time.monotonic()-idle_since<600,'采集未启动或已退出，缺少有效退出回执')
                time.sleep(1)
            i=0
            while True:
                paused(job)
                try:
                    if not ready(d,t,armed):raise Problem('采集会话未退出')
                    # Retain the stock AutoCOS clients and their per-request renewal.
                    if collecting(d.parent):
                        mark(job,'等待采集结束')
                        time.sleep(2)
                        continue
                    mark(job,'申请上传授权')
                    try:u['connect']()
                    except SystemExit as exc:raise RuntimeError(str(exc)) from exc
                    ship(job,d,t,u)
                    return
                except BlockingIOError:
                    mark(job,'等待上传锁')
                    time.sleep(3)
                except (Problem,t['Reject'],AssertionError,ValueError):raise
                except Exception as e:
                    if i>=4 and not isinstance(e,(RuntimeError,OSError,TimeoutError)) and not type(e).__name__.startswith('Cos'):raise
                    if any(k in str(e) for k in ('拒绝覆盖','设备授权文件权限异常','主机身份校验失败','拒绝此设备')):raise
                    mark(job,'等待重试',type(e).__name__)
                    time.sleep((3,8,15,30,60,120,300)[min(i,6)])
                    i+=1
        except BaseException as e:
            mark(job,'停止',str(e) if isinstance(e,Problem) else type(e).__name__)
            raise
def launch(name,job):
    scope=manager()
    t,u=tools()
    if (job/'verified.json').exists():
        show(job);raise Problem("本批已上传，禁止重复接单")
    if not name.startswith(TEST_PREFIX+'proof_'):fresh(name,job,u['ROOT'])
    ensure(not (job/'STOP').exists(),'该批已停止，未重启')
    ensure(all(output(['systemctl',v,'is-active',unit(name)])!='active' for v in ('--system','--user')),'同名服务仍在运行')
    started=time.time()
    which=[scope] if scope=='--user' else [scope,'--no-ask-password','--uid='+str(os.getuid()),'--gid='+str(os.getgid()),'--setenv=HOME='+str(HOME)]
    args=['systemd-run',*which,'--quiet','--collect','--unit='+unit(name),
          '-p','RuntimeMaxSec=infinity','-p','UMask=0077','-p','Nice=16','-p','IOSchedulingClass=idle',
          '-p','NoNewPrivileges=true','-p','StandardInput=null','-p','StandardOutput=journal',
          '-p','UnsetEnvironment=SSH_CONNECTION SSH_CLIENT SSH_TTY SSH_AUTH_SOCK',
          '/usr/bin/python3','-IBu',str(SELF),'worker',name]
    ensure(sp.run(args,stdin=sp.DEVNULL,timeout=12).returncode==0,'本机服务未启动。请核对用户服务的 linger 或启动普通用户临时单元的权限。')
    for _ in range(240):
        if (job/'status.json').exists():
            s=read(job/'status.json')
            if s['at']>=started:
                show(job)
                ensure(s['state']!='停止','本机任务启动失败')
                return
        time.sleep(.25)
    raise Problem('未收到服务接单确认，请用 status 复核')
def main():
    init()
    mode=sys.argv[1] if len(sys.argv)>1 else 'check'
    if mode=='check':
        print(RID,'当前用户',os.getuid(),'PID 1',Path('/proc/1/comm').read_text().strip())
        print('用户服务',output(['systemctl','--user','is-active','default.target']) or '不可用')
        print('Linger',output(['loginctl','show-user',str(os.getuid()),'-p','Linger','--value']) or '不可用')
        print('采集目录',(HOME/'collector_data').is_dir(),'原上传工具',(HOME/'robot_workspace/shared/raw-tools/upload-raw').is_file())
        print('服务类型',manager());tools();print('环境预检通过，仍需验证接单权限');return
    if mode=='proof':name=TEST_PREFIX+'proof_'+secrets.token_hex(6)
    elif mode=='status' and len(sys.argv)==2:
        for p in sorted(STATE.glob('*/status.json'),key=lambda f:f.stat().st_mtime)[-5:]:show(p.parent)
        return
    else:
        ensure(len(sys.argv)==3,'用法  check | proof | arm 批次名 | status [批次名] | stop 批次名')
        name=sys.argv[2]
    ensure(valid(name),'批次名无效')
    job=STATE/name
    ensure(not job.is_symlink(),'拒绝链接任务目录')
    if mode in ('arm','proof'):
        ensure(mode=='proof' or not name.startswith(TEST_PREFIX+'proof_'),'合成验证请使用 proof')
        manager();job.mkdir(mode=0o700,exist_ok=True)
        print('本批',name,flush=True)
        launch(name,job)
    elif mode=='confirm':
        t,u=tools()
        d=u['ROOT']/name
        ensure(read(job/'status.json')['state']=='等待封口和退出' and not (job/'STOP').exists(),'未确认接单')
        ensure(output(['systemctl',manager(),'is-active',unit(name)])=='active','服务不在运行')
        at=read(job/'armed.json')['at']
        ensure(at<=read(d/'dataset/meta/collection_seal.json')['wall_time']<=(t['closed'](d) or 0),'缺少 F 或 Q 回执')
    elif mode=='status':show(job)
    elif mode=='stop':
        ensure(job.is_dir(),'任务不存在')
        (job/'STOP').touch();print('已请求停止本次上传')
    elif mode=='worker':worker(name,job)
    else:raise Problem('未知操作')
if __name__=='__main__':
    try:main()
    except Problem as e:sys.exit(str(e))
    except Exception as e:sys.exit('操作未完成 '+type(e).__name__)
