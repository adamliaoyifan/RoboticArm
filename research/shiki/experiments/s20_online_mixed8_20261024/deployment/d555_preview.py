"""Read-only ROS RGB subscriber and loopback HTTP preview. No camera/SDK control."""
import argparse
import json
import os
from pathlib import Path
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Package loading</title><style>
*{box-sizing:border-box}html,body{height:100%;margin:0}body{background:#0b1220;color:#e5e7eb;font:16px system-ui;display:flex;flex-direction:column;height:100dvh;overflow:hidden}
header{height:72px;flex-shrink:0;display:flex;align-items:center;justify-content:space-between;padding:0 28px;border-bottom:1px solid #263247}h1{font-size:25px;letter-spacing:.3px;margin:0}button{background:#1e293b;color:#e5e7eb;border:1px solid #475569;border-radius:8px;padding:8px 14px;cursor:pointer}
.layout{display:grid;grid-template-columns:minmax(0,2.2fr) minmax(300px,1fr);gap:20px;padding:22px;flex:1;min-height:0}
.camera{display:flex;flex-direction:column;min-height:0;min-width:0;border:1px solid #263247;border-radius:14px;background:#101a2b;overflow:hidden}.camera-heading{padding:14px 18px;font-size:14px;color:#94a3b8;display:flex;justify-content:space-between;gap:12px}#state{color:#a5b4c6;font-size:12px;text-align:right}
main{position:relative;flex:1;min-height:0;background:#030712;display:flex;align-items:center;justify-content:center}img{width:100%;height:100%;object-fit:contain;display:block}#notice{position:absolute;inset:0;display:grid;place-items:center;background:#030712cc;font-size:18px;text-align:center;padding:20px}
.camera-note{padding:12px 18px;color:#64748b;font-size:12px}
section{min-height:0;min-width:0;padding:24px;border:1px solid #263247;border-radius:14px;background:#101a2b;display:flex;flex-direction:column;gap:14px;overflow:auto}h2{margin:0;font-size:20px}#phase{font-size:23px;line-height:1.4;color:#67e8f9}#meta{color:#94a3b8;font-size:14px;line-height:1.6}#detail{color:#fbbf24;font-size:14px;overflow-wrap:anywhere}#detail:empty{display:none}
#steps{list-style:none;margin:2px 0;padding:0;display:grid;gap:9px}#steps li{display:flex;align-items:center;gap:10px;color:#64748b;font-size:14px}#steps li:before{content:'';width:9px;height:9px;border:1px solid #475569;border-radius:50%;flex-shrink:0}#steps li.current{color:#67e8f9}#steps li.current:before{background:#22d3ee;border-color:#22d3ee;box-shadow:0 0 0 4px #164e6355}#steps li.done{color:#a5b4c6}#steps li.done:before{background:#475569}
.timing-block{margin-top:auto;padding-top:16px;border-top:1px solid #263247}.timing-title{color:#94a3b8;font-size:13px;margin-bottom:10px}#timing{display:flex;flex-wrap:wrap;gap:10px;color:#64748b;font-size:13px}.time-card{background:#182538;border-radius:8px;padding:10px 14px;flex:1;min-width:95px;color:#94a3b8}.time-card strong{display:block;color:#e5e7eb;font-size:22px;font-weight:600;margin-top:3px}
@media(max-height:650px){header{height:52px}.layout{padding:12px;gap:12px}section{padding:16px;gap:9px}#steps{gap:6px}#phase{font-size:20px}.camera-note{padding:7px 14px}}
@media(max-width:700px){.layout{grid-template-columns:minmax(0,1fr) minmax(220px,1fr);padding:10px;gap:10px}header{padding:0 16px}h1{font-size:21px}section{padding:14px}#phase{font-size:19px}.camera-heading{padding:10px;display:block}#state{text-align:left;margin-top:4px}.camera-note{display:none}}
</style><header><h1>Package loading</h1><button onclick="document.documentElement.requestFullscreen()">全屏显示</button></header>
<div class="layout"><div class="camera"><div class="camera-heading"><span>实时画面</span><span id="state">正在连接 Jetson…</span></div>
<main><img id="view" alt="D555 RGB 画面"><div id="notice">等待相机画面</div></main><div class="camera-note">图像流停止时自动等待，恢复后继续显示</div></div>
<section><h2>任务的阶段</h2><div id="meta"></div><div id="phase">读取任务状态…</div><div id="detail"></div>
<ol id="steps"><li>返回观察位</li><li>采集与识别</li><li>轨迹规划与预检</li><li>吸取与抬升</li><li>放置、释放与返回</li><li>本轮完成</li></ol>
<div class="timing-block"><div class="timing-title">规划耗时 · 每轮预检</div><div id="timing">等待规划完成</div></div></section></div>
<script>
let oldURL=null,seq=-1;const state=document.querySelector('#state'),notice=document.querySelector('#notice'),view=document.querySelector('#view');
async function tick(){try{
 const r=await fetch('/status',{cache:'no-store',signal:AbortSignal.timeout(3000)});if(!r.ok)throw Error('status');const s=await r.json();
 if(s.age_s===null||s.age_s>2){notice.style.display='grid';notice.textContent='无新画面 · 等待任务启动相机';state.textContent=s.age_s===null?'等待 D555 图像流':'画面已停止更新（'+s.age_s.toFixed(1)+' 秒）';}
 else{state.textContent='实时画面 · '+s.width+' × '+s.height+' · 接收 '+s.fps.toFixed(1)+' 帧/秒 · 帧龄 '+s.age_s.toFixed(2)+' 秒';
 if(seq!==s.seq){const f=await fetch('/frame.jpg',{cache:'no-store',signal:AbortSignal.timeout(3000)});if(!f.ok)throw Error('frame');
 const url=URL.createObjectURL(await f.blob());view.src=url;if(oldURL)URL.revokeObjectURL(oldURL);oldURL=url;seq=s.seq;}notice.style.display='none';}
 }catch(e){notice.style.display='grid';notice.textContent='连接中断 · 请重新打开桌面 D555 预览';state.textContent='无法连接 Jetson 预览服务';}
 setTimeout(tick,125);
}tick();
const operations={observe_and_contact:'接近并接触箱顶',vacuum_on_and_confirm:'建立真空，等待 DI0 吸稳',lift_and_entry:'持箱抬升',place:'翻转并放置箱子',release_and_confirm_vacuum_off:'释放箱子，等待 DI0 复位',empty_return:'空载返回',commit_planned_occupancy:'保存已放箱状态'};
function text(id,value){document.getElementById(id).textContent=value;}
async function taskTick(){try{
 const r=await fetch('/task',{cache:'no-store',signal:AbortSignal.timeout(3000)});if(!r.ok)throw Error('task');const s=await r.json();
 text('phase',s.phase_label);
 text('meta',s.run_id?'第 '+s.round+' / '+s.total_rounds+' 轮 · '+s.planner_backend+' · '+(s.execute?'实机运行':'离线预演'):'等待任务启动');
 const e=s.execution||{},op=e.operation||{};text('detail',s.error||e.waiting_confirmation||operations[op.name]||op.type||'');
 const active=s.status==='completed'?5:['observation_return','perception','preflight','pick','place','round_done'].indexOf(s.phase);
 document.querySelectorAll('#steps li').forEach((li,i)=>{li.className=i===active?'current':i<active?'done':'';});
 const container=document.getElementById('timing');container.replaceChildren();const entries=Object.entries(s.timings||{});
 if(!entries.length)container.textContent='等待规划完成';
 for(const [round,t] of entries.slice(-4)){const card=document.createElement('div');card.className='time-card';card.textContent='第 '+round+' 轮';const value=document.createElement('strong');value.textContent=t.preflight_wall_s.toFixed(1)+' 秒';card.append(value);container.append(card);}
 }catch(e){text('phase','任务状态连接中断');}setTimeout(taskTick,1000);
}taskTick();</script></html>'''


class Frames:
    def __init__(self):
        self.lock=threading.Lock();self.jpeg=None;self.received=None;self.seq=0
        self.width=0;self.height=0;self.started=time.monotonic()
        self.last_client=time.monotonic()

    def status(self):
        with self.lock:
            now=time.monotonic()
            return dict(app='s20-d555-preview-v1',seq=self.seq,width=self.width,height=self.height,
                        age_s=None if self.received is None else now-self.received,
                        fps=self.seq/max(now-self.started,.001))


def handler(frames):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_POST(self):
            if self.path!='/shutdown':self.send_error(404);return
            self.send_response(200);self.end_headers()
            frames.stop()
        def do_GET(self):
            frames.last_client=time.monotonic()
            if self.path=='/':data=PAGE.encode();kind='text/html; charset=utf-8'
            elif self.path=='/status':data=json.dumps(frames.status()).encode();kind='application/json'
            elif self.path=='/task':
                from live_progress import read_task
                data=json.dumps(read_task(frames.task_pointer),ensure_ascii=False).encode();kind='application/json; charset=utf-8'
            elif self.path=='/frame.jpg':
                with frames.lock:
                    data=frames.jpeg if frames.received is not None and time.monotonic()-frames.received<=2 else None
                if data is None:self.send_error(503,'No fresh frame');return
                kind='image/jpeg'
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store')
            self.end_headers()
            try:self.wfile.write(data)
            except (BrokenPipeError,ConnectionResetError):pass
    return Handler


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',type=int,default=18765)
    p.add_argument('--idle-timeout',type=float,default=0,
                   help='Exit after this many idle seconds; 0 keeps the preview available')
    a=p.parse_args()
    import cv2
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
    from sensor_msgs.msg import Image
    from camera_receive import image_array
    cv2.setNumThreads(1)
    frames=Frames();server=ThreadingHTTPServer(('127.0.0.1',a.port),handler(frames));server.daemon_threads=True
    frames.task_pointer=Path(__file__).resolve().parents[3]/'runs/s20_active_run.json'
    rclpy.init();node=rclpy.create_node('s20_windows_rgb_preview');last_encoded=0.
    def receive(msg):
        nonlocal last_encoded
        now=time.monotonic()
        if now-frames.last_client>5:return
        if now-last_encoded<.125:return
        last_encoded=now
        try:
            ok,jpeg=cv2.imencode('.jpg',image_array(msg),[cv2.IMWRITE_JPEG_QUALITY,75])
            if not ok:return
            with frames.lock:
                if frames.seq==0:frames.started=now
                frames.jpeg=jpeg.tobytes();frames.received=now;frames.seq+=1
                frames.width=msg.width;frames.height=msg.height
        except Exception as exc:node.get_logger().error(str(exc))
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST)
    sub=node.create_subscription(Image,'/s20_deploy_readonly/d555_check/color/image_raw',receive,qos)
    stopped=threading.Event()
    parent_pid=os.getppid()
    def spin():
        while not stopped.is_set() and rclpy.ok():rclpy.spin_once(node,timeout_sec=.2)
    worker=threading.Thread(target=spin,daemon=True);worker.start()
    def stop(*args):
        stopped.set();threading.Thread(target=server.shutdown,daemon=True).start()
    frames.stop=stop
    for sig in [signal.SIGINT,signal.SIGTERM,signal.SIGHUP]:signal.signal(sig,stop)
    def watchdog():
        while not stopped.wait(5):
            if os.getppid()!=parent_pid or (a.idle_timeout>0 and time.monotonic()-frames.last_client>a.idle_timeout):stop();return
    threading.Thread(target=watchdog,daemon=True).start()
    try:server.serve_forever(poll_interval=.2)
    finally:
        stopped.set();worker.join(timeout=2);server.server_close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
