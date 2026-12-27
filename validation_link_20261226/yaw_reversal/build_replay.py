"""Rebuild the standalone comparison from the six simulated command traces."""

import argparse
import gzip
import json
import sys
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "tests_offline"))
from verify_yaw_reversal import replay_pair, segments, vectors


def run_data(tag, current, previous):
    ui = json.loads((HERE / "sessions.json").read_text("utf8"))[tag]
    with gzip.open(HERE / (tag + ".json.gz"), "rt", encoding="ascii") as source:
        commands = json.load(source)
    old, new = replay_pair(
        current,
        previous,
        commands,
        origin=0xFFFFEFFF,
        lag=15,
        uneven=tag == "uneven",
        inertia=tag == "inertia",
    )
    legs = segments(new, "j")[1:]
    worst = min(legs, key=lambda x: x[2])
    requests = vectors(commands, "j")[1:]
    if not len(requests) == len(legs) == ui["turns_requested"][0]:
        raise ValueError("Incomplete strokes - do not pair by index")
    strokes = []
    for (sgn, start, release), (direction, first, amp, _) in zip(requests, legs):
        if sgn != direction or release is None or first < start or first > release + 10:
            raise ValueError((tag, start, release, first))
        # The release reading is the last 10 ms grid point at/before the
        # wire command. No estimate of the physical key-up time is inferred.
        at_release = sgn * 1000 * (new[release // 10].jp - new[first // 10 - 1].jp)
        strokes.append([start, first, release, round(at_release, 4), amp])
    active = 0
    events = iter((t, int(s[14:19], 16)) for t, s in commands if s.startswith("UV"))
    change = next(events, None)
    samples = []
    for prev, row in zip(old, new):
        while change and change[0] <= row.ms:
            active = (change[1] > 0) - (change[1] < 0)
            change = next(events, None)
        # Position in urad, stepper speeds in 0.1 rpm. Undo right-hand
        # mounting direction to show equal signs for chassis forward.
        assert row.ms == 10 * len(samples)
        samples.append(
            [
                round(row.jp * 1e6),
                round(prev.jp * 1e6),
                round(row.kv),
                round(row.lv),
                row.w2,
                -row.w3,
                row.w1,
                -row.w4,
                row.state,
                active,
            ]
        )
    return {
        "data": samples,
        "worst": worst[1] // 10,
        "amp": worst[2],
        "n": ui["turns_requested"][0],
        "strict": sum(x[2] >= 8 for x in legs),
        "strokes": strokes,
        "median": median(x[2] for x in legs),
        "faults": ui["recording"]["linked"]["faults"],
        "gap": ui["vector_gap_ms"]["maximum"],
        "ack": ui["plant"]["ack"],
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("current", type=Path)
    p.add_argument("previous", type=Path)
    args = p.parse_args()
    runs = {
        k: run_data(k, args.current, args.previous)
        for k in ("sync55", "sync45", "edge35", "stagger55", "uneven", "inertia")
    }
    page = HTML.replace(
        "__PACK__", json.dumps(runs, ensure_ascii=False, separators=(",", ":"))
    )
    (HERE / "七轴联动回放.html").write_text(page, "utf8")
    print(
        "Built 6 offline traces", sum(len(v["data"]) for v in runs.values()), "samples"
    )


HTML = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'">
<title>七轴联动回放 · EN1 离线仿真</title>
<style>
*{box-sizing:border-box}
:root{--ink:#132e41;--bg:#f2f6f7;--soft:#566e80;--rule:#dae4e7;--jade:#00796c;--blue:#2464a4;--amber:#a54d16}
body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.5 "Microsoft YaHei UI","Microsoft YaHei",sans-serif}
main{max-width:1320px;margin:auto;padding:20px clamp(12px,3vw,42px)}
header,nav,.row,.controls,.legend{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
header{padding-bottom:14px} h1{font-size:25px;letter-spacing:.02em;margin:0}
code,.clock,.numbers{font:600 15px Consolas,monospace;font-variant-numeric:tabular-nums}
header p{margin:0 0 0 auto;font-size:13px;color:var(--soft)}
.icon{width:44px;height:30px;color:var(--jade)}
nav{gap:6px;margin:0 0 13px}
button,select{font:inherit;border:1px solid var(--rule);color:var(--ink);background:white;border-radius:7px;cursor:pointer;padding:7px 12px;min-height:36px}
button:hover,select:hover{border-color:var(--jade)}
button:focus-visible,select:focus-visible,input:focus-visible,canvas:focus-visible{outline:3px solid #3398cc;outline-offset:3px}
button[aria-pressed=true],#play{background:var(--jade);border-color:var(--jade);color:white}
#worst{color:var(--amber);margin-left:auto;background:#fffbf7;border-color:#dfbfac}
section{background:white;border:1px solid var(--rule);border-radius:12px;overflow:hidden}
.row{padding:13px 18px;justify-content:space-between;border-bottom:1px solid var(--rule)}
.legend{font-size:12px;color:var(--soft);gap:16px}
.legend span:before{display:inline-block;vertical-align:middle;content:"";margin-right:6px;width:19px;border-top:3px solid var(--jade)}
.legend .old:before{border-top:2px dashed #748799}
.legend .motors:before{border-color:var(--blue)}
#scope{width:100%;height:clamp(416px,53vh,660px);display:block;touch-action:pan-y;cursor:crosshair}
.controls{border-top:1px solid var(--rule);padding:12px 18px;gap:10px}
#play{min-width:78px;font-weight:bold}
input[type=range]{accent-color:var(--jade);flex:1 0 150px;height:34px;margin:0;cursor:ew-resize}
.clock{white-space:nowrap;color:var(--jade)}
select{padding:5px 8px}
#phase{font-weight:600;color:var(--jade)}
.probe{display:flex;flex-wrap:wrap;align-items:center;gap:6px 14px;padding:8px 16px;background:#f7fafb;border-top:1px solid var(--rule);color:var(--soft);font-size:13px}
.probe button{padding:2px 10px;min-height:32px;font-weight:700}
.probe button:disabled{opacity:.38;cursor:default}
.probe strong{color:var(--ink);font:600 14px Consolas,monospace}
#total{color:var(--jade)}
#counter{min-width:90px;text-align:center}
.details{display:flex;flex-wrap:wrap;justify-content:space-between;gap:8px 20px;padding:12px 3px 7px;color:var(--soft)}
.details b{color:var(--ink);font-weight:600}
.note{margin:1px 3px;color:var(--soft);font-size:12px;line-height:1.85}
@media(max-width:770px){main{padding-top:12px}header p{width:100%;margin-left:0}header{gap:6px}h1{font-size:21px}nav{display:grid;grid-template-columns:1fr 1fr}#worst{margin:0;grid-column:span 2}nav button{padding:5px 4px}.row,.controls{padding:10px;gap:8px}.legend{gap:10px}#scope{height:445px}input[type=range]{order:-1;flex-basis:100%}.clock{font-size:13px}select{font-size:12px}#play{min-width:62px;padding:5px 7px}body{font-size:13px}.details{font-size:12px}}
@media(max-width:770px){#worst{grid-column:span 2}.probe{padding:10px;gap:8px;justify-content:center}.probe .rowstop{flex-basis:100%;height:0}nav button{font-size:12px}}
@media(max-width:500px){.controls{display:grid;grid-template-columns:1fr 1fr 1fr}#range,.clock{grid-column:1/-1;width:100%}.clock{order:-2;text-align:center}#width,#rate{width:100%}#scope{height:426px}.probe{font-size:12px}.probe strong{font-size:12px}#phase{font-size:13px}.legend{font-size:11px}#worst{padding:4px 2px}}
</style></head><body>
<main>
<header>
<svg class="icon" viewBox="0 0 48 30" aria-hidden="true"><path d="M1 17H8Q12 16 15 5T23 14T31 24T38 15H47" fill="none" stroke="currentColor" stroke-width="3"/><path d="M1 21H9Q12 21 16 14T24 19T32 23H47" stroke="#748799" stroke-dasharray="4 2" fill="none" stroke-width="1.6"/></svg>
<h1>四轮与三轴联动回放</h1>
<p>EN1 &nbsp; / &nbsp; 离线仿真 &nbsp; · &nbsp; 四轮 20、30、40 RPM &nbsp; · &nbsp; 不连接设备</p>
</header>
<nav aria-label="换向方式">
<button data-mode="sync55">同步 &nbsp; 0.55 秒</button>
<button data-mode="sync45">同步 &nbsp; 0.45 秒</button>
<button data-mode="edge35">短按 &nbsp; 0.35 秒</button>
<button data-mode="stagger55">错峰 &nbsp; 0.55 秒</button>
<button data-mode="uneven">轮差 &nbsp; 0.55 秒</button>
<button data-mode="inertia">惯性 &nbsp; 0.45 秒</button>
<button id="worst">定位最小摆幅</button>
</nav>
<section>
<div class="row"><div id="phase"></div><div class="legend"><span>新版回转</span><span class="old">旧版回转</span><span class="motors">升降、伸缩与四轮</span></div></div>
<canvas id="scope" tabindex="0" role="img" aria-label="共用时间轴的回转角度和六台电机转速。可点击定位，左右方向键逐帧移动。"></canvas>
<div class="probe">
<button id="prev" aria-label="上一次换向">←</button><span id="counter"></span><button id="next" aria-label="下一次换向">→</button><span class="rowstop"></span>
<span>起速等待 <strong id="lag"></strong> ms</span><span>松键指令时 <strong id="released"></strong> mrad</span><span>含缓停 <strong id="total"></strong> mrad</span></div>
<div class="controls">
<button id="play">▶ 播放</button><output class="clock" id="timer"></output>
<input id="range" type="range" min="0" step="1" aria-label="回放进度">
<select id="width" aria-label="显示时长"><option value="400">4 秒</option><option value="800" selected>8 秒</option><option value="1600">16 秒</option></select>
<select id="rate" aria-label="播放速度"><option value=".25">0.25×</option><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option></select>
</div></section>
<div class="details"><span id="stats"></span><span id="comm"></span></div>
<p class="note" id="scenario"></p>
<p class="note">拖动进度条或在曲线上点选时间。选中图表后，按 ← / → 移动 10 ms，按住 Shift 每次移动 0.1 秒。回转角以当前窗口左端为零，右侧显示光标读数。</p>
<p class="note">顶部色带对应 J 轴请求，绿色为正向，橙色为反向，灰色为松键。换向读数对应光标所在或最近一次请求，按前后箭头逐次定位。起速等待从反向指令发出算到首次采到反向速度指令，按 10 ms 采样。旧版和新版使用相同的指令时序。轮速以车头朝前为正。所有曲线均为仿真数据，未测量地面位姿或末端行程。</p>
</main>
<script>
"use strict";
const PACK=__PACK__;
const by=id=>document.getElementById(id), cnv=by("scope"),ctx=cnv.getContext("2d");
const slider=by("range"), win=by("width"),rate=by("rate"), play=by("play");
const ink="#132e41", muted="#566e80",teal="#00796c", blue="#2464a4", amber="#a54d16", old="#748799";
const labels=["回转 J","升降 K","伸缩 L","左前轮","右前轮","左后轮","右后轮"];
const states=["待机","预检","等待停机","准备","等待使能","运行","缓停","确认停稳","退出","已停止","保护","停稳保持"];
let current,index=0,first=0,running=false,stamp=0,origin=0,id=0,left=0,right=0,end=0;
function stop(){running=false;cancelAnimationFrame(id);play.textContent="▶ 播放";}
function pad(ms){return (ms/100).toFixed(2)+" s"}
function choose(k){
 stop(); current=PACK[k];const arr=current.data;
 by("scenario").textContent=k==="inertia"?"惯性测试采用历史直行记录拟合的轮速响应，显示值含 90 ms 等效延迟。底盘松键间隔先为 0.22 秒，约 30 秒后改为 0.72 秒，整组重复两次。":k==="uneven"?"左前轮模拟响应降低 4%，四轮加速能力各不相同。控制页对领先轮自动减速。":k==="stagger55"?"J、K、L 三轴的按键时刻依次相差 0.11 秒。":"三轴同时按下与松开，底盘依次前进、后退、左右横移和双向旋转。";
 document.querySelectorAll("nav [data-mode]").forEach(b=>b.setAttribute("aria-pressed",String(k===b.dataset.mode)));
 slider.max=arr.length-1;by("worst").textContent="最小摆幅  "+current.amp.toFixed(2)+" mrad";
 by("stats").innerHTML="摆幅中位数 <b>"+current.median.toFixed(2)+" mrad</b>　达到 8 mrad &nbsp; <b>"+current.strict+" / "+current.n+" 次</b>　故障 <b>"+current.faults+"</b>";
 by("comm").innerHTML="向量应答 <b>"+current.ack+" 次</b>　最大发送间隔 <b>"+current.gap.toFixed(2)+" ms</b>";
 seek(k==="inertia"?2240:2370,true);
}
let legIndex=-1;
function moveLeg(d){
 stop();const leg=current.strokes[legIndex+d];if(leg)seek(leg[1]/10,true);
}
by("prev").onclick=()=>moveLeg(-1);by("next").onclick=()=>moveLeg(1);
function updateLeg(){
 const list=current.strokes;
 let lo=0,hi=list.length;
 while(lo<hi){const mid=(lo+hi)>>1;if(list[mid][0]<=index*10)lo=mid+1;else hi=mid}
 legIndex=lo-1;const leg=list[legIndex];
 by("prev").disabled=legIndex<=0;by("next").disabled=legIndex===list.length-1;
 by("counter").textContent=leg?"换向 "+lo+" / "+list.length:"首次起步前后";
 by("lag").textContent=leg?leg[1]-leg[0]:"—";
 by("released").textContent=leg?leg[3].toFixed(2):"—";
 by("total").textContent=leg?leg[4].toFixed(2):"—";
}
function seek(pos,center=false){

 const n=current.data.length,span=+win.value; index=Math.round(Math.max(0,Math.min(n-1,pos)));
 if(center||index<first||index>first+span){
  first=Math.max(0,Math.min(n-1-span, Math.round(index-span*(center ? .5 : .12))));
 }
 end=Math.min(n-1, first+span);slider.value=index;
 updateLeg();by("timer").textContent=pad(index)+" / "+pad(n-1);
 const row=current.data[index], req=["反向","松键","正向"][row[9]+1];
 by("phase").textContent="J 轴请求"+req+"　·　"+states[row[8]];
 draw();
}
function draw(){
 const w=cnv.clientWidth,h=cnv.clientHeight,px=window.devicePixelRatio||1;
 if(cnv.width!==Math.round(w*px)||cnv.height!==Math.round(h*px)){
  cnv.width=Math.round(w*px);cnv.height=Math.round(h*px)
 }
 ctx.setTransform(px,0,0,px,0,0);ctx.clearRect(0,0,w,h);
 const narrow=w<650;
 left=narrow?62:113;right=w-(narrow?65:117);
 const data=current.data,tot=end-first,top=22,bottom=h-27,unit=(bottom-top)/8.65;
 const x=i=>left+((i-first)/tot)*(right-left);
 const line=(x1,y1,x2,y2,col,lw=1)=>{
  ctx.strokeStyle=col;ctx.lineWidth=lw;ctx.beginPath();ctx.moveTo(x1,y1);ctx.lineTo(x2,y2);ctx.stroke();
 };
 function text(s,x,y,color=ink,align="left",size=13,mono=false){
  ctx.font=(mono?"bold "+size+"px Consolas, monospace":size+'px "Microsoft YaHei UI",sans-serif');
  ctx.fillStyle=color;ctx.textAlign=align;ctx.textBaseline="middle";ctx.fillText(s,x,y);
 }
 let yMax=10;
 for(let i=first;i<=end;i++){
  yMax=Math.max(yMax,Math.abs(data[i][0]-data[first][0])/1000,Math.abs(data[i][1]-data[first][1])/1000);
  if(i===end)continue;
  ctx.fillStyle=["#e0ab78","#edf1f3","#66baaa"][data[i][9]+1];ctx.fillRect(x(i),10,x(i+1)-x(i)+.3,6);
 }
 const step=(narrow?tot/4:tot/8);
 for(let i=Math.ceil(first/step)*step;i<=end;i+=step){
  line(x(i),top,x(i),bottom,"#e4ecee");
  text((i/100).toFixed(1),x(i),h-13,muted,"center",11,true);
 }
 text("时间 / s",narrow?6:17,h-13,muted,"left",11);
 const cursor=x(index);
 let y=top;
 const pointers=[];
 for(let k=0;k<7;k++){
  const height=unit*(k===0?2.65:1),middle=y+height/2,span=k===0?yMax:(k<=2?1.5:42);
  const scale=height*.4/span,nx=narrow?7:17;
  line(left,middle,right,middle,"#c8d6dc");
  line(0,y+height,w,y+height,"#e5edef");
  text(labels[k],nx,middle-7,ink,"left",narrow?12:14);
  text(k===0?"mrad":"RPM",nx,middle+10,muted,"left",11);
  for(const j of (k===0?[1,0]:[k+1])){
   const v=i=>k===0?(data[i][j]-data[first][j])/1000:data[i][j]/(k<=2?10:1);
   const col=j===0?teal:j===1?old:blue;
   ctx.beginPath();ctx.moveTo(x(first),middle-scale*v(first));
   for(let i=first+1;i<=end;i++)ctx.lineTo(x(i),middle-scale*v(i));
   ctx.lineJoin="round";ctx.lineWidth=j===0?2.6:j===1?1.8:1.65;ctx.strokeStyle=col;
   ctx.setLineDash(j===1?[5,3]:[]);ctx.stroke();ctx.setLineDash([]);
   const val=v(index);
   text(val.toFixed(k===0?2:k<=2?1:0),w-(narrow?7:19),middle+(k===0?(j?10:-10):0),col,"right",narrow?12:15,true);
   pointers.push([middle-scale*val,col]);
  }
  y+=height;
 }
 line(cursor,5,cursor,bottom,amber,1.3);
 for(const [cy,color] of pointers){
  ctx.beginPath();ctx.arc(cursor,cy,3.8,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();
  ctx.lineWidth=1.2;ctx.strokeStyle="#fff";ctx.stroke();
 }
}
function step(time){
 if(!running)return;
 seek(origin+(time-stamp)*+rate.value/10);
 if(index>=current.data.length-1){stop();return;}
 id=requestAnimationFrame(step);
}
play.onclick=()=>{
 if(running){stop();return;}
 if(index===current.data.length-1)seek(0,true);
 running=true;origin=index;stamp=performance.now();play.textContent="Ⅱ 暂停";id=requestAnimationFrame(step);
};
document.querySelectorAll("[data-mode]").forEach(b=>b.onclick=()=>choose(b.dataset.mode));
slider.oninput=()=>{stop();seek(+slider.value,true)};
win.onchange=()=>seek(index,true);
rate.onchange=()=>{origin=index;stamp=performance.now()};
by("worst").onclick=()=>{stop();seek(current.worst,true)};
cnv.addEventListener("pointerdown",e=>{stop();cnv.focus();seek(first+(end-first)*Math.max(0,Math.min(1,(e.clientX-cnv.getBoundingClientRect().left-left)/(right-left))))});
cnv.onkeydown=e=>{
 if(e.key==="ArrowRight"||e.key==="ArrowLeft"){e.preventDefault();stop();seek(index+(e.shiftKey?10:1)*(e.key==="ArrowRight"?1:-1))}
};
window.addEventListener("resize",draw);choose("sync55");
</script></body></html>"""

if __name__ == "__main__":
    main()
