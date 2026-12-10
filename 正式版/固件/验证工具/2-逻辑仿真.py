# -*- coding: utf-8 -*-
"""复刻当前固件逻辑的仿真器，参数直接从 .ino 读取，避免手抄出错"""
import re, io, sys

INO = r"C:/Users/Administrator/WorkBuddy/2026-11-12-23-13-58/dock-monitor/正式版/固件/LD2410_DockNode/LD2410_DockNode.ino"
src = io.open(INO, encoding="utf-8").read()
def d(name):
    m = re.search(r"#define\s+"+name+r"\s+(\d+)", src)
    return int(m.group(1))
MIN_DIST=d("MIN_DIST_CM"); MAX_DIST=d("MAX_DIST_CM"); MIN_ENERGY=d("MIN_ENERGY")
ARRIVE=d("ARRIVE_HOLD_SEC"); LEAVE=d("LEAVE_HOLD_SEC"); GLITCH=d("GLITCH_MS")
TIMEOUT=d("RADAR_TIMEOUT_MS"); FRESH=d("FRAME_FRESH_MS"); SENS=d("SENS_ALL_GATES")
print("从固件读取参数: MIN_DIST=%d MAX_DIST=%d MIN_ENERGY=%d ARRIVE=%ds LEAVE=%ds GLITCH=%dms TIMEOUT=%dms FRESH=%dms SENS=%d"
      % (MIN_DIST,MAX_DIST,MIN_ENERGY,ARRIVE,LEAVE,GLITCH,TIMEOUT,FRESH,SENS))

def data_frame(target, md, me, sd, se, dd, dtype=0x02):
    body = bytes([dtype,0xAA,target, md&0xFF, md>>8, me, sd&0xFF, sd>>8, se, dd&0xFF, dd>>8, 0x55,0x00])
    return bytes([0xF4,0xF3,0xF2,0xF1, len(body)&0xFF, len(body)>>8]) + body + bytes([0xF8,0xF7,0xF6,0xF5])

class Sim:
    def __init__(self):
        self.t=0
        self.st=dict(target=0,moveDist=0,moveEnergy=0,stillDist=0,stillEnergy=0,detectDist=0,valid=False)
        self.buf=bytearray(); self.blen=0
        self.present=False; self.lastRaw=False; self.lastValidMs=0; self.everValid=False
        self.presentSince=0; self.lastFrameMs=0; self.everFrame=False
        self.validAccum=0; self.lastStepMs=0
        self.lastRadarOnline=True; self.radarInit=False
        self.cfgOk=False; self.cfgRetry=0; self.lastCfgMs=0; self.exitRetried=False; self.cfgRetrySuccess=True
        self.events=[]
    # ---- 帧解析（复刻 parseBuffer/handleFrame）----
    def parse(self):
        ENDF=bytes([0xF8,0xF7,0xF6,0xF5])
        while True:
            idx=-1
            for k in range(0, max(0,self.blen-3)):
                b=self.buf[k:k+4]
                if b==bytes([0xF4,0xF3,0xF2,0xF1]) or b==bytes([0xFD,0xFC,0xFB,0xFA]):
                    idx=k; break
            if idx<0:
                if self.blen>3: self.buf=self.buf[self.blen-3:]; self.blen=3
                return
            if idx>0: self.buf=self.buf[idx:]; self.blen-=idx
            if self.blen<6: return
            dlen=self.buf[4]|(self.buf[5]<<8)
            if dlen>200: self.buf=self.buf[1:]; self.blen-=1; continue
            if self.blen < 6+dlen+4: return
            if self.buf[6+dlen:6+dlen+4]==ENDF:
                self.handle(bytes(self.buf[6:6+dlen]), dlen)
            used=6+dlen+4
            self.buf=self.buf[used:]; self.blen-=used
    def handle(self,p,n):
        if n<11: return
        if not ((p[0]==0x02 or p[0]==0x01) and p[1]==0xAA): return
        q=p[2:]
        self.st['target']=q[0]
        self.st['moveDist']=q[1]|(q[2]<<8); self.st['moveEnergy']=q[3]
        self.st['stillDist']=q[4]|(q[5]<<8); self.st['stillEnergy']=q[6]
        self.st['detectDist']=q[7]|(q[8]<<8)
        self.st['valid']=True
        self.lastFrameMs=self.t; self.everFrame=True
    def pickValid(self):
        cand=[self.st['detectDist'],self.st['stillDist'],self.st['moveDist']]
        candE=[max(self.st['stillEnergy'],self.st['moveEnergy']),self.st['stillEnergy'],self.st['moveEnergy']]
        for c,e in zip(cand,candE):
            if MIN_DIST<=c<=MAX_DIST: return True,c,e
        dd=cand[0]
        if dd==0: dd=cand[1] if cand[1]>0 else cand[2]
        return False,dd,candE[0]
    def feed(self,data):
        for b in data:
            if self.blen<256: self.buf.append(b); self.blen+=1
            else: self.buf=self.buf[1:]+bytearray([b])
        self.parse()
    def loop_step(self, dt=20):
        self.t+=dt
        online = self.st['valid'] and self.lastFrameMs>0 and (self.t-self.lastFrameMs<=TIMEOUT)
        if not self.radarInit: self.lastRadarOnline=online; self.radarInit=True
        if online!=self.lastRadarOnline:
            self.lastRadarOnline=online
            self.events.append(("radar_"+("on" if online else "off"), self.t))
        if not self.exitRetried and self.t>5000 and not self.everFrame:
            self.exitRetried=True
        if (not self.cfgOk) and self.cfgRetry<2 and self.everFrame and self.t-self.lastCfgMs>30000:
            self.cfgRetry+=1; self.lastCfgMs=self.t
            self.events.append(("cfg_retry", self.t))
            self.config_block(2800, success=self.cfgRetrySuccess)
            return
        hasValid,dist,energy = self.pickValid()
        fresh = self.lastFrameMs>0 and (self.t-self.lastFrameMs<=FRESH)
        rawNow = online and fresh and self.st['target']!=0 and hasValid and energy>=MIN_ENERGY
        if rawNow: self.lastValidMs=self.t; self.everValid=True
        sinceValid = (self.t-self.lastValidMs) if self.everValid else self.t
        d = 0 if self.lastStepMs==0 else (self.t-self.lastStepMs)
        if d>200: d=0
        self.lastStepMs=self.t
        rawHold = rawNow or (online and self.everValid and (self.t-self.lastValidMs<=GLITCH))
        if rawHold!=self.lastRaw: self.lastRaw=rawHold; self.validAccum=0
        if rawNow: self.validAccum+=d
        if (not self.present) and rawHold and self.validAccum>=ARRIVE*1000:
            self.present=True; self.presentSince=self.t
            self.events.append(("arrive", self.t))
        leaveHold = LEAVE*1000 if online else 1000
        if self.present and sinceValid>=leaveHold:
            self.present=False
            self.events.append(("leave", self.t))
    def config_block(self, dur, success):
        """模拟 configureRadarSensitivity()：阻塞 dur 毫秒后执行包装函数的清理"""
        self.t+=dur
        self.cfgOk=success
        self.buf=bytearray(); self.blen=0
        self.st['target']=0; self.st['moveDist']=0; self.st['stillDist']=0
        self.st['detectDist']=0; self.st['moveEnergy']=0; self.st['stillEnergy']=0
        self.lastFrameMs=self.t
    def run(self, ms, frame_fn=None, step=20):
        n=ms//step
        for i in range(n):
            if frame_fn: self.feed(frame_fn(self.t))
            self.loop_step(step)


# ============================ 场景测试 ============================
if __name__ == "__main__":
    EMPTY = data_frame(0,0,0,0,0,0)          # 雷达在线但无目标
    NOISE = data_frame(2,4,0,4,69,4)         # 盲区自噪声 4cm energy=69
    CAR   = data_frame(2,180,0,180,45,180)   # 真车 180cm
    ok = True
    def check(name, cond, detail=""):
        global ok; ok &= cond
        print(("✔ " if cond else "✘ ")+name+("  "+detail if detail else ""))

    print("\n=== A. 官方示例帧解析 ===")
    s=Sim(); s.feed(bytes.fromhex("F4F3F2F1 0D00 02AA 02 5100 00 0000 3B 0000 5500 F8F7F6F5".replace(" ","")))
    check("官方正常模式示例帧", s.st['target']==2 and s.st['moveDist']==81 and s.st['stillEnergy']==59)
    s=Sim(); s.feed(bytes.fromhex("F4F3F2F1 2300 01AA 03 1E00 3C 0000 39 0000 0808 3C2205030304030605 000039101306060804 60 01 5500 F8F7F6F5".replace(" ","")))
    check("官方工程模式示例帧", s.st['target']==3 and s.st['moveDist']==30 and s.st['moveEnergy']==60)
    s=Sim(); s.feed(bytes.fromhex("FDFCFBFA 0400 FF01 0000 04030201"))
    check("配置ACK帧不被当成数据", not s.everFrame)
    s=Sim(); s.feed(bytes.fromhex("F4F3F2F1 0D00 AA00 02 5100 00 0000 3B 0000 5500 F8F7F6F5".replace(" ","")))
    check("非法格式(缺数据类型)被丢弃", not s.st['valid'])

    print("\n=== B. 判定逻辑 ===")
    s=Sim(); s.run(20000, lambda t: NOISE)
    check("仅自噪声不判到车", not s.present)
    s=Sim(); s.run(10000, lambda t: CAR)
    a=[e for e in s.events if e[0]=="arrive"]
    check("真车2秒后到车", s.present and a and 1900<=a[0][1]<=2400, "到车时刻=%sms"%(a[0][1] if a else None))
    s=Sim(); s.run(15000, lambda t: data_frame(2,30,0,30,80,30))
    check("30cm盲区目标不到车", not s.present)
    s=Sim(); s.run(8000, lambda t: data_frame(2,39,0,39,80,39))
    check("39cm不到车(下限40)", not s.present)
    s=Sim(); s.run(8000, lambda t: data_frame(2,40,0,40,80,40))
    check("40cm到车(边界)", s.present)
    s=Sim(); s.run(30000, lambda t: CAR if (t % 1500) < 100 else NOISE)
    check("稀疏干扰(间隔1.5s)不误判", not s.present)
    s=Sim(); s.run(20000, lambda t: CAR if 1000 <= t < 2500 else NOISE)
    check("有效仅1.5秒不到车", not s.present)
    s=Sim(); s.run(1000, lambda t: CAR); s.run(10000, lambda t: b"")
    check("未满2秒就断线不到车", not s.present)

    print("\n=== C. 离场 ===")
    s=Sim(); s.run(5000, lambda t: CAR); t_a=s.t; s.run(70000, lambda t: EMPTY)
    lv=[e for e in s.events if e[0]=="leave"]
    check("车离开(雷达在线)约60秒离场", (not s.present) and lv and 59000<=(lv[0][1]-t_a)<=63000)
    s=Sim(); s.run(5000, lambda t: CAR); t_a=s.t; s.run(70000, lambda t: NOISE)
    lv=[e for e in s.events if e[0]=="leave"]
    check("车离开(仅剩自噪声)约60秒离场", (not s.present) and lv and 59000<=(lv[0][1]-t_a)<=63000)
    s=Sim(); s.run(5000, lambda t: CAR); t_a=s.t; s.run(10000, lambda t: b"")
    check("雷达断线1秒快速离场", (not s.present) and any(e[0]=="leave" for e in s.events))
    s=Sim(); s.cfgOk=True; s.run(300000, lambda t: CAR)
    check("静止5分钟持续有车不误离场", s.present and not any(e[0]=="leave" for e in s.events))

    print("\n=== D. v1.4 配置相关 ===")
    s=Sim(); s.run(5000, lambda t: CAR); s.config_block(2800, True); s.run(1000, lambda t: b"")
    bad=[e for e in s.events if e[0] in ("radar_off","leave")]
    check("配置阻塞2.8秒不误判断线/离场", s.present and not bad)
    s=Sim(); s.run(5000, lambda t: CAR); s.config_block(2800, True)
    check("配置后旧目标数据作废", s.st['target']==0 and s.st['detectDist']==0)
    s=Sim(); s.cfgOk=False; s.cfgRetrySuccess=False; s.run(200000, lambda t: CAR)
    r=[e for e in s.events if e[0]=="cfg_retry"]
    check("配置持续失败最多重试2次", len(r)==2, "重试次数=%d"%len(r))
    s=Sim(); s.cfgOk=True; s.run(120000, lambda t: CAR)
    check("配置成功后不再重试", not any(e[0]=="cfg_retry" for e in s.events))
    s=Sim(); s.cfgOk=False; s.run(120000, lambda t: b"")
    check("从未收到数据帧时不重试配置", not any(e[0]=="cfg_retry" for e in s.events))

    print("\n=== E. v1.5 能量与距离配对 ===")
    s=Sim(); s.run(20000, lambda t: data_frame(3,30,100,60,5,0))
    check("运动=30cm盲区高能量 + 静止=60cm低能量 不判到车", not s.present)
    s=Sim(); s.run(10000, lambda t: data_frame(3,30,100,60,45,0))
    check("运动=30cm盲区 + 静止=60cm足够能量 正常到车", s.present)
    s=Sim(); s.run(10000, lambda t: data_frame(1,0,0,120,0,0) if False else data_frame(1,120,60,0,0,0))
    check("纯运动目标120cm 正常到车", s.present)

    print("\n=== 结论:", "全部通过 ✅" if ok else "存在失败 ❌", "===")
    raise SystemExit(0 if ok else 1)
