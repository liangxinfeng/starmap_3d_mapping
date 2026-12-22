"""Focused, hold-to-run keys. Only the UI thread can refresh the watchdog."""
import ctypes as C
import json,os,socket,subprocess,sys,time,math,select,struct
from pathlib import Path
from PyQt5.QtCore import Qt,QTimer,QEvent,QObject
from PyQt5.QtWidgets import QApplication,QHBoxLayout,QSlider,QLabel,QWidget
from runtime import ROOT,LIB,LOGDIR
from device import HW
from view import MINT,MUTED,WHITE,font

MOTION={ord(s):s for s in 'WSADQE'}
STOP=(Qt.Key_Space,Qt.Key_X,Qt.Key_Escape)

class KeyState:
    """Confirm only motion keys already pressed in this window. Never initiate a press."""
    def __init__(self):
        self.display=None
        self.nx=None
        self.codec=None
        self.poll=select.poll()
        if QApplication.platformName()!='xcb':return
        try:
            x=self.x=C.CDLL('libX11.so.6')
            x.XOpenDisplay.restype=C.c_void_p
            x.XKeysymToKeycode.restype=C.c_ubyte
            if not (d:=x.XOpenDisplay(None)):return
            self.display=C.c_void_p(d)
            fd=x.XConnectionNumber(self.display)
            with socket.fromfd(fd,socket.AF_UNIX,socket.SOCK_STREAM) as s:
                pid,_,_=struct.unpack('3i',s.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
            server=Path('/proc')/str(pid)
            if (server/'comm').read_text().strip()=='nxnode.bin':self.nx=server
        except (OSError,AttributeError):
            self.close()
    def bind_session(self):
        # A NoMachine desktop can survive loss of its viewer. Pin the current
        # display's codec process until the user explicitly arms again.
        self.unbind()
        if self.nx is None:return True
        try:
            for children in (self.nx/'task').glob('*/children'):
                for pid in children.read_text().split():
                    path=Path('/proc')/pid/'comm'
                    if path.is_file() and path.read_text().strip()=='nxcodec.bin':
                        self.codec=os.pidfd_open(int(pid))
                        self.poll.register(self.codec,select.POLLIN)
                        return self.alive()
        except OSError:pass
        return False
    def alive(self):
        return self.nx is None or (self.codec is not None and not self.poll.poll(0))
    def unbind(self):
        if self.codec is not None:
            self.poll.unregister(self.codec);os.close(self.codec);self.codec=None
    def code(self,key,scan):
        if not self.display:return 0
        if 8<=scan<=255:return scan
        return self.x.XKeysymToKeycode(self.display,C.c_ulong(ord(key.lower())))
    def dock_state(self):
        """Sample the six drive keys together. This can veto, never start W."""
        if not self.display:return None
        bits=(C.c_ubyte*32)()
        if not self.x.XQueryKeymap(self.display,bits):return None
        codes={key:self.code(key,0) for key in MOTION.values()}
        if any(i<8 or i>255 for i in codes.values()) or len(set(codes.values()))!=6:return None
        return {key for key,i in codes.items() if bits[i>>3] & (1<<(i&7))}
    def held(self,codes):
        if not self.display:return None
        bits=(C.c_ubyte*32)()
        if not self.x.XQueryKeymap(self.display,bits):return False
        return all(8<=i<=255 and bits[i>>3] & (1<<(i&7)) for i in codes)
    def close(self):
        self.unbind()
        if self.display:
            self.x.XCloseDisplay(self.display);self.display=None

class Speed(QSlider):
    def __init__(self,lo,hi,value):
        super().__init__(Qt.Horizontal)
        self.setRange(lo,hi);self.setValue(value);self.setSingleStep(1);self.setPageStep(5)
        self.setMinimumWidth(75);self.setMinimumHeight(32);self.setFocusPolicy(Qt.NoFocus)
        self.setStyleSheet("""
        QSlider {background:transparent;}
        QSlider::groove:horizontal {height:5px;background:#264357;border-radius:2px;}
        QSlider::sub-page:horizontal {background:#42d8ba;border-radius:2px;}
        QSlider::handle:horizontal {background:#8cf7d9;width:17px;margin:-6px 0;border-radius:8px;}
        QSlider::handle:horizontal:hover {background:white;}
        """)
    def wheelEvent(self,e):e.ignore()

def spawn_watch():
    if os.environ.get('ATLAS_LIVE')!='1' or '--verify' in sys.argv:
        raise OSError('离线校验禁用底盘')
    a,b=socket.socketpair(type=socket.SOCK_SEQPACKET)
    env=dict(os.environ,ROS_DOMAIN_ID='0',ROBOT_ID=HW['robot_id'],
             CYCLONEDDS_URI=HW['dds'])
    with (LOGDIR/'keyboard.log').open('ab') as log:
        p=subprocess.Popen([sys.executable,'-u',str(LIB/'chassis.py'),str(b.fileno())],
            env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
            start_new_session=True,pass_fds=(b.fileno(),))
    b.close();a.setblocking(False)
    return a,p

from control_center_chassis_guard.page_keyboard import PageKeyboardFilter
from control_center_chassis_guard.manual_key_filter import ManualKeyFilter,KeyEventDiagnostics
from navigation_keys import NavigationKeys

class Keyboard(NavigationKeys):
    def __init__(self,ui,layout,tag,button):
        super().__init__(ui)
        self.ui=ui;self.conn=None;self.child=None;self.retry=0;self.dead=False
        self.seq=0;self.arm=0;self.armed_at=0;self.d={};self.pressed={};self.blocked={}
        self.note='';self.until=0;self.nextarm=0
        self.wait_arm=0;self.wait_at=0.;self.up_since=None;self.wait_ready=False
        self.keys=KeyState();self.scans={}
        row=QHBoxLayout();row.setSpacing(8)
        self.switch=button('键盘驾驶',self.choose,42)
        self.switch.setCheckable(True);self.switch.setFocusPolicy(Qt.NoFocus)
        self.switch.setToolTip('开始建图后点击启用。待机时松开全部方向键，待停稳后重新按键。仅限自动充电桩，确认前方空旷后按住 W 离桩，松开或方向冲突时请求取消，松开全部方向键，等待就绪再按 W。切出窗口、空格、X 或 Esc 解除控制。')
        row.addWidget(self.switch)
        self.caps={}
        for c,t in [('W','前进'),('S','后退'),('A','左转'),('D','右转'),('Q','左移'),('E','右移')]:
            k=tag(c,14,MINT,True,True);k.setFixedSize(25,26);k.setAlignment(Qt.AlignCenter)
            self.caps[c]=k;row.addWidget(k);row.addWidget(tag(t,14,WHITE))
        self.light()
        row.addStretch()
        self.brake=button('空格停车',lambda:self.cancel('键盘已关闭'),42)
        self.brake.setStyleSheet('color:#ffc0a2;background:#382630;border:1px solid #724334;')
        self.brake.setFocusPolicy(Qt.NoFocus);row.addWidget(self.brake)
        layout.addLayout(row)
        speeds=QHBoxLayout();speeds.setSpacing(9)
        self.linear=Speed(5,30,15);self.angular=Speed(10,60,25)
        self.v=tag('',14,MINT,True,True);self.w=tag('',14,MINT,True,True)
        for name,slider,readout in [('平移',self.linear,self.v),('转向',self.angular,self.w)]:
            speeds.addWidget(tag(name,14,MUTED));speeds.addWidget(slider,1);speeds.addWidget(readout)
            speeds.addSpacing(8);slider.valueChanged.connect(self.speed_changed)
            slider.sliderPressed.connect(self.prepare_adjust)
        self.status=tag('连接底盘',14,MUTED);self.status.setMinimumWidth(222)
        self.status.setAlignment(Qt.AlignRight|Qt.AlignVCenter);speeds.addWidget(self.status)
        layout.addLayout(speeds);self.speed_changed()
        self.timer=QTimer(self);self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick);self.timer.start(40)
        self._key_filter=ManualKeyFilter()
        self._key_diag=KeyEventDiagnostics()
        self._release_timer=QTimer(self)
        self._release_timer.setSingleShot(True)
        self._release_timer.setTimerType(Qt.PreciseTimer)
        self._release_timer.timeout.connect(self._flush_pending_release)
        self.router=PageKeyboardFilter(ui,keys=self.MOVES,press=self.route_press,
            release=self.route_release,stop=self.stop_on_focus)
        # First check the Atlas interlocks, then route each event exactly once.
        QApplication.instance().removeEventFilter(self.router)
        QApplication.instance().installEventFilter(self)
        self.tick()
    def light(self):
        self.ui.scene.request()
        for key,box in self.caps.items():
            box.setStyleSheet(('background:#61f1cc;color:#082031;' if key in self.pressed else
                               'background:#172d3f;color:#81dfd0;')+'border-radius:5px;')
    def prepare_adjust(self):
        if self.arm and (self.pressed or self.d.get('held')):self.pause('调速停车 · 请松键后再按')
    def speed_changed(self,*_):
        self.prepare_adjust()
        self.v.setText('%.2f m/s'%(self.linear.value()/100))
        self.w.setText('%.2f rad/s'%(self.angular.value()/100))
    def session_ok(self):
        u=self.ui;f=u.f
        return bool(f.active and f.frames and f.odom>=4 and not u.finishing and not u.after_save
                    and not u.shutting and u.fresh and f.reader.poll() is None and not f.error
                    and not any(p.poll() is not None for p in f.jobs))
    def mapping(self):
        f=self.ui.f;now=time.monotonic()
        return self.session_ok() and now-f.pose_time<.45 and now-f.last<1.10 and now-f.scan.received<.45
    def foreground(self):
        return self.ui.isActiveWindow() and not self.ui.isMinimized() and QApplication.activeModalWidget() is None
    def connected(self):
        return self.conn is not None and time.monotonic()-self.d.get('t',0)<.30
    def ready(self):
        return self.connected() and self.d.get('ready') and self.mapping() and self.foreground()
    def choose(self,on):
        if not on or not self.ready():
            self.cancel('键盘已关闭');return
        if not self.keys.bind_session():
            self.cancel('请检查远程桌面连接');return
        self.begin_arm()
    def begin_arm(self):
        retired=self.wait_arm
        self.wait_arm=0;self.wait_ready=False
        self.nextarm+=1;self.arm=self.nextarm
        self.note='';self.until=0;self.armed_at=time.monotonic()
        self.pressed.clear();self.scans.clear();self.light();self.transmit(retired)
    def standby(self,why):
        """Remember only the user's UI selection. Retire the old arm immediately."""
        if (not self.arm or self.d.get('dock') or not self.foreground() or
                not self.connected() or not self.keys.alive() or not self.session_ok()):
            self.cancel(why);return
        self.wait_arm,self.arm=self.arm,0
        self.wait_at=time.monotonic();self.up_since=None;self.wait_ready=False
        self.wait_epoch=getattr(self.ui.f,'epoch',None)
        self.pause(why)
        print(time.strftime('%F %T'),'键盘待机',why,flush=True)
    def wait_fault(self,d):
        # Only the exact arm we retired can acknowledge this stop. A changed
        # guard, dock transition, unknown fault or safety trip revokes intent.
        if d.get('standby_fault'):return d['standby_fault']
        # The stop may be queued just after our neutral arm handshake.
        # An older neutral report cannot confirm that stop or permit a key.
        if (type(d.get('used')) is int and 0<=d['used']<self.wait_arm and
                d.get('arm')==0 and d.get('held') is False and d.get('ready') is True and
                d.get('dock') is False and d.get('t',0)<=self.wait_at and
                time.monotonic()-self.wait_at<=.5):
            return ''
        if d.get('dock') or d.get('used')!=self.wait_arm or d.get('arm') not in (0,self.wait_arm):
            return '底盘状态已变化'
        if not d.get('ready') and d.get('reason')!='等待底盘停稳':
            return d.get('reason') or '底盘未就绪'
        if not d.get('arm') and d.get('stop_reason')!='键盘已关闭':
            if not (d.get('coasting') and d.get('stop_reason')=='底盘仍在移动'):
                return d.get('stop_reason') or '驾驶已解除'
        return ''
    def check_standby(self,now):
        d=self.d
        if not self.foreground():return self.cancel('建图窗口失去焦点')
        if not self.connected():return self.cancel('底盘心跳中断')
        if not self.keys.alive():return self.cancel('远程桌面连接中断')
        if not self.session_ok() or self.wait_epoch is not getattr(self.ui.f,'epoch',None):
            return self.cancel('建图数据中断')
        fault=self.wait_fault(d)
        if fault:return self.cancel(fault)
        if (d.get('arm') or d.get('held')) and now-self.wait_at>.5:
            return self.cancel('未确认停车')
        if not self.mapping() and now-self.wait_at>.75:return self.cancel('建图数据中断')
        if not d.get('ready') and now-self.wait_at>3.:return self.cancel('底盘未停稳')
        # Never queue a press through a stop. Require a fresh guard report,
        # a physical all-up interval and then a separate non-repeat key event.
        self.wait_ready=False
        if (d.get('used')!=self.wait_arm or not self.ready() or d.get('arm') or
                d.get('held') or d['t']<=self.wait_at):
            self.up_since=None;return
        physical=self.keys.dock_state()
        if physical is None:return self.cancel('无法确认按键，请重新启用')
        if physical or self.blocked:
            self.up_since=None;return
        if self.up_since is None:self.up_since=now
        self.wait_ready=now-self.up_since>=.08
    def pause(self,why):
        self._release_timer.stop()
        self._key_filter.clear()
        self.router.held.clear()
        self.blocked.update(self.scans)
        self.pressed.clear();self.scans.clear();self.light()
        if why:self.note=why;self.until=time.monotonic()+2.5
        self.transmit()
    def cancel(self,why=''):
        active=bool(self.arm or self.wait_arm)
        self.wait_arm=0;self.wait_ready=False
        self.arm=0;self.keys.unbind()
        self.switch.setChecked(False);self.switch.setText('键盘驾驶')
        self.pause(why)
        if active:print(time.strftime('%F %T'),'解除驾驶',why or '退出或结束建图',flush=True)
    def transmit(self,retired=0):
        if self.conn is None:return
        self.seq+=1
        keys=set(self.pressed)
        if self.arm and self.d.get('dock') and keys=={'W'}:
            physical=self.keys.dock_state()
            if physical is None or self.scans.get('W')!=self.keys.code('W',0):
                self.cancel('无法核对 W 键，请检查键盘映射');return
            if 'W' not in physical:
                self.pause('已松开 W · 请重新按键');return
            # Physical keys may veto an already active W, never initiate motion.
            keys.update(physical)
        data=[self.seq,time.monotonic(),self.arm,''.join(sorted(keys)),
              self.linear.value()/100,self.angular.value()/100]
        if retired:data.append(retired)
        try:self.conn.send(json.dumps(data).encode())
        except OSError:self.drop()
    def drop(self):
        if self.conn:self.conn.close()
        self.conn=None;self.d={};self.retry=time.monotonic()+3
        if self.arm or self.wait_arm:self.cancel('底盘连接中断')
    def tick(self):
        now=time.monotonic()
        if self.conn is None and not self.dead and now>=self.retry and (self.child is None or self.child.poll() is not None):
            try:self.conn,self.child=spawn_watch()
            except OSError:self.drop()
        if self.conn is not None:
            try:
                for _ in range(32):
                    raw=self.conn.recv(2048)
                    if not raw:self.drop();break
                    self.d=json.loads(raw)
                    if self.wait_arm:
                        fault=self.wait_fault(self.d)
                        if fault:self.cancel(fault)
            except BlockingIOError:pass
            except (OSError,ValueError):self.drop()
        d=self.d
        if self.arm or self.wait_arm:
            for key,code in list(self.blocked.items()):
                if not self.keys.held([code]):self.blocked.pop(key,None)
        if self.wait_arm:self.check_standby(now)
        if self.arm:
            if not self.connected():self.cancel('底盘心跳中断')
            elif d.get('used',0)>=self.arm and d.get('arm')!=self.arm:
                reason=d.get('stop_reason') or d.get('reason','已解除驾驶')
                if (d.get('used')==self.arm and d.get('arm')==0 and d.get('coasting') and not d.get('standby_fault')
                        and reason=='底盘仍在移动' and (d.get('ready') or d.get('reason')=='等待底盘停稳')):
                    self.standby('松键后等待停稳')
                else:
                    self.cancel(reason);self.until=now+6
            elif not d.get('ready'):self.cancel(d.get('reason','底盘未就绪'))
            elif not self.foreground():self.cancel('建图窗口失去焦点')
            elif not self.keys.alive():self.cancel('远程桌面连接中断')
            elif not self.mapping():self.standby('建图数据延迟')
            elif now-self.armed_at>.5 and d.get('arm')!=self.arm:self.cancel('启用超时')
            elif self.pressed:
                # A normal paired release goes through the navigation page timer.
                self._flush_pending_release()
                down=self.keys.held(self.scans.values()) if self.pressed else True
                if down is False and self._key_filter.pending_count and not d.get('dock'):
                    # Do not refresh a physically uncertain command. The one-shot
                    # timer resolves it within the navigation page release window.
                    return
                if down is False or (down is None and any(now-t>1.15 for t in self.pressed.values())):
                    self.pause('已停车 · 请松键后再按')
        self.transmit()
        on=bool(self.arm and d.get('arm')==self.arm)
        self.switch.setEnabled(bool(self.arm or self.wait_arm or self.ready()))
        title='已启用' if on else '连接中' if self.arm else '键盘待机' if self.wait_arm else '键盘驾驶'
        if self.switch.text()!=title:
            self.switch.setText(title);self.ui.scene.request()
        self.switch.setChecked(bool(self.arm or self.wait_arm))
        if not self.connected():text='底盘连接中'
        elif self.wait_arm:
            if not self.mapping():text='等待建图数据 · 请松键'
            elif not d.get('ready') or d.get('arm') or d.get('held'):text='等待底盘停稳 · 请松键'
            elif not self.wait_ready:text='请松开全部方向键'
            else:text='已停稳 · 重新按方向键驾驶'
        elif not d.get('ready'):text=d.get('reason','等待底盘')
        elif on and d.get('dock_phase') in ('cancelling','blocked','settle'):text=d.get('dock_hint')
        elif now<self.until:text=self.note
        elif not self.mapping():text='底盘在线 · 建图后可控制'
        elif d.get('dock'):text=d.get('dock_hint') if on else '充电桩 · 启用后按住 W 离桩'
        elif on:
            x,y,w=d['speed'];text='实测 %.2f m/s  ·  %.2f rad/s'%(math.hypot(x,y),abs(w))
        elif not self.foreground():text='窗口未激活'
        else:text='底盘就绪 · 点击键盘驾驶'
        if self.status.text()!=text:
            self.status.setText(text)
            self.status.setToolTip(text)
            if on:self.ui.scene.request()
        style='color:'+ (MINT if on else MUTED if d.get('ready') else '#ffbe90')+';'
        if self.status.styleSheet()!=style:self.status.setStyleSheet(style)
    def eventFilter(self,obj,e):
        k=e.type()
        if not (self.arm or self.wait_arm):
            if k==QEvent.KeyRelease and not e.isAutoRepeat():self.blocked.pop(MOTION.get(e.key()),None)
            return False
        if ((obj is self.ui and k in (QEvent.WindowDeactivate,QEvent.Hide,QEvent.Close))
            or k==QEvent.ApplicationDeactivate or (k==QEvent.ApplicationStateChange and
             QApplication.applicationState()!=Qt.ApplicationActive)):
            self.cancel('建图窗口失去焦点');return False
        if k not in (QEvent.KeyPress,QEvent.KeyRelease):
            if (k==QEvent.FocusOut and isinstance(obj,QWidget) and obj.window() is self.ui
                    and (obj is not self.ui or (hasattr(e,'reason') and e.reason() in
                         (Qt.MouseFocusReason,Qt.TabFocusReason,Qt.BacktabFocusReason)))
                    and self.foreground()):
                if self.arm and (self.pressed or self.d.get('held')):self.standby('窗口内切换焦点')
                return False
            return self.router.eventFilter(obj,e) if k in (QEvent.FocusOut,QEvent.ShortcutOverride) else False
        if e.key() in STOP:
            if k==QEvent.KeyPress:self.cancel('已发送停车请求')
            return True
        if k==QEvent.KeyPress and e.modifiers()&(Qt.ControlModifier|Qt.AltModifier|Qt.MetaModifier):
            self.cancel('快捷键已解除驾驶');return False
        if k==QEvent.KeyRelease and not e.isAutoRepeat():
            self.blocked.pop(MOTION.get(e.key()),None)
        if e.isAutoRepeat() and k==QEvent.KeyPress and MOTION.get(e.key()) in self.pressed:
            self.pressed[MOTION[e.key()]]=time.monotonic()
        return self.router.eventFilter(obj,e)
    def stop_on_focus(self):
        if self.wait_arm or (self.arm and (self.pressed or self.d.get('held'))):
            self.cancel('键盘焦点已移开')
    def route_release(self,e):
        key=MOTION[e.key()]
        if self.d.get('dock') and (key!='W' or self.keys.dock_state()!={'W'}):
            # A confirmed physical release at the dock must cancel immediately.
            self._key_filter.immediate_release(e.key())
            self._apply_pressed_motion()
            return
        self.keyReleaseEvent(e)
    def route_press(self,e):
        key=MOTION[e.key()]
        if self.wait_arm:
            valid=self.wait_ready
            self.up_since=None;self.wait_ready=False
            if (not valid or e.isAutoRepeat() or not self.ready() or not self.keys.alive() or
                    self.wait_epoch is not getattr(self.ui.f,'epoch',None) or
                    self.linear.isSliderDown() or self.angular.isSliderDown() or
                    self.keys.dock_state()!={key} or self.keys.code(key,e.nativeScanCode())!=self.keys.code(key,0)):
                return True
            self.begin_arm()
            if not self.arm:return True
        # choose() queued a neutral packet first on the ordered socket.
        # Keep a fresh press made before the initial acknowledgement.
        early=(self.d.get('used',0)<self.arm and
               time.monotonic()-self.armed_at<.18)
        if not self.ready() or (self.d.get('arm')!=self.arm and not early):return True
        if e.isAutoRepeat() and key not in self.pressed:return True
        if key in self.blocked:return True
        if self.linear.isSliderDown() or self.angular.isSliderDown():return True
        if not e.isAutoRepeat():
            code=self.keys.code(key,e.nativeScanCode())
            if not self.keys.alive():
                self.cancel('远程桌面连接中断');return True
            held=self.keys.held([code])
            if held is False:return True
            if self.d.get('dock'):
                if held is not True:
                    self.cancel('无法确认离桩按键');return True
                # One physical W scan can arrive twice under different logical
                # names. Suppress only a duplicate of an already verified W.
                if (key!='W' and set(self.pressed)=={'W'} and
                    code==self.scans.get('W')==self.keys.code('W',0) and
                    self.keys.dock_state()=={'W'}):
                    print(time.strftime('%F %T'),'离桩 W 重复扫描码',key,flush=True)
                    return True
            self.scans[key]=code;self.until=0
        self.keyPressEvent(e)
        if key in self.pressed:self.pressed[key]=time.monotonic()
        return True
    def close(self):
        self.dead=True;self.timer.stop()
        QApplication.instance().removeEventFilter(self)
        self.cancel();self.router.close();self._key_diag.close()
        self.drop();self.keys.close()
        if self.child is not None:
            try:self.child.wait(timeout=1.5)
            except subprocess.TimeoutExpired:self.child.terminate()
