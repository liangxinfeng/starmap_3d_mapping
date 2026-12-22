#!/usr/bin/python3
import sys,os,signal,time,datetime,json,threading,math,fcntl,shutil
from PyQt5.QtCore import Qt,QTimer,QUrl,QSize
from PyQt5.QtGui import QIcon,QDesktopServices,QPixmap
from PyQt5.QtWidgets import QApplication,QMainWindow,QWidget,QLabel,QHBoxLayout,QVBoxLayout,QPushButton,QMessageBox,QFrame,QSizePolicy
from runtime import *
from view import Scene,MINT,MUTED,WHITE,font
from keyboard import Keyboard
from hybrid_ui import Hybrid
from display_ground import install_ground_filter
from concurrent.futures import Future

CSS="""
QMainWindow, QWidget {background:#091420;color:#edf6ff;}
QLabel {background:transparent;}
QWidget#header {background:#0c1927;border-bottom:1px solid #233647;}
QWidget#panel {background:#0c1927;border-top:1px solid #233647;}
QPushButton {background:#142738;color:#e2edf6;border:1px solid #294055;border-radius:10px;padding:0px 15px;}
QPushButton:hover {background:#1c3549;border-color:#4e8194;}
QPushButton:pressed {background:#20425a;}
QPushButton:checked {background:#123537;color:#7dfbdd;border-color:#28675f;}
QPushButton#go {background:#66f1cf;color:#062129;border:0;}
QPushButton#go:hover {background:#9effe7;}
QPushButton#stop {background:#432935;color:#ffb8a8;border-color:#865047;}
QPushButton#stop:hover {background:#553642;}
QPushButton:disabled,QPushButton#go:disabled,QPushButton#stop:disabled {background:#152434;color:#688398;border:1px solid #233648;}
QToolTip {background:#153040;color:white;}
"""
class Window(QMainWindow):
    def __init__(self,f):
        super().__init__();self.f=f;self.frozen=False;self.fresh=False
        self.pending=None;self.finishing=False;self.final=None;self.note='';self.until=0
        self.snapshot_job=None
        self.retry=0;self.last_secs=0;self.stop_reason='';self.shutting=False;self.after_save=False
        self.setWindowTitle('云图 · 三维激光建图（测试）')
        self.setWindowIcon(QIcon(str(ICON)))
        self.setMinimumSize(820,620)
        wrap=QWidget();self.setCentralWidget(wrap);box=QVBoxLayout(wrap);box.setContentsMargins(0,0,0,0);box.setSpacing(0)
        def tag(txt,size,color=WHITE,bold=False,mono=False):
            x=QLabel(txt);x.setFont(font(size,bold,mono));x.setStyleSheet('color:'+color+';');return x
        def button(txt,func,ht=46,tip=''):
            x=QPushButton(txt);x.setFont(font(16,True));x.setFixedHeight(ht);x.clicked.connect(func);x.setCursor(Qt.PointingHandCursor)
            if tip:x.setToolTip(tip)
            return x
        head=QWidget();head.setObjectName('header')
        bar=QHBoxLayout(head);bar.setContentsMargins(14,10,14,10);bar.setSpacing(7)
        icon=QLabel();icon.setPixmap(self.windowIcon().pixmap(QSize(54,54)));bar.addWidget(icon)
        text=QVBoxLayout();text.setSpacing(0)
        text.addWidget(tag('云图  ·  混合建图（测试）',22,WHITE,True))
        text.addWidget(tag('C L O U D   A T L A S',12,MINT,True,True));bar.addLayout(text);bar.addStretch()
        self.drive_mode=tag('独立驾驶',14,MINT,True)
        self.drive_mode.setToolTip('键盘驾驶独占底盘。充电时仅支持按住 W 请求原厂离桩。导航、遥操或安全锁定时禁止驾驶。')
        bar.addWidget(self.drive_mode)
        self.health=tag('连接中',15,MUTED,True);bar.addWidget(self.health)
        bar.addSpacing(10);self.clock=tag('00:00:00',23,WHITE,True,True);bar.addWidget(self.clock)
        bar.addSpacing(8);self.open_btn=button('地图目录',self.open_maps,42);bar.addWidget(self.open_btn)
        box.addWidget(head)
        self.scene=Scene(self)
        install_ground_filter(self.scene)
        split=QHBoxLayout();split.setSpacing(2);box.addLayout(split,1)
        self.hybrid=Hybrid(self,bar,split,button)
        panel=QWidget();panel.setObjectName('panel')
        bottom=QVBoxLayout(panel);bottom.setContentsMargins(24,10,24,15);bottom.setSpacing(9)
        stats=QHBoxLayout();stats.setSpacing(6);self.values=[]
        for i,title in enumerate(['雷达  Hz','惯导  Hz','每帧点数','关键帧','轨迹  m','显示延时  ms']):
            if i:
                line=QFrame();line.setFixedSize(1,43);line.setStyleSheet('background:#20374a');stats.addWidget(line);stats.addSpacing(12)
            col=QVBoxLayout();col.setSpacing(3)
            col.addWidget(tag(title,14,MUTED))
            a=tag('—',23,MINT if i<2 else WHITE,True,True);col.addWidget(a)
            if i==5:a.setToolTip('扫描时间戳到本机绘制完成的耗时，不含远程传输')
            self.values.append(a);stats.addLayout(col,1)
        bottom.addLayout(stats)
        row=QHBoxLayout();row.setSpacing(9)
        self.topbutton=button('俯视',self.scene.top)
        self.cut=button('隐藏顶棚',self.toggle,46,'隐藏地图高度 2.35 米以上的点，仅影响显示')
        self.cut.setCheckable(True);self.cut.setChecked(True)
        self.follow=button('跟随',self.change_follow);self.follow.setCheckable(True);self.follow.setChecked(True)
        self.home=button('复位',self.reset_view)
        self.plus=button('＋',lambda:self.zoom_view(1.2));self.minus=button('−',lambda:self.zoom_view(1/1.2))
        for v in [self.plus,self.minus]:v.setFixedWidth(48)
        self.tint=button('高度融合',self.next_mode,46,'同一高度使用相同色系，实时扫描略亮。点击切换距离着色或仅看地图。')
        self.clean=button('静态地图',self.toggle_clean,46,'已建地图按激光穿透证据清除动态残影。实时扫描仍显示行人。点击对照原图。')
        self.clean.setCheckable(True);self.clean.setChecked(True)
        for b in [self.topbutton,self.home,self.follow,self.cut,self.clean,self.tint,self.minus,self.plus]:row.addWidget(b)
        row.addStretch()
        self.help=tag('左键旋转   /   右键平移   /   滚轮缩放',14,MUTED);row.addWidget(self.help)
        bottom.addLayout(row)
        self.keyboard=Keyboard(self,bottom,tag,button)
        self.msg=tag('',15,MUTED);self.msg.setWordWrap(True);self.msg.setMinimumHeight(25)
        self.folder=tag('AIRY  96    /    SUPERLIO   +   RPGO',13,MUTED,False,True)
        act=QHBoxLayout();act.setSpacing(12)
        stack=QVBoxLayout();stack.setSpacing(3);stack.addWidget(self.msg);stack.addWidget(self.folder)
        act.addLayout(stack,1)
        self.save=button('保存快照',self.snapshot,58,'保存当前优化点云，继续建图');self.save.setMinimumWidth(132)
        self.go=button('开始建图',self.primary,58);self.go.setObjectName('go');self.go.setMinimumWidth(182);self.go.setFont(font(18,True))
        act.addWidget(self.save);act.addWidget(self.go);bottom.addLayout(act);box.addWidget(panel)
        self.visual_state=None
        self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(100)
        self.tick()
    def resizeEvent(self,e):
        if hasattr(self,'help'):
            self.help.setVisible(e.size().width()>=1110)
            self.drive_mode.setVisible(e.size().width()>=1160)
            self.clock.setVisible(e.size().width()>=1010)
        super().resizeEvent(e)
    def next_mode(self):
        self.scene.mode=(self.scene.mode+1)%(3 if self.f.active else 2)
        self.tint.setText(('高度融合','距离着色','仅看地图')[self.scene.mode])
        self.scene.request()
    def toggle(self,v):self.scene.cut=v;self.scene.request()
    def toggle_clean(self,v):
        self.scene.clean=v;self.scene.request()
        if not self.finishing and not self.snapshot_job and not self.pending:
            self.tell('静态地图   ·   实时扫描仍显示移动物体' if v else '原始点云   ·   包含经过的物体',3)
    def zoom_view(self,factor):
        if self.hybrid.mode==1:self.hybrid.view.scale(factor)
        else:self.scene.scale(factor)
    def reset_view(self):
        self.hybrid.view.home();self.scene.home();self.follow.setChecked(True)
    def change_follow(self,v):self.scene.follow=v;self.scene.pan[:]=0;self.scene.anchor=None;self.scene.request()
    def open_maps(self):
        self.keyboard.cancel()
        folder=self.f.folder if self.f.active or self.frozen else ROOT/'maps'
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(folder))):self.tell(str(folder))
    def tell(self,s,ttl=5):
        self.note=s;self.until=time.monotonic()+ttl;self.msg.setText(s);print(datetime.datetime.now(),s,flush=True)
    def primary(self):
        if self.finishing or self.hybrid.busy():return
        if self.f.active:self.stop();return
        if not self.fresh:
            if self.f.reader.poll() is not None:self.f.open_reader()
            self.tell('正在重新连接 Airy');return
        if self.frozen:
            self.hybrid.view.clear();self.frozen=False;self.f.reset();self.last_secs=0;self.until=0
            if self.scene.mode==2:self.scene.mode=0
            self.reset_view();self.tick();return
        if not self.f.status['still']:self.tell('请先让机器人保持静止 2 秒');return
        try:
            if shutil.disk_usage(ROOT).free<1024**3:raise RuntimeError('磁盘可用空间不足 1 GB')
            self.until=0;self.stop_reason='';self.reset_view()
            self.hybrid.view.clear()
            self.f.begin()
            self.tick()
            print('START',self.f.folder)
        except Exception as e:
            if self.f.active:self.stop(str(e))
            self.tell('无法启动建图  '+str(e))
    def snapshot(self):
        if not self.f.active or self.finishing or self.pending or self.snapshot_job:return
        if not self.f.client.service_is_ready():self.tell('地图服务尚未就绪');return
        self.pending=self.f.client.call_async(Trigger.Request());self.sent=time.monotonic()
        self.tell('正在写入优化点云…',30);self.save.setEnabled(False)
    def stop(self,why=''):
        self.keyboard.cancel()
        if self.finishing or not self.f.active:return
        if self.pending or self.snapshot_job:
            self.after_save=True;self.stop_reason=why;return
        self.stop_reason=why;self.finishing=True;self.final=None
        self.save.setEnabled(False);self.go.setEnabled(False)
        self.go.setText('保存中…');self.msg.setText('正在写入地图、位姿与关键帧…')
        self.last_secs=int(time.monotonic()-self.f.start_time)
        def done():
            try:self.final=(self.f.finish(),pcd_count(self.f.file))
            except Exception as e:self.final=([1],0);print('STOP ERROR',e)
        threading.Thread(target=done,daemon=True).start()
    def tick(self):
        now=time.monotonic();f=self.f;st=f.status
        self.fresh=now-f.last<1.5 and bool(st.get('pts')) and f.reader.poll() is None and not f.error
        if self.pending and (self.pending.done() or now-self.sent>120):
            try:
                if not self.pending.done():raise RuntimeError('服务响应超时')
                r=self.pending.result()
                if not r.success or not pcd_count(f.file):raise RuntimeError(r.message[:50])
                snap=f.folder/datetime.datetime.now().strftime('snapshot_%H%M%S_%f.pcd')
                link_new(f.file,snap)
                static=f.file.parent/'map_static.pcd'
                if not pcd_count(static) or static.stat().st_mtime_ns<f.file.stat().st_mtime_ns:
                    raise RuntimeError('已保留原始快照，未收到静态地图')
                static_snap=snap.with_name(snap.stem+'_static.pcd')
                link_new(static,static_snap)
                frames=tuple(f.live_filter.frames)
                job=Future()
                def save_copy():
                    try:job.set_result(denoise.export(static_snap,frames=frames,dest=snap.with_name(snap.stem+'_clean.pcd'))[0])
                    except Exception as error:job.set_exception(error)
                threading.Thread(target=save_copy,name='snapshot-filter',daemon=True).start()
                self.snapshot_job=job
                self.tell('原始快照已保存，正在生成净化副本…',30)
            except Exception as e:self.tell('保存失败   '+str(e))
            self.pending=None
        if self.snapshot_job and self.snapshot_job.done():
            try:
                info=self.snapshot_job.result()
                self.tell('快照已保存   ·   净化后 {:,} 点   ·   原图已保留'.format(info['kept']))
            except Exception as error:
                print('SNAPSHOT FILTER failed',repr(error),flush=True)
                self.tell('已保存原始快照，净化失败，请检查日志',15)
            self.snapshot_job=None
        if self.after_save and not self.pending and not self.snapshot_job:
            self.after_save=False;self.stop(self.stop_reason)
        if self.finishing and self.final is not None:
            codes,n=self.final
            print('STOP',codes,n,'ODOM',f.odom,'KEYFRAMES',f.frames,'RANGE',np.ptp(f.bounds,axis=0) if f.bounds else None)
            self.finishing=False;self.frozen=bool(n or f.frames)
            self.until=0
            if self.stop_reason:self.tell(self.stop_reason+('，已保留地图' if n else '，请检查日志'),20)
            elif not n or any(codes):self.tell('地图未完整保存，请检查本次会话日志',25)
            elif f.saved_stats:
                info=f.saved_stats
                if info.get('fusion',{}).get('fallback'):
                    self.tell('已按基础模式保存   ·   {:,} 点   ·   原图已保留'.format(info['kept']),30)
                else:
                    self.tell('融合完成   ·   {:,} 点   ·   原图压缩校验通过'.format(info['kept']),30)
            else:self.tell(f'原图已归档   ·   {n:,} 点，净化失败，请检查日志',30)
            if n and not any(codes) and f.saved_stats and not self.stop_reason:
                self.hybrid.generate(f.folder)
            elif self.shutting:QTimer.singleShot(50,self.close)
        active=f.active
        if active and not self.finishing:
            self.last_secs=int(now-f.start_time)
            if not self.fresh:self.stop('传感器连接中断')
            elif any(p.poll() is not None for p in f.jobs):self.stop('建图进程意外结束')
            elif not f.frames and not st.get('still'):self.stop('初始化期间检测到运动')
            elif not f.frames and now-f.start_time>10:self.stop('初始化超时')
            elif f.frames and now-f.pose_time>2:self.stop('里程计更新中断')
            elif shutil.disk_usage(ROOT).free<512*1024**2:self.stop('磁盘空间不足')
        if self.finishing:
            title='正在归档';desc='正在写入地图、位姿与关键帧…';bt='保存中…'
        elif not self.fresh:
            title='传感器离线' if now-f.opened>3 else '正在连接'
            desc='检查 Airy 数据源，点击重连' if now-f.opened>3 else '正在读取雷达与惯导数据…';bt='重新连接'
        elif active:
            title='建图中' if f.frames else '初始化'
            desc='三维隐藏地面   ·   二维实时与保存均为 10 cm' if f.frames else '请保持静止，正在对齐重力方向'
            bt='结束并保存'
        elif self.frozen:title='已结束';desc='地图已停止更新，点击地图目录查看';bt='返回预览'
        else:
            title='传感器在线';desc='点击开始后，请保持静止，直到显示“建图中”' if st.get('still') else '请让机器人保持静止约 2 秒'
            bt='开始建图'
        self.health.setText('●  '+title)
        style='color:'+ (MINT if self.fresh else '#ffc780')+';'
        if self.health.styleSheet()!=style:self.health.setStyleSheet(style)
        self.msg.setText(self.note if now<self.until and not self.finishing else desc)
        style='color:'+ (MINT if now<self.until else WHITE)+';'
        if self.msg.styleSheet()!=style:self.msg.setStyleSheet(style)
        self.folder.setText(f.folder.name if active or self.frozen or self.finishing else 'AIRY  96    /    SUPERLIO   +   RPGO')
        if self.go.text()!=bt:self.go.setText(bt)
        kind='stop' if active else 'go'
        if self.go.objectName()!=kind:
            self.go.setObjectName(kind);self.go.style().unpolish(self.go);self.go.style().polish(self.go)
        self.go.setEnabled(not self.finishing and not self.after_save and bool(active or self.frozen or (st.get('still') if self.fresh else f.reader.poll() is not None)))
        self.save.setEnabled(active and not self.finishing and not self.pending and not self.snapshot_job and f.frames>0)
        t=self.last_secs
        self.clock.setText('%02d:%02d:%02d'%(t//3600,(t//60)%60,t%60))
        sc=self.scene
        scan=f.scan if active or self.frozen or self.finishing else f.preview_scan
        delayed=not scan.stamp or now-scan.received>.45
        mode=0 if self.frozen or self.finishing else sc.mode
        visible=(active,self.frozen,self.finishing,self.fresh,delayed,mode)
        if visible!=self.visual_state:
            self.visual_state=visible;sc.request()
            self.tint.setText('地图高度' if self.frozen or self.finishing else ('高度融合','距离着色','仅看地图')[mode])
            self.tint.setEnabled(not self.frozen and not self.finishing)
        lag='—' if self.hybrid.mode==1 or self.finishing or self.frozen or delayed or sc.display_ms is None or mode==2 else str(sc.display_ms)
        vals=[f"{st['hz']:.1f}",f"{st['imu']:.0f}",f"{st['pts']:,}",str(f.frames),f'{f.dist:.2f}',lag] if self.fresh else ['—']*6
        for a,b in zip(self.values,vals):
            if a.text()!=b:a.setText(b)
        self.hybrid.update(now)
    def closeEvent(self,event):
        self.keyboard.cancel()
        if self.hybrid.busy():
            self.hybrid.closing=True;event.ignore();return
        self.hybrid.disconnect()
        if self.f.active or self.finishing:
            self.shutting=True;event.ignore();self.stop()
        else:event.accept()

def main():
    app=QApplication(['cloud_atlas']);app.setStyle('Fusion');app.setStyleSheet(CSS)
    app.setFont(font(15));app.setApplicationName('cloud_atlas')
    lock=(STATEDIR/'ui.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        QMessageBox.information(None,'云图','建图界面已打开，请切换到现有窗口。');return 1
    f=Feed();win=None
    try:
        win=Window(f)
        signal.signal(signal.SIGINT,lambda *_:win.close());signal.signal(signal.SIGTERM,lambda *_:win.close())
        if '--verify' in sys.argv:
            from verify_ui import automate
            automate(win,app)
        else:win.showMaximized()
        return app.exec_()
    finally:
        if win is not None:
            win.hybrid.end_session()
            win.keyboard.close()
        f.close()

if __name__=='__main__':sys.exit(main())
