#!/usr/bin/python3
"""Independent mapping console with focused keyboard teleop and a 3D view."""
import os,sys,json,time,signal,subprocess,fcntl,datetime,math,uuid
from pathlib import Path
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import numpy as np
from PyQt5 import QtWidgets as W,QtCore as C,QtGui as G
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import PoseStamped
from starmap_3d_mapping.srv import BackendCommand
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory

from airy_view import MapView
from airy_self_view import SelfFilterView
from airy_drive import valid_chassis_odom
from control_center_chassis_guard import ManualKeyFilter

class Console(W.QMainWindow):
    def __init__(self):
        super().__init__();self.setWindowTitle('星图三维建图');self.resize(1280,960)
        self.backend_state={};self.backend_seen=0.;self.backend_future=None;self.last_job=''
        self.sensor_healthy=False;self.last_chassis=-1e9
        self.proc=None;self.rviz=None;self.logfile=None;self.logread=None;self.future=None;self.stop_at=None;self.last_odom=0.;self.last_sensor=0.;self.outdir=None;self.started=0.
        self.drive_session=uuid.uuid4().hex;self.drive_seq=0;self.drive_keys=ManualKeyFilter();self.drive_proc=None;self.drive_status_time=0.;self.drive_log=None
        self.drive_pending=False;self.drive_ready=False;self.drive_deadline=0.;self.drive_arm_seq=0;self.drive_enable_seq=0
        self.release_timer=C.QTimer(self);self.release_timer.setSingleShot(True);self.release_timer.timeout.connect(self.flush_drive_release)
        self.node=Node('airy_mapping_test_ui')
        self.drive_pub=self.node.create_publisher(String,'/airy_fast_lio/drive_intent',1)
        self.node.create_subscription(String,'/airy_fast_lio/drive_status',self.on_drive_status,1)
        self.node.create_subscription(String,'/airy_fast_lio/sensor_status',self.on_sensor,10)
        self.node.create_subscription(Odometry,'/airy_fast_lio/Odometry',self.on_odom,10)
        self.node.create_subscription(Odometry,'/topic_gv_wheel_odom_0_345',self.on_chassis,qos_profile_sensor_data)
        self.node.create_subscription(PointCloud2,'/airy_fast_lio/optimized_map',self.on_cloud,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(String,'/airy_fast_lio/backend_status',self.on_backend,1)
        self.node.create_subscription(PoseStamped,'/airy_fast_lio/global_pose',self.on_global_pose,1)
        self.node.create_subscription(RosPath,'/airy_fast_lio/optimized_path',self.on_global_path,1)
        self.backend_client=self.node.create_client(BackendCommand,'/airy_fast_lio/backend_command')
        self.save_client=self.node.create_client(Trigger,'/airy_fast_lio/map_save')
        root=W.QWidget();self.setCentralWidget(root);layout=W.QVBoxLayout(root);layout.setContentsMargins(20,16,20,16);layout.setSpacing(8)
        title=W.QLabel('星图三维建图');title.setObjectName('title');layout.addWidget(title)
        subtitle=W.QLabel('StarMap  /  FAST-LIO2 + 关键帧回环 + 三维重定位');subtitle.setObjectName('muted');layout.addWidget(subtitle)
        mode_row=W.QHBoxLayout();self.mode_box=W.QComboBox();self.mode_box.addItems(['新建三维地图','使用已有地图定位']);mode_row.addWidget(self.mode_box)
        self.map_path=W.QLineEdit();self.map_path.setPlaceholderText('定位时选择完整地图 manifest.json');self.map_path.setReadOnly(True);mode_row.addWidget(self.map_path,1)
        self.choose_btn=W.QPushButton('选择地图');self.choose_btn.clicked.connect(self.choose_map);mode_row.addWidget(self.choose_btn)
        self.loop_check=W.QCheckBox('回环优化');self.loop_check.setChecked(True);self.loop_check.toggled.connect(self.change_loop);mode_row.addWidget(self.loop_check);layout.addLayout(mode_row)
        algorithm_row=W.QHBoxLayout();algorithm_row.addWidget(W.QLabel('定位 / 重定位算法'))
        self.algorithm_box=W.QComboBox();self.algorithm_box.addItem('Context · Scan Context（默认）','context_localization');self.algorithm_box.addItem('Plane · 平面特征','plane_localization');algorithm_row.addWidget(self.algorithm_box)
        algorithm_hint=W.QLabel('停止后切换；两套算法均使用八叉树NDT跟踪');algorithm_hint.setObjectName('muted');algorithm_row.addWidget(algorithm_hint,1);layout.addLayout(algorithm_row)
        backend_row=W.QHBoxLayout();self.backend_label=W.QLabel('关键帧 0 · 回环 0 · 等待启动');self.backend_label.setWordWrap(True);backend_row.addWidget(self.backend_label,1)
        self.reloc_btn=W.QPushButton('重新搜索位置');self.reloc_btn.clicked.connect(lambda:self.backend_command('relocalize'));backend_row.addWidget(self.reloc_btn)
        self.seed_btn=W.QPushButton('手动重定位');self.seed_btn.clicked.connect(self.manual_seed);backend_row.addWidget(self.seed_btn);layout.addLayout(backend_row)
        row=W.QHBoxLayout();self.state=W.QLabel('●  未启动');self.state.setObjectName('state');row.addWidget(self.state);row.addStretch()
        self.sensors=W.QLabel('雷达 — Hz     IMU — Hz     点数 —');row.addWidget(self.sensors);layout.addLayout(row)
        view_tools=W.QHBoxLayout()
        self.display_mode=W.QComboBox();self.display_mode.addItems(['结构分层（几何提示）','相对高度渐变','平面分块分色']);view_tools.addWidget(self.display_mode)
        self.ground_check=W.QCheckBox('显示地面');self.ground_check.setChecked(True);view_tools.addWidget(self.ground_check)
        self.height_check=W.QCheckBox('限制显示高度');self.height_check.setChecked(True);view_tools.addWidget(self.height_check)
        self.display_height=W.QDoubleSpinBox();self.display_height.setRange(.3,10.);self.display_height.setValue(2.2);self.display_height.setSingleStep(.2);self.display_height.setSuffix(' m');view_tools.addWidget(self.display_height)
        view_tools.addStretch()
        for caption,top in [('复位三维视角',False),('俯视',True)]:
            button=W.QPushButton(caption);button.clicked.connect(lambda checked=False,t=top:self.view.reset_view(t));view_tools.addWidget(button)
        layout.addLayout(view_tools)
        self.view=MapView();self.self_view=SelfFilterView();self.view_tabs=W.QTabWidget()
        self.view_tabs.addTab(self.view,'三维地图');self.view_tabs.addTab(self.self_view,'建图入口 · 自体过滤检查')
        layout.addWidget(self.view_tabs,1)
        self.node.create_subscription(PointCloud2,'/airy_fast_lio/self_filter_preview',self.on_self_preview,qos_profile_sensor_data)
        self.filter_label=W.QLabel('输入过滤：等待固定扇形点云');self.filter_label.setWordWrap(True);layout.addWidget(self.filter_label)
        display_row=W.QHBoxLayout();self.floor_manual=W.QCheckBox('手动指定地面Z');display_row.addWidget(self.floor_manual)
        self.floor_z=W.QDoubleSpinBox();self.floor_z.setRange(-1000,1000);self.floor_z.setDecimals(2);self.floor_z.setSingleStep(.05);self.floor_z.setSuffix(' m');self.floor_z.setEnabled(False);display_row.addWidget(self.floor_z)
        self.floor_label=W.QLabel('地面：等待点云');display_row.addWidget(self.floor_label,1)
        side=W.QPushButton('侧视');side.clicked.connect(self.view.side_view);display_row.addWidget(side)
        saved=W.QPushButton('浏览已存地图');saved.clicked.connect(self.preview_saved);display_row.addWidget(saved);layout.addLayout(display_row)
        self.display_mode.currentIndexChanged.connect(self.display_options)
        self.ground_check.toggled.connect(self.display_options);self.height_check.toggled.connect(self.display_options);self.display_height.valueChanged.connect(self.display_options)
        self.floor_manual.toggled.connect(self.display_floor);self.floor_z.valueChanged.connect(self.display_floor);self.view.floorChanged.connect(self.floor_status)
        drive_row=W.QHBoxLayout()
        self.drive_enable=W.QCheckBox('启用键盘控制');self.drive_enable.setEnabled(False);self.drive_enable.toggled.connect(self.arm_drive);drive_row.addWidget(self.drive_enable)
        drive_row.addWidget(W.QLabel('线速度 m/s'))
        self.linear_speed=W.QDoubleSpinBox();self.linear_speed.setRange(.05,.30);self.linear_speed.setSingleStep(.05);self.linear_speed.setValue(.15);drive_row.addWidget(self.linear_speed)
        drive_row.addWidget(W.QLabel('角速度 rad/s'))
        self.angular_speed=W.QDoubleSpinBox();self.angular_speed.setRange(.10,.60);self.angular_speed.setSingleStep(.05);self.angular_speed.setValue(.25);drive_row.addWidget(self.angular_speed)
        emergency=W.QPushButton('停车  Space');emergency.setStyleSheet('background:#fff0ed;color:#a53528;');emergency.clicked.connect(self.disarm_drive);drive_row.addWidget(emergency)
        drive_row.addStretch();layout.addLayout(drive_row)
        self.drive_hint=W.QLabel('手动控制使用底盘里程计 · W/S 前后 · A/D 转向 · Q/E 平移 · 空格/切换窗口停车');layout.addWidget(self.drive_hint)
        self.info=W.QLabel('保持空手标定姿态，双臂/腰腿和夹爪不动；启动后静止至少5秒，自体过滤就绪后再低速移动底盘。');self.info.setWordWrap(True);layout.addWidget(self.info)
        actions=W.QHBoxLayout()
        self.start_btn=W.QPushButton('开始建图');self.start_btn.setObjectName('primary');self.start_btn.clicked.connect(self.start)
        self.stop_btn=W.QPushButton('停止');self.stop_btn.clicked.connect(self.stop);self.stop_btn.setEnabled(False)
        self.save_btn=W.QPushButton('保存完整地图');self.save_btn.clicked.connect(self.save);self.save_btn.setEnabled(False)
        preview=W.QPushButton('打开三维预览');preview.clicked.connect(self.open_rviz)
        folder=W.QPushButton('地图目录');folder.clicked.connect(self.open_folder)
        for b in [self.start_btn,self.stop_btn,self.save_btn,preview,folder]:actions.addWidget(b)
        layout.addLayout(actions)
        self.location=W.QLabel('输出：~/ros2_ws/maps/airy_3d/');self.location.setTextInteractionFlags(C.Qt.TextSelectableByMouse);self.location.setWordWrap(True);layout.addWidget(self.location)
        self.logs=W.QPlainTextEdit();self.logs.setReadOnly(True);self.logs.setMaximumHeight(60);self.logs.setMaximumBlockCount(300);layout.addWidget(self.logs)
        self.setStyleSheet('''QMainWindow,QWidget{background:#f1f5fa;color:#172d46;font-size:14px;font-family:"Noto Sans CJK SC";}
            QLabel#title{font-size:28px;font-weight:700;} QLabel#muted{color:#60758e;} QLabel#state{font-size:18px;font-weight:600;}
            QPushButton{background:white;border:1px solid #c7d3e2;border-radius:8px;padding:9px 14px;}
            QPushButton:hover{background:#e4edf9;} QPushButton#primary{background:#2369d8;color:white;border:0;}
            QPushButton:disabled,QPushButton#primary:disabled{color:#9caab9;background:#e8edf3;} QPlainTextEdit{background:#e7eef6;border:0;border-radius:6px;padding:6px;font-size:12px;}''')
        W.QApplication.instance().installEventFilter(self)
        self.drive_timer=C.QTimer(self);self.drive_timer.setTimerType(C.Qt.PreciseTimer);self.drive_timer.timeout.connect(self.send_drive);self.drive_timer.start(40)
        self.timer=C.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(30)
        self.mode_box.currentIndexChanged.connect(lambda i:self.start_btn.setText('开始建图' if i==0 else '开始定位'))

    def display_options(self,*unused):
        self.disarm_drive();self.view.mode=('structure','height','planes')[self.display_mode.currentIndex()]
        self.view.show_ground=self.ground_check.isChecked();self.view.clip_high=self.height_check.isChecked();self.view.high=self.display_height.value();self.view.update()
    def display_floor(self,*unused):
        self.disarm_drive();self.floor_z.setEnabled(self.floor_manual.isChecked())
        self.view.set_floor(self.floor_z.value() if self.floor_manual.isChecked() else None)
    def floor_status(self,z):
        self.floor_label.setText('地面未识别，可手动指定' if z is None else '地面Z %.2f m（%s）'%(z,'手动' if self.floor_manual.isChecked() else '估计'))
        if z is not None and not self.floor_manual.isChecked():
            self.floor_z.blockSignals(True);self.floor_z.setValue(z);self.floor_z.blockSignals(False)
    def preview_saved(self):
        self.disarm_drive()
        if self.proc and self.proc.poll() is None:
            self.logs.appendPlainText('建图或定位运行中，请继续查看实时地图；停止后可浏览已存地图。');return
        path,_=W.QFileDialog.getOpenFileName(self,'浏览已存地图（仅显示）',str(Path.home()/'ros2_ws/maps/airy_3d'),'三维地图 (manifest.json optimized.pcd)')
        if not path:return
        try:self.load_preview(path)
        except Exception as e:self.logs.appendPlainText('预览失败：'+str(e))
    def load_preview(self,path):
        path=Path(path)
        if path.name=='manifest.json':path=path.parent/'optimized.pcd'
        if path.stat().st_size>64000000:raise ValueError('预览文件超过64MB限制，请使用RViz查看')
        with path.open('rb') as f:
            header={}
            for _ in range(40):
                line=f.readline(1024).decode('ascii').strip()
                if not line or line.startswith('#'):continue
                key,*value=line.split();header[key]=value
                if key=='DATA':break
            if header.get('DATA')!=['binary'] or header.get('FIELDS')!=['x','y','z'] or header.get('SIZE')!=['4','4','4'] or header.get('TYPE')!=['F','F','F']:
                raise ValueError('请选择本模块保存的optimized.pcd')
            xyz=np.frombuffer(f.read(),dtype='<f4').reshape(-1,3)
        self.view.clear();self.view.set_cloud(xyz);self.location.setText('仅显示已存地图：'+str(path));self.logs.appendPlainText('已载入地图预览；未启动建图、定位或底盘控制。')
    def choose_map(self):
        self.disarm_drive()
        path,_=W.QFileDialog.getOpenFileName(self,'选择完整三维地图',str(Path.home()/'ros2_ws/maps/airy_3d'),'地图清单 (manifest.json)')
        if path:self.map_path.setText(path);self.mode_box.setCurrentIndex(1)
    def change_loop(self,enabled):
        if self.proc and self.proc.poll() is None:self.backend_command('loop',dict(enabled=enabled))
    def backend_command(self,command,payload=None):
        self.disarm_drive()
        if self.backend_future:self.logs.appendPlainText('请等待当前操作响应');return
        if not self.backend_client.service_is_ready():self.logs.appendPlainText('三维后端服务尚未就绪');return
        req=BackendCommand.Request();req.command=command;req.payload=json.dumps(payload or {})
        self.backend_future=self.backend_client.call_async(req);self.backend_request_time=time.monotonic()
    def manual_seed(self):
        self.disarm_drive();dialog=W.QDialog(self);dialog.setWindowTitle('手动重定位初值');form=W.QFormLayout(dialog)
        form.addRow(W.QLabel('输入雷达在所选地图中的大致位置和朝向，提交后会验证点云匹配。'))
        boxes=[]
        for label,value in zip(['X（米）','Y（米）','Z（米）','朝向（度）'],list(self.view.position or [0,0,0])+[0]):
            box=W.QDoubleSpinBox();box.setRange(-1000,1000);box.setDecimals(2);box.setValue(value);boxes.append(box);form.addRow(label,box)
        buttons=W.QDialogButtonBox(W.QDialogButtonBox.Ok|W.QDialogButtonBox.Cancel);buttons.accepted.connect(dialog.accept);buttons.rejected.connect(dialog.reject);form.addRow(buttons)
        if dialog.exec_()==W.QDialog.Accepted:self.backend_command('seed',dict(x=boxes[0].value(),y=boxes[1].value(),z=boxes[2].value(),yaw=math.radians(boxes[3].value())))
    def on_backend(self,m):
        try:d=json.loads(m.data)
        except ValueError:return
        self.backend_state=d;self.backend_seen=time.monotonic();quality=d.get('quality',{})
        self.backend_label.setStyleSheet('color:#197447;' if d.get('locked') else 'color:#875d18;' if d.get('mode')=='localization' else '')
        self.backend_label.setToolTip(d.get('loop_detail',''))
        if d.get('mode')=='localization' and not d.get('locked'):self.view.position=None;self.view.update()
        extra=(' · 匹配 %.0f%% / 残差 %.3fm'%(quality.get('overlap',0)*100,quality.get('rmse',0))) if quality else ''
        self.backend_label.setText('关键帧 %d · 回环 %d · %s%s'%(d.get('keyframes',0),d.get('loops',0),d.get('state',''),extra))
        if d.get('mode')=='localization':self.backend_label.setText(d.get('algorithm','未知后端')+' · '+self.backend_label.text())
        if d.get('loop_detail'):self.backend_label.setText(self.backend_label.text()+'\n'+d['loop_detail'])
        if d.get('busy'):self.backend_label.setText(self.backend_label.text()+' · '+d['busy'])
        if d.get('noise_note'):self.backend_label.setText(self.backend_label.text()+' · '+d['noise_note']+' %d 点'%d.get('noise_removed',0))
        if d.get('final_denoise'):
            q=d['final_denoise'];self.backend_label.setText(self.backend_label.text()+'\n最终去噪：%s 点 → %s 点，清理 %s 点（%s）'%(q['before'],q['after'],q['removed'],q['note']))
        result=d.get('last_job',{})
        if result.get('id') and result['id']!=self.last_job:
            self.last_job=result['id'];self.logs.appendPlainText(('完成：' if result.get('success') else '失败：')+result.get('message',''))
            if result.get('success') and result.get('message','').endswith('manifest.json'):
                self.map_path.setText(result['message']);self.location.setText('已保存完整地图：'+result['message'])
    def on_global_pose(self,m):
        p=m.pose.position;self.view.position=(p.x,p.y,p.z);self.view.update()
    def on_global_path(self,m):
        self.view.path=[(p.pose.position.x,p.pose.position.y,p.pose.position.z) for p in m.poses];self.view.update()

    def ensure_drive_process(self):
        if self.drive_proc and self.drive_proc.poll() is None:return
        logs=Path.home()/'ros2_ws/logs/airy_fast_lio';logs.mkdir(parents=True,exist_ok=True)
        if self.drive_log:self.drive_log.close()
        self.drive_log=(logs/'keyboard.log').open('a')
        self.drive_proc=subprocess.Popen(['ros2','run','starmap_3d_mapping','airy_teleop.py','--ros-args','-p',f'session:={self.drive_session}','-p',f'parent_pid:={os.getpid()}'],stdout=self.drive_log,stderr=subprocess.STDOUT,start_new_session=True)
    def arm_drive(self,enabled):
        self.drive_keys.clear();self.release_timer.stop()
        self.drive_ready=False;self.drive_pending=enabled
        if enabled:
            self.drive_arm_seq=self.drive_seq+1;self.drive_deadline=time.monotonic()+5.
            try:self.ensure_drive_process()
            except (OSError,subprocess.SubprocessError) as e:
                self.disarm_drive();self.drive_hint.setText('底盘控制启动失败：'+str(e));return
            self.view.setFocus()
            self.drive_hint.setText('正在准备键盘控制… 就绪后按方向键，无需再次勾选。')
        self.send_drive()
    def disarm_drive(self):
        self.drive_keys.clear();self.release_timer.stop()
        if self.drive_enable.isChecked():self.drive_enable.setChecked(False)
        self.send_drive()
    def on_drive_status(self,m):
        try:d=json.loads(m.data)
        except ValueError:return
        if d.get('session')!=self.drive_session:return
        now=time.monotonic()
        try:age=now-float(d['stamp']);seq=int(d['seq'])
        except (KeyError,TypeError,ValueError):return
        if not -.05<=age<.6:return
        self.drive_status_time=now
        if not self.drive_enable.isChecked():return
        if self.drive_pending:
            # Ignore old reports, including an earlier fault. Disabled heartbeats
            # reset the gate; only a fresh acknowledgement may finish this arm.
            if seq<self.drive_arm_seq or not d.get('ready') or d.get('blocked'):return
            if not self.isActiveWindow() or not self.drive_enable.isEnabled():self.disarm_drive();return
            self.drive_pending=False;self.drive_ready=True;self.drive_keys.clear()
            self.drive_enable_seq=self.drive_seq+1;self.send_drive()
            self.drive_hint.setText('键盘已就绪：W/S 前后 · A/D 转向 · Q/E 平移 · 空格停车')
            return
        if seq<self.drive_enable_seq:return
        if d.get('blocked'):
            self.disarm_drive();self.drive_hint.setText(str(d.get('reason','底盘控制已停止')))
        else:self.drive_hint.setText(d.get('reason','')+'  |  W/S 前后 · A/D 转向 · Q/E 平移 · 空格停车')
    def send_drive(self):
        active=self.drive_enable.isChecked() and self.drive_ready and not self.drive_pending and self.isActiveWindow() and self.drive_enable.isEnabled()
        if not active:self.drive_keys.clear()
        self.drive_keys.expire()
        keys=self.drive_keys.pressed_keys();speed=self.linear_speed.value();angular=self.angular_speed.value()
        x=(int(C.Qt.Key_W in keys)-int(C.Qt.Key_S in keys))*speed
        y=(int(C.Qt.Key_Q in keys)-int(C.Qt.Key_E in keys))*speed
        length=math.hypot(x,y)
        if length>speed:x*=speed/length;y*=speed/length
        yaw=(int(C.Qt.Key_A in keys)-int(C.Qt.Key_D in keys))*angular
        self.drive_seq+=1
        self.drive_pub.publish(String(data=json.dumps(dict(session=self.drive_session,seq=self.drive_seq,stamp=time.monotonic(),enabled=active,x=x,y=y,yaw=yaw))))
    def schedule_drive_release(self):
        deadline=self.drive_keys.next_deadline()
        if deadline is None:self.release_timer.stop()
        else:self.release_timer.start(max(1,math.ceil((deadline-time.monotonic())*1000)))
    def flush_drive_release(self):
        self.drive_keys.expire();self.send_drive();self.schedule_drive_release()
    def eventFilter(self,obj,event):
        if not hasattr(self,'drive_enable'):return False
        if event.type()==C.QEvent.WindowDeactivate and obj is self:
            self.disarm_drive()
        if event.type()==C.QEvent.ApplicationStateChange and W.QApplication.applicationState()!=C.Qt.ApplicationActive:
            self.disarm_drive()
        if not isinstance(obj,W.QWidget) or obj.window() is not self:return False
        if event.type()==C.QEvent.FocusIn and isinstance(obj,(W.QLineEdit,W.QAbstractSpinBox)):
            self.disarm_drive()
        if event.type() in (C.QEvent.KeyPress,C.QEvent.KeyRelease):
            key=event.key()
            if key in (C.Qt.Key_Space,C.Qt.Key_X,C.Qt.Key_Escape) and event.type()==C.QEvent.KeyPress:
                self.disarm_drive();return True
            motion={C.Qt.Key_W,C.Qt.Key_S,C.Qt.Key_A,C.Qt.Key_D,C.Qt.Key_Q,C.Qt.Key_E}
            if key not in motion:return False
            if event.isAutoRepeat():return self.drive_enable.isChecked()
            if event.type()==C.QEvent.KeyRelease:
                self.drive_keys.release(key);self.schedule_drive_release();self.send_drive();return self.drive_enable.isChecked()
            editing=isinstance(obj,(W.QLineEdit,W.QAbstractSpinBox,W.QTextEdit)) or isinstance(obj,W.QPlainTextEdit) and not obj.isReadOnly()
            if self.drive_enable.isChecked() and self.drive_ready and self.isActiveWindow() and not editing:
                self.drive_keys.press(key);self.schedule_drive_release();self.send_drive();return True
        return super().eventFilter(obj,event)

    def on_sensor(self,m):
        try:d=json.loads(m.data)
        except ValueError:return
        self.last_sensor=time.monotonic();self.sensors.setText(f"雷达 {d['cloud_hz']:.1f} Hz     IMU {d['imu_hz']:.0f} Hz     {d['points']:,} 点")
        self.sensor_healthy=bool(d.get('healthy')) and bool(d.get('self_filter_ok'))
        if d.get('filter_mode')=='fixed_sector_volume':
            self.filter_label.setText('固定扇形裁剪：%s | 剔除 %d 点 | 耗时 %.2f ms | 不随关节变化'%('有效' if self.sensor_healthy else '未就绪',d.get('masked',0),d.get('filter_ms',0)))
        else:
            self.filter_label.setText('分部位裁剪：%s | 机身 %d 点 · 夹爪 %d 点 | 耗时 %.1f ms | 姿态偏移 %.1f mm | 暂停 %d 帧'%(
                '有效' if self.sensor_healthy else '未就绪，暂停建图输入',d.get('mesh',0),d.get('gripper',0),d.get('filter_ms',0),d.get('posture_shift_mm',0),d.get('blocked_scans',0)))
        self.filter_label.setStyleSheet('color:#197447;' if self.sensor_healthy else 'color:#a53528;')
        self.info.setText(f"{d['detail']}  |  帧长 {d['scan_ms']:.1f} ms  |  数据延迟 {d['delay_ms']:.1f} ms")
    def on_self_preview(self,m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if m.header.frame_id!='airy_self_base' or not -.05<=time.time()-stamp<.8:return
        a=point_cloud2.read_points(m,field_names=('x','y','z','removed'),skip_nans=True)
        self.self_view.set_preview(np.column_stack([a['x'],a['y'],a['z']]),a['removed']>.5)
    def on_odom(self,m):
        self.last_odom=time.monotonic()
    def on_chassis(self,m):
        if valid_chassis_odom(m,time.time()):self.last_chassis=time.monotonic()
    def on_cloud(self,m):
        a=point_cloud2.read_points(m,field_names=('x','y','z'),skip_nans=True)
        step=max(1,math.ceil(len(a)/150000));a=a[::step]
        self.view.set_cloud(np.column_stack([a['x'],a['y'],a['z']]))
    def start(self):
        if self.proc and self.proc.poll() is None:return
        self.disarm_drive()
        mode='mapping' if self.mode_box.currentIndex()==0 else 'localization'
        algorithm=self.algorithm_box.currentData()
        if mode=='localization' and not Path(self.map_path.text()).is_file():self.logs.appendPlainText('请先选择完整地图 manifest.json');return
        self.backend_state={};self.backend_seen=0.;self.last_job=''
        session=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.outdir=Path.home()/'.cache/airy_fast_lio_mapping'/session;self.outdir.mkdir(parents=True)
        logs=Path.home()/'ros2_ws/logs/airy_fast_lio';logs.mkdir(parents=True,exist_ok=True)
        logpath=logs/(session+'.log');self.logfile=logpath.open('w');self.logread=logpath.open('r')
        share=Path(get_package_share_directory('starmap_3d_mapping'))
        for name in ['airy345.yaml','factory_calibration_345.json']:
            (self.outdir/name).write_bytes((share/'config'/name).read_bytes())
        (self.outdir/'session.json').write_text(json.dumps(dict(started=session,robot=345,localization_algorithm=algorithm,map_frame='airy_map',log=str(logpath),upstream='a4743b095409588842a5b30ddfa27e29d2f99164'),indent=2))
        env=os.environ.copy();env['OPENBLAS_NUM_THREADS']='1';env['OMP_NUM_THREADS']='2'
        command=['ros2','launch','starmap_3d_mapping','mapping.launch.py',f'output_dir:={self.outdir}',f'save_dir:={Path.home()/"ros2_ws/maps/airy_3d"}',f'mode:={mode}',f'localization_algorithm:={algorithm}',f'loop_enabled:={str(self.loop_check.isChecked()).lower()}']
        if self.map_path.text():command.append(f'map_path:={self.map_path.text()}')
        self.proc=subprocess.Popen(command,stdout=self.logfile,stderr=subprocess.STDOUT,start_new_session=True,env=env)
        self.started=time.monotonic();self.last_odom=0.;self.last_sensor=0.;self.stop_at=None
        self.view.clear();self.logs.clear()
        self.location.setText('建图工作缓存（未保存地图）' if mode=='mapping' else '使用已有地图定位；不会创建新地图');self.info.setText('初始化中，请保持机器人静止至少5秒。')
    def stop(self):
        self.disarm_drive()
        if self.proc and self.proc.poll() is None and self.stop_at is None:
            # Signal launch once; it forwards to children. Group SIGINT plus
            # launch forwarding used to interrupt Python cleanup twice.
            os.kill(self.proc.pid,signal.SIGINT);self.stop_at=time.monotonic();self.state.setText('●  正在停止')
    def save(self):
        self.backend_command('save');self.logs.appendPlainText('正在合并地图并清理孤立杂点，同步保存干净关键帧、描述子及PCD…')
    def open_rviz(self):
        self.disarm_drive()
        if self.rviz and self.rviz.poll() is None:return
        cfg=Path(get_package_share_directory('starmap_3d_mapping'))/'rviz/airy.rviz'
        self.rviz=subprocess.Popen(['rviz2','-d',str(cfg)],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
    def open_folder(self):
        self.disarm_drive()
        folder=Path.home()/'ros2_ws/maps/airy_3d'
        if not folder.is_dir():folder=folder.parent
        if not folder.is_dir():folder=Path.home()
        G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(folder)))
    def tick(self):
        for _ in range(6):rclpy.spin_once(self.node,timeout_sec=0.)
        now=time.monotonic();running=self.proc is not None and self.proc.poll() is None
        fresh_backend=now-self.backend_seen<2
        for widget in [self.mode_box,self.choose_btn,self.algorithm_box]:widget.setEnabled(not running)
        localizing=self.backend_state.get('mode')=='localization'
        for widget in [self.reloc_btn,self.seed_btn]:widget.setEnabled(running and fresh_backend and localizing and self.stop_at is None)
        if self.backend_future:
            if self.backend_future.done():
                try:
                    r=self.backend_future.result();self.logs.appendPlainText(r.message)
                except Exception as e:self.logs.appendPlainText('后端请求失败：'+str(e))
                self.backend_future=None
            elif now-self.backend_request_time>5:self.backend_future.cancel();self.backend_future=None;self.logs.appendPlainText('后端响应超时，请查看状态再重试')
        ready=now-self.last_chassis<.6 and (not running or (self.stop_at is None and now-self.started>5))
        self.drive_enable.setEnabled(ready)
        if not ready and self.drive_enable.isChecked():self.disarm_drive()
        if self.drive_enable.isChecked():
            dead=self.drive_proc is None or self.drive_proc.poll() is not None
            timed_out=now>self.drive_deadline if self.drive_pending else now-self.drive_status_time>1.
            if dead or timed_out:
                self.disarm_drive();self.drive_hint.setText('底盘控制启动超时或连接中断，已停止；请检查里程计和键盘进程。')
        self.start_btn.setEnabled(not running);self.stop_btn.setEnabled(running and self.stop_at is None)
        self.save_btn.setEnabled(running and fresh_backend and not localizing and self.backend_state.get('keyframes',0)>0 and not self.backend_future and self.stop_at is None)
        if self.logread:
            text=self.logread.read(12000)
            if text:self.logs.appendPlainText(text.rstrip())
        if self.future:
            if self.future.done():
                try:
                    r=self.future.result();self.logs.appendPlainText(('保存成功：' if r.success else '保存失败：')+r.message)
                    if r.success:self.location.setText('已保存：'+r.message)
                except Exception as e:self.logs.appendPlainText('保存失败：'+str(e))
                self.future=None
            elif now-self.save_started>30:self.future.cancel();self.future=None;self.logs.appendPlainText('保存响应超时，请检查日志及目录后重试')
        if running:
            if self.stop_at:
                if now-self.stop_at>8:os.killpg(self.proc.pid,signal.SIGTERM)
                if now-self.stop_at>12:os.killpg(self.proc.pid,signal.SIGKILL)
            elif now-self.last_sensor<2 and not self.sensor_healthy:self.state.setText('●  自体过滤未就绪 · 暂停输入')
            elif now-self.last_odom<2:self.state.setText('●  三维定位中' if localizing else '●  建图中')
            elif now-self.started<10:self.state.setText('●  初始化 · 保持静止')
            else:self.state.setText('●  等待数据 / 请检查日志')
        elif self.proc:
            self.state.setText('●  已停止' if self.stop_at else '●  异常停止 · 请查看日志')
            if self.logfile:self.logfile.close();self.logfile=None
            if self.logread:self.logread.close();self.logread=None
        self.self_view.update()
    def closeEvent(self,e):
        self.disarm_drive()
        if self.proc and self.proc.poll() is None:
            self.stop();self.info.setText('正在停止建图，请待进程结束后关闭窗口。');e.ignore();return
        if self.rviz and self.rviz.poll() is None:os.killpg(self.rviz.pid,signal.SIGINT)
        self.drive_timer.stop();self.release_timer.stop()
        if self.drive_proc and self.drive_proc.poll() is None:
            os.killpg(self.drive_proc.pid,signal.SIGINT)
            try:self.drive_proc.wait(timeout=2)
            except subprocess.TimeoutExpired:os.killpg(self.drive_proc.pid,signal.SIGTERM)
        if self.drive_log:self.drive_log.close()
        W.QApplication.instance().removeEventFilter(self)
        self.timer.stop();self.node.destroy_node();e.accept()

def main():
    app=W.QApplication(sys.argv)
    lock=(Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))/'airy_mapping_ui_345.lock').open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:W.QMessageBox.information(None,'星图三维建图','测试界面已经打开。');return
    rclpy.init(args=[]);window=Console();window.show()
    if '--preview-map' in sys.argv:
        index=sys.argv.index('--preview-map')
        try:window.load_preview(sys.argv[index+1])
        except Exception as e:window.logs.appendPlainText('预览失败：'+str(e))
    if '--screenshot' in sys.argv:
        index=sys.argv.index('--screenshot');target=sys.argv[index+1]
        C.QTimer.singleShot(1800,lambda:(window.grab().save(target),window.close()))
    result=app.exec_();rclpy.try_shutdown();sys.exit(result)
if __name__=='__main__':main()
