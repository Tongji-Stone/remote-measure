"""Structured light experiment control panel for acquisition and reconstruction."""
import os
import ctypes
import json

# Must be set before Tk creates any window; Windows otherwise bitmap-scales it.
if os.name == 'nt':
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)  # system DPI aware
    except (AttributeError, OSError):
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except (AttributeError, OSError):
            pass
import math
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from concurrent.futures import Future
from contextlib import ExitStack, nullcontext
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from camera_preview import CameraPreview
from interactive_3d_preview import Interactive3DPreview
from wired_gimbal import DEFAULT_INTERVAL_MS, INTERVALS_MS

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = Path(__file__).resolve().parent
DATA = ROOT / 'data'
SETTINGS_PATH = DATA / 'scan_dashboard_settings.json'
DEFAULT_CAL = ROOT / 'results' / '20261127_reconstruction' / 'calibration' / 'calibration.xml'
DEFAULT_AXIS = DATA / 'procam_calibration' / '20261120_analysis' / 'axis_approx.json'
HIK_EXPOSURE_MAX_US = 200_000
CALIBRATION_TASKS = ('calibration', 'auto_calibration')
CAPTURE_LABELS = {
    'calibration': '开始手动标定采集', 'auto_calibration': '开始自动标定采集',
    'automatic': '开始自动物体采集', 'focus': '开始手动调焦', 'timing': '实测采集时序',
}
STOP_LABELS = {
    'calibration': '停止手动标定采集', 'auto_calibration': '停止自动标定采集',
    'automatic': '停止自动物体采集', 'focus': '停止手动调焦', 'timing': '停止时序实测',
}


def put_latest(frames, frame):
    try:
        frames.get_nowait()
    except queue.Empty:
        pass
    frames.put_nowait(frame)


class EmbeddedCaptureUI:
    """Thread-safe bridge between the acquisition worker and the Tk event loop."""
    def __init__(self, app, motion=None):
        self.app = app
        self.motion = motion

    def cancelled(self):
        if self.app.capture_stop_event.is_set():
            return True
        if self.motion:
            self.motion.check_health()
        return False
    def poll_key(self):
        try: return self.app.capture_commands.get_nowait()
        except queue.Empty: return -1
    def show_frame(self, frame):
        put_latest(self.app.preview_frames, frame)
    def set_capturing(self,busy): self.app.preview_events.put(('capture_busy',busy))
    def pattern_progress(self, completed, total):
        self.app.preview_events.put(('pattern_progress', (completed, total)))
    def calibration_session(self, folder):
        self.app.preview_events.put(('calibration_session', folder))
    def view_complete(self, folder):
        self.app.preview_events.put(('view_complete', str(folder)))
    def pose_progress(self, index, count): self.app.preview_events.put(('pose_progress', (index, count)))
    def timing_result(self,value): self.app.preview_events.put(('timing_result',value))
    def roi_exposure_result(self,result): self.app.preview_events.put(('roi_auto_result',result))
    def manual_exposure_result(self,result): self.app.preview_events.put(('manual_result',('海康',result)))
    def focus_status(self,mode,score,best,ratio,saturation):
        self.app.preview_events.put(('focus_status',(mode,score,best,ratio,saturation)))
    def log(self,*args,**kwargs):
        self.app.preview_events.put(('capture_log',' '.join(str(x) for x in args)))

    def usb_capture_frame(self, purpose, wait_for_camera=False, defer=False):
        import time
        import cv2
        from calibration_capture import CaptureInterrupted

        deadline = time.monotonic() + 4
        while wait_for_camera and not self.app.usb_stream_ready.is_set() and time.monotonic() < deadline:
            if self.cancelled():
                raise CaptureInterrupted('用户停止采集')
            cv2.waitKey(15)
        if not self.app.usb_stream_ready.is_set():
            raise RuntimeError('FHD C3 Camera 未连接或没有画面')
        request = Future()
        self.app.usb_commands.put((purpose, request))
        deadline = time.monotonic() + 8
        def result():
            try:
                while not request.done():
                    if self.cancelled():
                        raise CaptureInterrupted('用户停止采集')
                    if not self.app.usb_stream_ready.is_set():
                        raise RuntimeError('FHD C3 Camera 已停止取流')
                    if time.monotonic() >= deadline:
                        raise TimeoutError('等待 FHD C3 Camera 图像超时')
                    cv2.waitKey(10)
                return request.result()
            finally:
                request.cancel()

        return result if defer else result()

    def texture_frame(self):
        return self.usb_capture_frame('texture')

    def calibration_frame(self, wait_for_camera=False, defer=False):
        return self.usb_capture_frame('calibration', wait_for_camera, defer)


class App(tk.Tk):
    def _configure_styles(self):
        import tkinter.font as tkfont
        for name in ('TkDefaultFont', 'TkTextFont', 'TkMenuFont'):
            tkfont.nametofont(name).configure(family='Microsoft YaHei UI', size=11)
        style = ttk.Style(self)
        style.configure('TButton', font=('Microsoft YaHei UI', 11), padding=(8, 5))
        style.configure('TNotebook.Tab', font=('Microsoft YaHei UI', 13, 'bold'), padding=(17, 9))
        style.layout('Capture.TNotebook.Tab', [])
        style.configure('Capture.TNotebook', tabmargins=0)

    def _load_settings(self):
        try:
            values = json.loads(SETTINGS_PATH.read_text(encoding='utf-8'))
            for name in self._settings_names:
                if name in values:
                    getattr(self, name).set(values[name])
        except (OSError, ValueError, tk.TclError, TypeError):
            pass

    def _settings_changed(self, *_):
        if getattr(self, '_save_settings_after', None):
            self.after_cancel(self._save_settings_after)
        self._save_settings_after = self.after(600, self._save_settings)

    def _save_settings(self):
        self._save_settings_after = None
        try:
            SETTINGS_PATH.parent.mkdir(parents=True, exist_ok=True)
            values = {name: getattr(self, name).get() for name in self._settings_names}
            tmp = SETTINGS_PATH.with_suffix('.tmp')
            tmp.write_text(json.dumps(values, ensure_ascii=False, indent=2), encoding='utf-8')
            tmp.replace(SETTINGS_PATH)
        except (OSError, tk.TclError) as exc:
            self.append(f'无法保存设置：{exc}')

    def __init__(self):
        super().__init__()
        self.title('结构光实验操作台')
        self.geometry('1200x900')
        self.minsize(900, 700)
        if os.name == 'nt': self.state('zoomed')
        self.log_path = DATA / 'logs' / f"scan_dashboard_{datetime.now():%Y%m%d_%H%M%S_%f}.log"
        self.process = None
        self.preview_thread = None
        self.preview_stop_event = threading.Event()
        self.preview_frames = queue.Queue(maxsize=1)
        self.preview_events = queue.Queue()
        self.preview_next = None
        self.preview_active = False
        self.exposure_overlay = tk.BooleanVar(value=True)
        self.usb_thread = None
        self.usb_stop = threading.Event()
        self.usb_stream_ready = threading.Event()
        self.usb_frames = queue.Queue(maxsize=1)
        self.usb_commands = queue.Queue()
        self.usb_meter_ready = False
        self.usb_restart = None
        self.camera_refresh_pending = False
        self.close_requested = False
        self.usb_focus_text = tk.StringVar(value='')
        self.usb_focus_history = []
        self.usb_focus_best = 0.0
        self.focus_mode = None
        self.focus_tone = None
        self.focus_audio_view = None
        self.focus_audio_text = tk.StringVar(value='')
        self.capture_thread = None
        self.capture_stop_event = threading.Event()
        self.manual_motion_thread = None
        self.manual_motion_stop = threading.Event()
        self.manual_motion_status = tk.StringVar(value='待操作')
        self.manual_yaw = tk.StringVar(value='15')
        self.manual_tilt = tk.StringVar(value='100')
        self.capture_commands = queue.Queue()
        self.capture_kind = None
        self.capture_buttons = {}
        self.projector_shutdown_pending = False
        self.board_queue = queue.Queue(maxsize=2)
        self.board_generation = 0
        self.board_config = None
        self.board_busy = False
        self.board_last_submit = {}
        self.board_results = {}
        self.board_text = tk.StringVar(value='')
        self.preview_commands = queue.Queue()
        self.roi_pending = set()
        self.focus_text = tk.StringVar(value='')
        self.roi_hint = tk.StringVar(value='分别在两台画面左键拖框，蓝框为各自的曝光区域。')
        self.task_has_warnings = False
        self.messages = queue.Queue()
        self.status = tk.StringVar(value='就绪')
        self.calibration = tk.StringVar(value=str(DEFAULT_CAL) if DEFAULT_CAL.exists() else '')
        self.axis = tk.StringVar(value=str(DEFAULT_AXIS) if DEFAULT_AXIS.exists() else '')
        self.exposure = tk.StringVar(value='50000')
        self.exposure_camera = tk.StringVar(value='海康相机')
        self.usb_exposure = tk.StringVar(value='')
        self.usb_manual_exposure = None
        self.usb_exposure_values = ()
        self.manual_pending = set()
        self.gain = tk.StringVar(value='0')
        self.view_count = tk.StringVar(value='10')
        self.marker_size = tk.StringVar(value='20')
        self.board_size = tk.StringVar(value='10')
        self.board_columns = tk.StringVar(value='15')
        self.board_rows = tk.StringVar(value='15')
        self.board_marker = tk.StringVar(value='7')
        self.marker_calibration = tk.StringVar(value='')
        self.calibration_capture_folder = tk.StringVar(value='')
        self.calibration_board = tk.StringVar(value='ChArUco')
        self.calibration_columns = tk.StringVar(value='10')
        self.calibration_rows = tk.StringVar(value='10')
        self.calibration_square = tk.StringVar(value='10')
        self.calibration_marker = tk.StringVar(value='7')
        self.serial_port = tk.StringVar()
        self.serial_status = tk.StringVar(value='正在查找 USB 串口')
        self.interval_ms = tk.StringVar(value=str(DEFAULT_INTERVAL_MS))
        self.settle = tk.StringVar(value='1.0')
        self.loop = tk.BooleanVar(value=False)
        self.cal_yaw_span = tk.StringVar(value='40')
        self.cal_yaw_count = tk.StringVar(value='3')
        self.cal_tilt_min = tk.StringVar(value='80')
        self.cal_tilt_max = tk.StringVar(value='120')
        self.cal_tilt_count = tk.StringVar(value='3')
        self.object_fixed_tilt = tk.BooleanVar(value=False)
        self.object_tilt = tk.StringVar(value='100')
        self.cal_pose_status = tk.StringVar(value='待采集')
        self.view_folder = tk.StringVar(value='')
        self.scan_folder = tk.StringVar(value='')
        self.angles = tk.StringVar(value='')
        self.bits = tk.StringVar(value='0')
        self.step = tk.StringVar(value='4')
        self.radius = tk.StringVar(value='90')
        self.clearance = tk.StringVar(value='1.5')
        self.no_crop = tk.BooleanVar(value=False)
        self.ply = tk.StringVar(value='')
        self.keep_colors = tk.BooleanVar(value=True)
        self.roi = tk.StringVar(value='720 1010 1370 1590')
        self.depth = tk.StringVar(value='345 390')
        self.fig_label = tk.StringVar(value='')
        self.fig_params = tk.StringVar(value='试验结果；请填写参数')
        self.live_3d = tk.BooleanVar(value=True)
        self.left_preview_choice = tk.StringVar(value='海康相机')
        self.right_preview_choice = tk.StringVar(value='彩色相机')
        self.projection_choice = tk.StringVar(value='澳典 M8 USB')
        self.projection_timing = tk.StringVar(value='')
        self.continuation_base = None
        self.surface_status = tk.StringVar(value='采集完成后更新')
        self.preview_jobs = queue.Queue()
        self.preview_generation = 0
        self._settings_names = ('calibration','marker_calibration','calibration_capture_folder','calibration_board',
            'calibration_columns','calibration_rows','calibration_square','calibration_marker',
            'exposure','exposure_camera','usb_exposure','gain','view_count','board_size','board_columns','board_rows',
            'board_marker','serial_port','interval_ms','settle','loop','cal_yaw_span','cal_yaw_count','cal_tilt_min',
            'cal_tilt_max','cal_tilt_count','object_fixed_tilt','object_tilt','view_folder','scan_folder','bits','step',
            'radius','clearance','ply','keep_colors','live_3d','left_preview_choice','right_preview_choice',
            'projection_choice','projection_timing')
        self._load_settings()
        self._configure_styles()
        self._build()
        for name in self._settings_names:
            getattr(self, name).trace_add('write', self._settings_changed)
        threading.Thread(target=self._live_reconstruction_worker, daemon=True).start()
        # 两台相机分别可以并发检测，避免慢帧让另一台角点长时间消失。
        for _ in range(2):
            threading.Thread(target=self._board_detection_worker, daemon=True).start()
        self.protocol('WM_DELETE_WINDOW', self.close_window)
        self.after(100, self._poll)

    def _build(self):
        title = ttk.Frame(self, padding=(16, 12, 16, 5)); title.pack(fill='x')
        ttk.Button(title, text='重启操作台', command=self.restart_window).pack(side='right', anchor='ne')
        ttk.Label(title, text='结构光实验操作台', font=('Microsoft YaHei UI', 17, 'bold')).pack(anchor='w')
        ttk.Label(title, text='相机采集 · 物体重建 · 转台拼接 · 点云查看', foreground='#555').pack(anchor='w', pady=(3,0))
        notebook = ttk.Notebook(self); notebook.pack(fill='both', expand=True, padx=16, pady=6)
        capture = ttk.Frame(notebook, padding=14); reconstruction = ttk.Frame(notebook, padding=14)
        merging = ttk.Frame(notebook, padding=14); viewer = ttk.Frame(notebook, padding=14); advanced = ttk.Frame(notebook, padding=14)
        for frame, title in [(capture,'① 采集与预览'),(reconstruction,'② 标定求解与重建'),(merging,'③ ChArUco 拼接'),(viewer,'④ 查看结果')]:
            notebook.add(frame, text=title)
        self._build_capture(capture); self._build_reconstruction(reconstruction); self._build_merge(merging); self._build_viewer(viewer)
        logs = ttk.LabelFrame(self, text='运行日志', padding=8); logs.pack(fill='x', padx=16, pady=(0, 8))
        progress = ttk.Frame(logs)
        progress.pack(fill='x', pady=(0, 5))
        ttk.Label(progress, text='图案采集').pack(side='left', padx=(0, 8))
        self.pattern_bar = ttk.Progressbar(progress, mode='determinate')
        self.pattern_bar.pack(side='left', fill='x', expand=True)
        self.pattern_label = ttk.Label(progress, text='待采集', width=12, anchor='e')
        self.pattern_label.pack(side='right')
        transcript = ttk.Frame(logs)
        transcript.pack(fill='both', expand=True)
        self.log = tk.Text(transcript, height=5, wrap='word', font=('Consolas', 9)); self.log.pack(side='left', fill='both', expand=True)
        bar = ttk.Scrollbar(transcript, command=self.log.yview); bar.pack(side='right', fill='y'); self.log.configure(yscrollcommand=bar.set)
        footer = ttk.Frame(self, padding=(16, 0, 16, 10)); footer.pack(fill='x')
        ttk.Label(footer, textvariable=self.status).pack(side='left')
        ttk.Button(footer, text='清空日志', command=lambda: self.log.delete('1.0','end')).pack(side='right')
        ttk.Button(footer, text='打开日志文件', command=self.open_log_file).pack(side='right', padx=(0, 8))
        self.append(f'本次运行日志文件：{self.log_path}')
        self.append('提示：预览和采集均显示在右侧；再次点击相同的开始按钮可停止。')

    def pathrow(self, parent, label, variable, kind='file', filetypes=None):
        row=ttk.Frame(parent); row.pack(fill='x', pady=5)
        ttk.Label(row, text=label, width=15).pack(side='left')
        ttk.Entry(row, textvariable=variable).pack(side='left', fill='x', expand=True, padx=(0,6))
        def choose():
            initial=str(DATA if DATA.exists() else ROOT)
            value=(filedialog.askdirectory(initialdir=initial) if kind=='dir' else filedialog.askopenfilename(initialdir=initial, filetypes=filetypes or [('所有文件','*.*')]))
            if value: variable.set(value)
        ttk.Button(row,text='选择…',command=choose).pack(side='left')

    def _build_capture(self, f):
        split=ttk.Panedwindow(f,orient='horizontal');split.pack(fill='both',expand=True)
        sidebar=ttk.Frame(split);right=ttk.Frame(split)
        split.add(sidebar,weight=0);split.add(right,weight=1)
        scroll=tk.Canvas(sidebar,width=680,highlightthickness=0)
        scrollbar=ttk.Scrollbar(sidebar,orient='vertical',command=scroll.yview)
        scroll.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right',fill='y');scroll.pack(side='left',fill='both',expand=True)
        left=ttk.Frame(scroll,padding=(0,0,10,0))
        left_window=scroll.create_window(0,0,anchor='nw',window=left)
        left.bind('<Configure>',lambda event:scroll.configure(scrollregion=scroll.bbox('all')))
        scroll.bind('<Configure>',lambda event:scroll.itemconfigure(left_window,width=event.width))
        self._build_capture_tabs(left)
        ttk.Label(right,text='预览',font=('Microsoft YaHei UI',11,'bold')).pack(anchor='w',pady=(0,5))
        controls = ttk.Frame(right); controls.pack(fill='x')
        ttk.Checkbutton(controls,text='采集后自动更新三维',variable=self.live_3d).pack(side='left')
        ttk.Button(controls,text='更新三维',command=self.refresh_live_preview).pack(side='left',padx=6)
        ttk.Label(controls,textvariable=self.surface_status,wraplength=450).pack(side='left',padx=8)
        previews = ttk.Frame(right); previews.pack(fill='both',expand=True)
        previews.columnconfigure(0,weight=1,uniform='views'); previews.columnconfigure(1,weight=1,uniform='views')
        previews.rowconfigure(0,weight=1)
        self.preview_panels = []
        choices = ('海康相机','彩色相机','点云','表面')
        for column, choice in enumerate((self.left_preview_choice,self.right_preview_choice)):
            panel=ttk.Frame(previews); panel.grid(row=0,column=column,sticky='nsew',padx=3)
            select=ttk.Combobox(panel,textvariable=choice,values=choices,state='readonly',width=15)
            select.pack(fill='x')
            views={}
            for name in choices:
                view=(Interactive3DPreview(panel,name,mesh=name=='表面') if name in ('点云','表面') else
                      CameraPreview(panel, 'FHD C3 Camera' if name=='彩色相机' else name, '等待采集'))
                views[name]=view
                if name in ('海康相机','彩色相机'):
                    view.canvas.bind('<Configure>',lambda event,pane=view:self._render_preview(pane))
                    for button in (1,3):
                        view.canvas.bind(f'<ButtonPress-{button}>',lambda event,pane=view,key=button:self._roi_start(pane,event,key))
                        view.canvas.bind(f'<B{button}-Motion>',lambda event,pane=view,key=button:self._roi_move(pane,event,key))
                        view.canvas.bind(f'<ButtonRelease-{button}>',lambda event,pane=view,key=button:self._roi_end(pane,event,key))
            self.preview_panels.append((choice,views))
            select.bind('<<ComboboxSelected>>',lambda event,index=column:self._select_preview_panel(index))
        self.hik_view=self.preview_panels[0][1]['海康相机']
        self.usb_view=self.preview_panels[0][1]['彩色相机']
        self.cloud_preview=self.preview_panels[0][1]['点云']
        self.mesh_preview=self.preview_panels[0][1]['表面']
        self.preview_ratios={self.hik_view:2448/2048,self.usb_view:16/9}
        for i in range(2): self._select_preview_panel(i)

    def _build_capture_tabs(self, parent):
        tabs = (
            ('相机', '#e5f0fc', '#cde3fa', '#77a9d5', self._build_camera_controls),
            ('标定采集', '#f0e9fc', '#e1d3f7', '#aa8bc9', self._build_calibration_controls),
            ('物体采集', '#e4f5eb', '#ccebdc', '#77ad97', self._build_object_controls),
            ('投影仪', '#fceddf', '#f7dec5', '#c9a071', self._build_projector_controls),
            ('云台', '#f9e8ef', '#f2d2e1', '#c98da9', self._build_motion_controls),
        )
        tab_bar = ttk.Frame(parent)
        tab_bar.pack(fill='x', pady=(0, 5))
        sections = ttk.Notebook(parent, style='Capture.TNotebook', takefocus=False)
        sections.pack(fill='both', expand=True)
        self.capture_sections = sections
        buttons = []

        def render_tabs(_event=None):
            selected = sections.index(sections.select())
            for i, (button, indicator) in enumerate(buttons):
                _, pastel, accent, line, _ = tabs[i]
                is_current = i == selected
                button.configure(background=accent if is_current else pastel)
                indicator.configure(background=line if is_current else pastel)

        def select_tab(index, focus=False):
            index %= len(tabs)
            sections.select(index)
            render_tabs()
            if focus:
                buttons[index][0].focus_set()

        def select_with_key(index):
            select_tab(index, focus=True)
            return 'break'

        for index, (name, pastel, accent, line, build) in enumerate(tabs):
            page = ttk.Frame(sections, padding=(10, 9))
            sections.add(page, text=name)
            tab_bar.columnconfigure(index, weight=1, uniform='capture-tab')
            surface = ttk.Frame(tab_bar)
            surface.grid(row=0, column=index, padx=(0 if index == 0 else 3, 0), sticky='ew')
            button = tk.Button(surface, text=name, command=lambda i=index: select_tab(i),
                               background=pastel, activebackground=accent, foreground='#27364a',
                               activeforeground='#27364a', cursor='hand2',
                               font=('Microsoft YaHei UI', 11, 'bold'), padx=4, pady=7,
                               relief='flat', overrelief='flat', borderwidth=0,
                               highlightthickness=1, highlightbackground=pastel, highlightcolor=line)
            button.pack(fill='x')
            indicator = tk.Frame(surface, height=max(2, round(self.winfo_fpixels('2p'))), background=pastel)
            indicator.pack(fill='x')
            buttons.append((button, indicator))
            button.bind('<Left>', lambda _event, i=index: select_with_key(i - 1))
            button.bind('<Right>', lambda _event, i=index: select_with_key(i + 1))
            button.bind('<Home>', lambda _event: select_with_key(0))
            button.bind('<End>', lambda _event: select_with_key(len(tabs) - 1))
            build(page)

        self.capture_tab_buttons = tuple(button for button, _ in buttons)
        sections.bind('<<NotebookTabChanged>>', render_tabs)
        render_tabs()

    def _build_motion_controls(self, parent):
        motion = ttk.LabelFrame(parent, text='二维有线云台 · Arduino Nano', padding=10)
        motion.pack(fill='x')
        connection = ttk.Frame(motion)
        connection.pack(fill='x', pady=(0, 6))
        ttk.Label(connection, text='USB 串口').pack(side='left')
        self.serial_box = ttk.Combobox(connection, textvariable=self.serial_port, state='readonly', width=9)
        self.serial_box.pack(side='left', padx=6)
        ttk.Button(connection, text='刷新串口', command=self._refresh_serial_ports).pack(side='left')

        settings = ttk.Frame(motion)
        settings.pack(fill='x')
        ttk.Label(settings, text='转速间隔').grid(row=0, column=0, sticky='w', pady=4)
        ttk.Combobox(settings, textvariable=self.interval_ms, values=INTERVALS_MS,
                     state='readonly', width=6).grid(row=0, column=1, padx=6, sticky='w')
        ttk.Label(settings, text='ms / 半步').grid(row=0, column=2, sticky='w')
        ttk.Label(settings, text='到位后等待').grid(row=1, column=0, sticky='w', pady=4)
        ttk.Entry(settings, textvariable=self.settle, width=8).grid(row=1, column=1, padx=6, sticky='w')
        ttk.Label(settings, text='秒').grid(row=1, column=2, sticky='w')

        status = ttk.Label(motion, textvariable=self.serial_status, justify='left', wraplength=350)
        status.pack(fill='x', pady=(8, 0))
        motion.bind('<Configure>', lambda event: status.configure(wraplength=max(130, event.width - 28)))
        self._refresh_serial_ports()

        manual = ttk.LabelFrame(parent, text='手动摆位', padding=10)
        manual.pack(fill='x', pady=(10, 0))
        yaw = ttk.Frame(manual)
        yaw.pack(fill='x', pady=(0, 5))
        ttk.Label(yaw, text='底座点动').pack(side='left')
        self.manual_yaw_box = ttk.Combobox(yaw, textvariable=self.manual_yaw,
                                            values=(5, 15, 30, 60), state='readonly', width=5)
        self.manual_yaw_box.pack(side='left', padx=(6, 3))
        ttk.Label(yaw, text='°').pack(side='left')
        directions = ttk.Frame(manual)
        directions.pack(fill='x', pady=(0, 9))
        reverse = ttk.Button(directions, text='反向', command=lambda: self.manual_move('yaw', -1))
        reverse.pack(side='left', fill='x', expand=True, padx=(0, 5))
        forward = ttk.Button(directions, text='正向', command=lambda: self.manual_move('yaw', 1))
        forward.pack(side='left', fill='x', expand=True)
        tilt = ttk.Frame(manual)
        tilt.pack(fill='x', pady=(0, 8))
        ttk.Label(tilt, text='俯仰指令角').pack(side='left')
        self.manual_tilt_entry = ttk.Entry(tilt, textvariable=self.manual_tilt, width=6)
        self.manual_tilt_entry.pack(side='left', padx=(6, 3))
        ttk.Label(tilt, text='°').pack(side='left')
        apply = ttk.Button(tilt, text='发送俯仰', command=lambda: self.manual_move('tilt'))
        apply.pack(side='left', padx=8)
        self.manual_motion_buttons = (reverse, forward, apply)
        stop = ttk.Frame(manual)
        stop.pack(fill='x')
        self.manual_stop_button = ttk.Button(stop, text='停止手动动作', command=self.stop_manual_motion,
                                             state='disabled')
        self.manual_stop_button.pack(side='left')
        ttk.Label(stop, textvariable=self.manual_motion_status, wraplength=290).pack(side='left', padx=(8, 0))
        ttk.Label(manual, text='俯仰只在动作中输出脉冲，到位后会释放。', wraplength=430).pack(anchor='w', pady=(6, 0))

    def _update_manual_controls(self):
        busy = self.manual_motion_thread is not None
        blocked = (busy or self.capture_thread is not None or self.preview_next is not None
                   or self.close_requested)
        for button in self.manual_motion_buttons:
            button.state(['disabled'] if blocked else ['!disabled'])
        self.manual_stop_button.state(['!disabled'] if busy and not self.manual_motion_stop.is_set() else ['disabled'])

    def manual_move(self, axis, direction=1):
        def go():
            from wired_gimbal import STEPS_PER_REV, tilt_pulse
            if self.manual_motion_thread or self.capture_thread or self.preview_next or self.close_requested:
                return
            settings = self._wired_settings()
            if axis == 'yaw':
                degrees = int(self.manual_yaw.get())
                if degrees not in (5, 15, 30, 60):
                    raise ValueError('请选择底座点动角度。')
                value = direction * round(degrees * STEPS_PER_REV / 360)
            else:
                value = float(self.manual_tilt.get())
                tilt_pulse(value)
            self.manual_motion_stop.clear()
            self.manual_motion_status.set(f'正在连接 {settings["port"]}…')
            self.manual_motion_thread = threading.Thread(target=self._manual_motion_worker,
                                                         args=(axis, value, settings), daemon=True)
            self._update_manual_controls()
            self.manual_motion_thread.start()
        self.checked(go)

    def stop_manual_motion(self):
        if self.manual_motion_thread:
            self.manual_motion_stop.set()
            self.manual_motion_status.set('正在停止…')
            self._update_manual_controls()

    def _manual_motion_worker(self, axis, value, settings):
        from wired_gimbal import MotionCancelled, WiredGimbal, yaw_degrees
        try:
            with WiredGimbal(**settings, cancelled=self.manual_motion_stop.is_set) as gimbal:
                if axis == 'yaw':
                    gimbal.rotate_to(value)
                    gimbal.settle()
                    result = f'底座已完成 {yaw_degrees(value):+.1f}°'
                else:
                    gimbal.point_tilt(value)
                    result = f'俯仰指令 {value:g}° 已完成'
        except MotionCancelled:
            result = '手动动作已停止'
        except Exception as exc:
            result = f'手动动作失败：{exc}'
        self.preview_events.put(('manual_motion_done', result))

    def _refresh_serial_ports(self):
        from wired_gimbal import usb_ports
        try:
            ports = usb_ports()
        except (ImportError, OSError) as exc:
            ports = []
            self.serial_status.set(f'无法读取串口：{exc}')
        else:
            self.serial_status.set('采集时独占串口。请先断开三维网页控制台或串口监视器。' if ports
                                   else '未发现 USB 串口。请连接 Nano 后刷新。')
        self.serial_box.configure(values=ports)
        if self.serial_port.get() not in ports:
            self.serial_port.set(ports[0] if ports else '')

    def _build_camera_controls(self, parent):
        controls = ttk.Frame(parent)
        controls.pack(fill='x', pady=(0, 7))
        self.preview_button = ttk.Button(controls, text='启动实时预览', command=self.preview)
        self.preview_button.pack(side='left', fill='x', expand=True, padx=(0, 6))
        self.camera_refresh_button = ttk.Button(controls, text='刷新相机', command=self.refresh_cameras)
        self.camera_refresh_button.pack(side='left')
        exposure = ttk.LabelFrame(parent, text='曝光与增益', padding=8)
        exposure.pack(fill='x', pady=4)
        row = ttk.Frame(exposure)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text='手动曝光').pack(side='left')
        selector = ttk.Combobox(row, textvariable=self.exposure_camera, width=21, state='readonly',
                                values=('海康相机', 'FHD C3 Camera（彩色）'))
        selector.pack(side='left', padx=5)
        selector.bind('<<ComboboxSelected>>', lambda event: self._update_exposure_options())
        row = ttk.Frame(exposure)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text='曝光（微秒）').pack(side='left')
        self.manual_exposure_box = ttk.Combobox(row, width=10)
        self.manual_exposure_box.pack(side='left', padx=5)
        ttk.Button(row, text='应用曝光', command=lambda: self.checked(self.apply_manual_exposure)).pack(side='left')
        row = ttk.Frame(exposure)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text='海康增益 dB').pack(side='left')
        ttk.Combobox(row, textvariable=self.gain, width=5,
                     values=['0','1','2','3','4','6','8','10','12','16','20','24']).pack(side='left', padx=5)
        self._update_exposure_options()
        ttk.Checkbutton(exposure, text='曝光提示：红色过亮 / 蓝色过暗', variable=self.exposure_overlay,
                        command=self._refresh_exposure_overlay).pack(anchor='w', pady=2)
        self.roi_button = ttk.Button(exposure, text='按框选区自动曝光', command=self.meter_selected_roi, state='disabled')
        self.roi_button.pack(fill='x', pady=3)
        ttk.Label(exposure, textvariable=self.roi_hint, wraplength=450).pack(anchor='w')
        focus = ttk.LabelFrame(parent, text='调焦', padding=8)
        focus.pack(fill='x', pady=4)
        self.capture_buttons['focus'] = ttk.Button(focus, text='开始手动调焦', command=self.focus_guide)
        self.capture_buttons['focus'].pack(fill='x', pady=3)
        row = ttk.Frame(focus)
        row.pack(fill='x')
        self.focus_mode_button = ttk.Button(row, text='切换白光 / 横竖条纹',
                                            command=lambda: self.focus_command(ord('m')), state='disabled')
        self.focus_mode_button.pack(side='left', fill='x', expand=True)
        self.focus_reset_button = ttk.Button(row, text='重置最高分',
                                             command=lambda: self.focus_command(ord('b')), state='disabled')
        self.focus_reset_button.pack(side='left', fill='x', expand=True)
        self.focus_label = ttk.Label(focus, textvariable=self.focus_text, wraplength=440, justify='left')
        self.focus_label.pack(anchor='w', pady=3)
        self.usb_focus_label = ttk.Label(focus, textvariable=self.usb_focus_text, wraplength=440, justify='left')
        self.focus_audio_label = ttk.Label(focus, textvariable=self.focus_audio_text, wraplength=440, justify='left')

    def _build_calibration_controls(self, parent):
        target = ttk.LabelFrame(parent, text='标定板', padding=8)
        target.pack(fill='x')
        self._build_target_options(target)
        self.pathrow(parent, '采集结果目录', self.calibration_capture_folder, 'dir')
        auto = ttk.LabelFrame(parent, text='自动姿态采集', padding=8)
        auto.pack(fill='x', pady=4)
        ttk.Label(auto, text='固定标定板并让它正对相机。底座以当前位置为 0°，先从中间姿态试拍。',
                  wraplength=470).pack(anchor='w', pady=(0, 6))
        row = ttk.Frame(auto)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text='旋转总范围 °').pack(side='left')
        ttk.Entry(row, textvariable=self.cal_yaw_span, width=6).pack(side='left', padx=5)
        ttk.Label(row, text='档数').pack(side='left')
        ttk.Combobox(row, textvariable=self.cal_yaw_count, values=(3, 5, 7),
                     state='readonly', width=4).pack(side='left', padx=5)
        row = ttk.Frame(auto)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text='俯仰角 °').pack(side='left')
        ttk.Entry(row, textvariable=self.cal_tilt_min, width=6).pack(side='left', padx=5)
        ttk.Label(row, text='到').pack(side='left')
        ttk.Entry(row, textvariable=self.cal_tilt_max, width=6).pack(side='left', padx=5)
        ttk.Label(row, text='档数').pack(side='left')
        ttk.Combobox(row, textvariable=self.cal_tilt_count, values=(3, 5, 7),
                     state='readonly', width=4).pack(side='left', padx=5)
        self.capture_buttons['auto_calibration'] = ttk.Button(auto, text='开始自动标定采集',
                                                            command=lambda: self.cal_capture(automatic=True))
        self.capture_buttons['auto_calibration'].pack(fill='x', pady=4)
        ttk.Label(auto, textvariable=self.cal_pose_status).pack(anchor='w')
        manual = ttk.LabelFrame(parent, text='手动补拍标定板', padding=8)
        manual.pack(fill='x', pady=(6, 0))
        self.capture_buttons['calibration'] = ttk.Button(manual, text='开始手动标定采集', command=self.cal_capture)
        self.capture_buttons['calibration'].pack(fill='x', pady=3)
        self.capture_one_button = ttk.Button(manual, text='采集当前标定姿态', command=self.capture_one, state='disabled')
        self.capture_one_button.pack(fill='x', pady=3)
        self.board_label = ttk.Label(parent, textvariable=self.board_text, wraplength=500, justify='left')

    def _build_object_controls(self, parent):
        self.pathrow(parent, '重建标定 XML', self.calibration,
                     filetypes=[('标定 XML','*.xml'),('所有文件','*.*')])
        settings = ttk.LabelFrame(parent, text='自动旋转采集', padding=8)
        settings.pack(fill='x', pady=4)
        row = ttk.Frame(settings)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text='采集组数').pack(side='left')
        ttk.Entry(row, textvariable=self.view_count, width=5).pack(side='left', padx=5)
        ttk.Checkbutton(row, text='额外采集 360° 回环', variable=self.loop).pack(side='left', padx=8)
        row = ttk.Frame(settings)
        row.pack(fill='x', pady=3)
        ttk.Checkbutton(row, text='固定俯仰角', variable=self.object_fixed_tilt).pack(side='left')
        ttk.Entry(row, textvariable=self.object_tilt, width=5).pack(side='left', padx=5)
        ttk.Label(row, text='°').pack(side='left')
        self.capture_buttons['automatic'] = ttk.Button(settings, text='开始自动物体采集', command=self.auto_capture)
        self.capture_buttons['automatic'].pack(fill='x', pady=4)
        ttk.Button(parent, text='移动物体再采集', command=self.continue_after_move).pack(fill='x', pady=4)

    def _build_projector_controls(self, parent):
        device = ttk.LabelFrame(parent, text='投影设备', padding=8)
        device.pack(fill='x')
        row = ttk.Frame(device)
        row.pack(fill='x')
        ttk.Label(row, text='投影方式').pack(side='left')
        ttk.Combobox(row, textvariable=self.projection_choice, values=('澳典 M8 USB', 'HDMI 扩展屏'),
                     state='readonly', width=17).pack(side='left', padx=5)
        actions = ttk.Frame(device)
        actions.pack(fill='x', pady=(8, 0))
        self.capture_buttons['timing'] = ttk.Button(actions, text='实测采集时序', command=self.timing_capture)
        self.capture_buttons['timing'].pack(side='left', fill='x', expand=True, padx=(0, 6))
        self.projector_shutdown_button = ttk.Button(actions, text='关机', command=self.shutdown_projector)
        self.projector_shutdown_button.pack(side='left')

    def _build_target_options(self, parent):
        row = ttk.Frame(parent)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text='类型').pack(side='left')
        choice = ttk.Combobox(row, textvariable=self.calibration_board, values=('棋盘格', 'ChArUco'),
                              state='readonly', width=10)
        choice.pack(side='left', padx=5)
        choice.bind('<<ComboboxSelected>>', self._calibration_board_changed)
        ttk.Label(row, text='棋盘格填内角点数，ChArUco 填方格数。', wraplength=320).pack(side='left', padx=4)
        row = ttk.Frame(parent)
        row.pack(fill='x', pady=3)
        for label, variable in [('列', self.calibration_columns), ('行', self.calibration_rows),
                                ('方格 mm', self.calibration_square), ('编码 mm', self.calibration_marker)]:
            ttk.Label(row, text=label).pack(side='left')
            ttk.Entry(row, textvariable=variable, width=5).pack(side='left', padx=(3, 6))

    def _select_preview_panel(self,index):
        choice,views=self.preview_panels[index]
        for name,view in views.items():
            view.pack_forget()
            if name==choice.get():
                view.pack(fill='both',expand=True)
                self._render_preview(view)

    def _show_frame(self, view, frame):
        if self.capture_kind in CALIBRATION_TASKS and not self.board_busy:
            now = time.monotonic()
            result = self.board_results.get(view.name)
            view.board_corners = result['points'] if result and now-result['timestamp'] < 2.5 else []
            if now-self.board_last_submit.get(view.name, 0) >= .7:
                try:
                    self.board_queue.put_nowait((self.board_generation, self.board_config, view.name, frame, now))
                    self.board_last_submit[view.name] = now
                except queue.Full:
                    pass
        else:
            view.board_corners = []
        view.set_frame(frame)
        other = self.preview_panels[1][1]['彩色相机' if view is self.usb_view else '海康相机']
        other.board_corners = view.board_corners
        other.set_frame(frame)
        self._render_preview(view)
        self._render_preview(other)

    def _refresh_exposure_overlay(self):
        for _, views in self.preview_panels:
            for name in ('海康相机', '彩色相机'):
                self._render_preview(views[name])

    def _render_preview(self, view):
        view.show_exposure_warning = (self.exposure_overlay.get() and
                                      (self.preview_active or self.capture_kind in ('focus', *CALIBRATION_TASKS)))
        view.render(focusing=self.capture_kind == 'focus')

    def _roi_kind(self, button):
        if self.capture_kind == 'focus' and not self.capture_stop_event.is_set():
            return 'focus' if button == 1 else 'exposure'
        if self.preview_active and button == 1:
            return 'exposure'
        return None

    def _roi_start(self, view, event, button=1):
        kind = self._roi_kind(button)
        if kind is None or view.drag_kind is not None:
            return
        view.drag_start = view.point(event.x, event.y)
        if view.drag_start is not None:
            view.drag_kind = kind
            if kind == 'focus':
                self._select_focus_audio(view)

    def _roi_move(self, view, event, button=1):
        if view.drag_kind is not None and view.drag_kind == self._roi_kind(button):
            view.draw_box(view.drag_kind, view.drag_box(event.x, event.y))

    def _roi_end(self, view, event, button=1):
        kind = self._roi_kind(button)
        if kind is None or view.drag_kind != kind:
            return
        candidate = view.drag_box(event.x, event.y)
        view.drag_start = None
        view.drag_kind = None
        if candidate is None:
            return
        x0, y0, x1, y1 = candidate
        if x1 - x0 > .01 and y1 - y0 > .01:
            if kind == 'exposure':
                canonical = self.hik_view if view.name == '海康相机' else self.usb_view
                canonical.exposure_roi = candidate
                view.exposure_roi = candidate
                self._render_preview(view)
                return
            if view.frame is not None:
                h, w = view.frame.shape[:2]
                scale = min(1., 1100 / w, 750 / h)
                if (x1 - x0) * w * scale <= 11 or (y1 - y0) * h * scale <= 11:
                    self.append('选区太小，请选大一些的区域。')
                    self._render_preview(view)
                    return
            canonical = self.hik_view if view.name == '海康相机' else self.usb_view
            canonical.focus_roi = candidate
            canonical.exposure_roi = candidate
            view.focus_roi = candidate
            view.exposure_roi = candidate
            view.set_focus_zoom(True)
            if view.name == '海康相机':
                self.capture_commands.put(('roi', *candidate))
            else:
                self._reset_usb_focus()
        self._render_preview(view)

    def _meter_targets(self):
        targets = {}
        focus = self.capture_kind == 'focus' and not self.capture_stop_event.is_set()
        if self.preview_active or focus:
            if self.hik_view.frame is not None:
                targets['海康'] = self.capture_commands if focus else self.preview_commands
            if self.usb_meter_ready and not self.usb_stop.is_set() and self.usb_view.frame is not None:
                targets['USB'] = self.usb_commands
        return targets

    def _update_exposure_options(self):
        usb = self.exposure_camera.get() == 'FHD C3 Camera（彩色）'
        self.manual_exposure_box.configure(
            textvariable=self.usb_exposure if usb else self.exposure,
            values=self.usb_exposure_values if usb else
            ('500', '1000', '2000', '3000', '5000', '7500', '10000', '15000', '20000',
             '25000', '30000', '40000', '50000', '100000', str(HIK_EXPOSURE_MAX_US)),
        )

    def _manual_exposure_us(self, source):
        entry = self.exposure if source == '海康' else self.usb_exposure
        try:
            exposure = float(entry.get())
        except ValueError:
            raise ValueError('请输入有效的曝光时间（微秒）') from None
        if not math.isfinite(exposure) or exposure <= 0:
            raise ValueError('曝光时间必须大于 0')
        if source == '海康' and exposure > HIK_EXPOSURE_MAX_US:
            raise ValueError(f'海康曝光不能超过 {HIK_EXPOSURE_MAX_US} 微秒（200 ms）')
        return exposure

    def apply_manual_exposure(self):
        source = '海康' if self.exposure_camera.get() == '海康相机' else 'USB'
        exposure = self._manual_exposure_us(source)
        if self.roi_pending or source in self.manual_pending:
            raise ValueError('请等当前曝光调整完成')
        commands = self._meter_targets().get(source)
        if commands is not None:
            self.manual_pending.add(source)
            commands.put(('manual', exposure))
        else:
            if source == 'USB':
                if (self.preview_active or self.capture_kind == 'focus') and self.usb_thread is not None and self.usb_view.frame is None:
                    raise ValueError('请等待 USB 相机画面出现后再应用曝光')
                if self.usb_view.frame is not None and not self.usb_meter_ready:
                    raise ValueError('当前 USB 相机未提供手动曝光控制')
                self.usb_manual_exposure = exposure
            self.append(f'{source} 手动曝光已设为 {exposure:g} 微秒，下次启动时应用。')

    def meter_selected_roi(self):
        targets = self._meter_targets()
        if self.roi_pending or self.manual_pending or not targets:
            return
        regions = {'海康': self.hik_view.exposure_roi, 'USB': self.usb_view.exposure_roi}
        selected = {source: commands for source, commands in targets.items() if regions[source] is not None}
        if not selected:
            if any(region is not None for region in regions.values()):
                messagebox.showinfo('相机暂不能测光', '已框选的相机当前没有可用的曝光控制。')
            else:
                messagebox.showinfo('请先框选', '请先在右侧画面上拖框选择测光区域。')
            return
        self.roi_pending = set(selected)
        self.roi_button.state(['disabled'])
        self.status.set('正在按框选区域自动曝光…')
        for source, commands in selected.items():
            commands.put(('auto_roi', regions[source]))

    def focus_command(self,key):
        if self.capture_kind == 'focus':
            if key == ord('m') and (self.roi_pending or self.manual_pending):
                return
            if key == ord('b'):
                self._reset_usb_focus()
            self.capture_commands.put(key)

    def _reset_usb_focus(self):
        self.usb_focus_history.clear()
        self.usb_focus_best = 0.0

    def _select_focus_audio(self, view):
        self.focus_audio_view = view
        self.focus_audio_text.set(f'提示音：{view.name}（点击画面切换）')

    def _update_usb_focus(self, frame):
        import cv2
        from statistics import median
        from camera_metrics import focus_score

        gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        height, width = gray.shape
        scale = min(1., 1100 / width, 750 / height)
        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        height, width = gray.shape
        x0, y0, x1, y1 = self.usb_view.focus_roi or (.2, .2, .8, .8)
        score, saturation = focus_score(gray[int(y0 * height):int(y1 * height), int(x0 * width):int(x1 * width)])
        self.usb_focus_history = (self.usb_focus_history + [score])[-5:]
        score = median(self.usb_focus_history)
        self.usb_focus_best = max(score, self.usb_focus_best)
        ratio = score / self.usb_focus_best if self.usb_focus_best else 0.
        self.usb_focus_text.set(f'USB | 清晰度 {score:.1f} / 最高 {self.usb_focus_best:.1f} | 相对 {ratio:.0%} | 极暗或过亮 {saturation:.0%}')
        if self.focus_audio_view is self.usb_view:
            self.focus_tone.update(score, ratio, saturation)

    def _build_reconstruction(self,f):
        self.pathrow(f,'采集文件夹',self.view_folder,'dir')
        self.pathrow(f,'标定参数 XML',self.calibration,filetypes=[('标定 XML','*.xml'),('所有文件','*.*')])
        r=ttk.Frame(f);r.pack(fill='x',pady=12)
        ttk.Label(r,text='忽略最细编码位（每方向）').pack(side='left');ttk.Combobox(r,textvariable=self.bits,values=['0','1','2'],state='readonly',width=5).pack(side='left',padx=8)
        ttk.Label(r,text='相机采样间隔（像素）').pack(side='left');ttk.Combobox(r,textvariable=self.step,values=['1','2','4','8'],width=6).pack(side='left',padx=8)
        ttk.Button(f,text='生成单视角点云',command=self.reconstruct).pack(anchor='w',pady=8)
        box = ttk.LabelFrame(f, text='相机与投影仪标定', padding=8)
        box.pack(fill='x', pady=10)
        self.pathrow(box,'标定采集文件夹',self.calibration_capture_folder,'dir')
        self._build_target_options(box)
        ttk.Button(box,text='求内外参',command=self.calibrate).pack(anchor='w',pady=6)

    def _build_merge(self,f):
        ttk.Label(f,text='ChArUco 底板多视角重建与拼接',font=('Microsoft YaHei UI',13,'bold')).pack(anchor='w',pady=5)
        self.pathrow(f,'扫描会话文件夹',self.scan_folder,'dir')
        self.pathrow(f,'标定 XML 文件',self.calibration,filetypes=[('标定 XML','*.xml'),('所有文件','*.*')])
        r=ttk.Frame(f);r.pack(fill='x',pady=5)
        for label,var,width in [('底板方格列',self.board_columns,4),('行',self.board_rows,4),('方格 mm',self.board_size,6),('编码 mm',self.board_marker,6),('采样间隔',self.step,4),('忽略细位',self.bits,4)]:
            ttk.Label(r,text=label).pack(side='left');ttk.Entry(r,textvariable=var,width=width).pack(side='left',padx=(3,9))
        r=ttk.Frame(f);r.pack(fill='x',pady=5)
        ttk.Label(r,text='裁剪半径 mm').pack(side='left');ttk.Entry(r,textvariable=self.radius,width=6).pack(side='left',padx=6)
        ttk.Label(r,text='离盘面 mm').pack(side='left');ttk.Entry(r,textvariable=self.clearance,width=6).pack(side='left',padx=6)
        ttk.Button(f,text='重建并拼接',command=self.charuco_batch).pack(anchor='w',pady=8)

    def choose_cal_dir(self):
        value=filedialog.askdirectory(initialdir=str(DATA))
        if value:self.marker_calibration.set(value)

    def _build_viewer(self,f):
        self.pathrow(f,'PLY 文件',self.ply,filetypes=[('PLY 点云或网格','*.ply'),('所有文件','*.*')])
        r=ttk.Frame(f);r.pack(fill='x',pady=8)
        ttk.Button(r,text='打开三维模型',command=self.view).pack(side='left',padx=(0,10))
        ttk.Checkbutton(r,text='保留文件颜色（不勾选则按深度上色）',variable=self.keep_colors).pack(side='left')
        ttk.Button(f,text='打开扫描数据文件夹',command=lambda: os.startfile(str(DATA / 'object_scans'))).pack(anchor='w')

    def _build_advanced(self,f):
        ttk.Label(f,text='以下为针对既有数据开发的专用试验，不是通用自动标定工具。',wraplength=900).pack(anchor='w',pady=6)
        r=ttk.Frame(f);r.pack(fill='x',pady=8)
        ttk.Button(r,text='11 月 16 日标定留出验证',command=lambda: self.run('标定留出验证','validate_calibration_split.py',[])).pack(side='left',padx=(0,8))
        ttk.Button(r,text='旧长方体固定轴拟合',command=lambda: self.run('旧固定轴拟合','尝试固定转轴拼接.py',[])).pack(side='left')
        self.pathrow(f,'回环扫描文件夹',self.scan_folder,'dir')
        r=ttk.Frame(f);r.pack(fill='x',pady=5);ttk.Label(r,text='ROI x1 y1 x2 y2').pack(side='left');ttk.Entry(r,textvariable=self.roi,width=25).pack(side='left',padx=6);ttk.Label(r,text='深度下限 上限 mm').pack(side='left');ttk.Entry(r,textvariable=self.depth,width=15).pack(side='left',padx=6)
        ttk.Button(f,text='比较旧长方体 0000 / 0004',command=self.compare).pack(anchor='w',pady=8)
        ttk.Label(f,text='该比较脚本依赖 view_0000 / view_0004 内的 box_view_10mm.ply，并会覆盖既有比较结果。',wraplength=900).pack(anchor='w')

    def append(self,text):
        self.log.insert('end', text + '\n')
        if self.log_path is not None:
            try:
                self.log_path.parent.mkdir(parents=True, exist_ok=True)
                with self.log_path.open('a', encoding='utf-8') as stream:
                    stream.write(f'[{datetime.now():%Y-%m-%d %H:%M:%S.%f}] {text}\n')
            except OSError as exc:
                self.log.insert('end', f'日志文件无法写入：{exc}\n')
                self.log_path = None
        self.log.see('end')

    def open_log_file(self):
        if self.log_path is None:
            messagebox.showerror('日志文件不可用', '当前会话的运行日志未能写入文件。')
            return
        try:
            os.startfile(str(self.log_path))
        except OSError as exc:
            messagebox.showerror('打开日志失败', str(exc))

    def run(self,title,script,args,on_success=None):
        if self.capture_thread is not None:
            messagebox.showinfo('正在采集','请先点击当前采集按钮停止。');return
        if self.preview_next is not None:
            messagebox.showinfo('正在释放相机','请稍候。');return
        if self.preview_active or self.preview_thread is not None:
            self.preview_next = lambda: self.run(title,script,args,on_success)
            self.stop_preview()
            self._stop_usb()
            return
        if self.process is not None:
            messagebox.showinfo('正在运行','请先结束当前任务。相机预览或采集请在其窗口按 Q 退出。');return
        cmd=[sys.executable,'-u',str(SCRIPTS/script),*map(str,args)]
        try:
            self.process=subprocess.Popen(cmd,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding='utf-8',errors='replace',env={**os.environ,'PYTHONUTF8':'1','PYTHONUNBUFFERED':'1'},creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        except OSError as exc:
            messagebox.showerror('启动失败',str(exc));return
        process=self.process;self.task_has_warnings=False;self.status.set('运行中：'+title);self.append('▶ '+title)
        def read():
            for line in process.stdout: self.messages.put(('line',line.rstrip()))
            code=process.wait();self.messages.put(('done',(title,code,on_success)))
        threading.Thread(target=read,daemon=True).start()

    def restart_window(self):
        if self.close_requested:
            return
        if (self.capture_thread is not None or self.process is not None) and not messagebox.askyesno(
                '重启操作台', '当前采集或计算任务将停止，未完成的采集可能不完整。确定重启吗？'):
            return
        try:
            # 小进程先等待本进程退出，再启动操作台，避免两份程序同时占用相机。
            subprocess.Popen([sys.executable, str(Path(__file__).resolve()),
                              '--restart-after', str(os.getpid())], cwd=ROOT,
                             creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0),
                             close_fds=True)
        except OSError as exc:
            messagebox.showerror('重启失败', str(exc))
            return
        self.close_window()

    def close_window(self):
        if self.close_requested:
            return
        self.close_requested = True
        self.close_deadline = time.monotonic() + 10
        self._save_settings()
        self.preview_next = None
        self.capture_stop_event.set()
        self.manual_motion_stop.set()
        self.stop_preview()
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
        self.status.set('正在关闭并释放设备…')
        if (self.preview_thread is None and self.usb_thread is None and self.capture_thread is None
                and self.manual_motion_thread is None):
            self.destroy()

    def _report_roi(self, source, payload):
        self.roi_pending.discard(source)
        if isinstance(payload, dict):
            if source == '海康':
                self.exposure.set(str(round(payload['exposure_us'])))
            else:
                self.usb_exposure.set(str(round(payload['exposure_us'])))
                self._reset_usb_focus()
            exposure_label = '当前曝光' if payload.get('no_usable_signal') else '曝光已锁定为'
            self.append(f"{source} {exposure_label} {payload['exposure_us']:.0f} 微秒，"
                        f"P90={payload['p90']:.0f}，过亮比例={payload['clipped']:.1%}。{payload['status']}。")
        else:
            self.append(f'{source} 测光失败：{payload}')
        if not self.roi_pending:
            self.status.set('区域测光结束，请查看运行日志')

    def _report_manual_exposure(self, source, result):
        self.manual_pending.discard(source)
        if isinstance(result, str):
            self.append(f'{source} 手动曝光设置失败：{result}')
            return
        if source == 'USB':
            self.usb_manual_exposure = result
            self.usb_exposure.set(str(round(result)))
            self._reset_usb_focus()
        else:
            self.exposure.set(f'{result:g}')
        self.append(f'{source} 手动曝光已应用：{result:.0f} 微秒' + ('（最接近请求的可用名义档位）。' if source == 'USB' else '。'))

    def _poll(self):
        try:
            while True:
                event,payload=self.preview_events.get_nowait()
                if event == 'info':
                    self.append(payload)
                    self.status.set(payload)
                elif event == 'projector_shutdown':
                    self.projector_shutdown_pending = False
                    if payload:
                        self.status.set('投影仪关机命令发送失败')
                        self.append(f'投影仪关机失败：{payload}')
                    else:
                        self.status.set('已发送投影仪关机命令')
                        self.append('已向澳典 M8 发送关机命令。')
                elif event == 'roi_auto_result':
                    self._report_roi('海康', payload)
                elif event == 'timing_result':
                    self.projection_timing.set(json.dumps(payload))
                    if payload.get('passed') is False:
                        self.append('当前曝光和增益未通过时序实测，正式采集将逐张等待。')
                        continue
                    seconds = payload['verification_seconds']
                    self.append(f"时序通过并已采用：投图周期至少 {payload['period_seconds']*1000:.0f} ms，"
                                f"发图后 {payload['settle_seconds']*1000:.0f} ms 触发。两组 44 张用时 "
                                f"{seconds[0]:.2f} / {seconds[1]:.2f} 秒，"
                                f"最低格雷码位一致率 {payload['minimum_bit_agreement']:.2%}。")
                elif event == 'usb_roi_result':
                    self._report_roi('USB', payload)
                elif event == 'manual_result':
                    self._report_manual_exposure(*payload)
                elif event == 'usb_ready':
                    self.usb_meter_ready = bool(payload)
                    self.usb_exposure_values = payload
                    self._update_exposure_options()
                    self.append('FHD C3 Camera 实时预览中；低于 1953 微秒的档位实测无效，已屏蔽。曝光时间为驱动名义值。')
                    if not payload:
                        self.append('FHD C3 Camera 未提供手动曝光控制，区域测光不可用。')
                elif event == 'usb_done':
                    self.usb_thread = None
                    self.usb_meter_ready = False
                    self.roi_pending.discard('USB')
                    self.manual_pending.discard('USB')
                    if payload:
                        self.append(f'FHD C3 Camera 预览失败：{payload}')
                    self.usb_view.show_message(payload or 'USB 预览已停止')
                    self.usb_focus_text.set('USB | 无可用画面')
                    if self.capture_kind == 'focus' and self.focus_audio_view is self.usb_view:
                        self._select_focus_audio(self.hik_view)
                    restart, self.usb_restart = self.usb_restart, None
                    if restart and not self.close_requested:
                        self._start_usb()
                elif event == 'focus_status':
                    mode,score,best,ratio,saturation=payload
                    names=['白光：调整相机镜头','竖条纹：调整投影仪','横条纹：调整投影仪']
                    if mode != self.focus_mode:
                        self.focus_mode = mode
                        self._reset_usb_focus()
                    self.focus_text.set(f'{names[mode]}\n海康 | 清晰度 {score:.1f} / 最高 {best:.1f} | 相对 {ratio:.0%} | 极暗或过亮 {saturation:.0%}')
                    if (self.focus_audio_view is self.hik_view and not self.roi_pending
                            and not self.capture_stop_event.is_set()):
                        self.focus_tone.update(score, ratio, saturation)
                elif event == 'capture_busy':
                    self.board_busy = bool(payload)
                    self.capture_one_button.configure(state='normal' if not payload and self.capture_kind == 'calibration' else 'disabled')
                elif event == 'board_detection':
                    generation, name, submitted, result = payload
                    previous = self.board_results.get(name)
                    if (generation == self.board_generation and self.capture_kind in CALIBRATION_TASKS
                            and not self.board_busy and time.monotonic() - submitted < 2.5
                            and (not previous or submitted > previous['timestamp'])):
                        result['timestamp'] = submitted
                        self.board_results[name] = result
                        hik = self.board_results.get('海康相机', {})
                        usb = self.board_results.get('FHD C3 Camera', {})
                        if hik and hik.get('count', 0) < 12:
                            hint = '海康：'+hik['hint']
                        elif usb and usb.get('count', 0) < 12:
                            hint = '彩色：'+usb['hint']
                        else:
                            hint = hik.get('hint') or usb.get('hint') or '移动并倾斜标定板'
                        self.board_text.set(f"海康 {hik.get('count', 0)} 点  ·  彩色 {usb.get('count', 0)} 点\n{hint}")
                elif event == 'board_error':
                    generation, error = payload
                    if generation == self.board_generation and self.capture_kind in CALIBRATION_TASKS:
                        self.board_text.set('角点识别不可用：'+error)
                        self.append('角点识别不可用：'+error)
                elif event == 'pattern_progress':
                    completed, total = payload
                    self.pattern_bar.configure(maximum=total, value=completed)
                    self.pattern_label.configure(text=f'{completed}/{total}')
                elif event == 'manual_motion_done':
                    self.manual_motion_thread = None
                    self.manual_motion_status.set(payload)
                    self.append(payload)
                elif event == 'pose_progress':
                    index, total = payload
                    self.cal_pose_status.set(f'姿态 {index}/{total}')
                    self.status.set(f'正在采集标定姿态 {index}/{total}')
                elif event == 'calibration_session':
                    self.calibration_capture_folder.set(str(payload))
                elif event == 'view_complete':
                    self._queue_live_view(Path(payload))
                elif event == 'live_status':
                    generation, message = payload
                    if generation == self.preview_generation:
                        self.surface_status.set(message)
                        self.append(message)
                elif event == 'live_ready':
                    generation, cloud, mesh = payload
                    if generation == self.preview_generation:
                        for _,views in self.preview_panels:
                            views['点云'].show_geometry(cloud,str(mesh))
                            views['表面'].show_geometry(cloud,str(mesh))
                        self.ply.set(str(Path(mesh)/'surface_poisson_experimental.ply'))
                        self.surface_status.set('三维预览已更新')
                elif event == 'capture_log':
                    self.append(payload)
                elif event == 'capture_done':
                    kind,err=payload
                    self.capture_thread=None;self.capture_kind=None
                    self.board_generation += 1
                    self.board_results.clear()
                    self.board_label.pack_forget()
                    for view in self.preview_ratios:
                        view.board_corners = []
                        view.canvas.delete('board_corner')
                    for name,button in self.capture_buttons.items():
                        button.configure(text=CAPTURE_LABELS[name], state='normal')
                    if kind == 'auto_calibration':
                        self.cal_pose_status.set('采集结束' if not err else '已停止，请查看日志')
                    self.capture_one_button.configure(state='disabled')
                    if 0 < self.pattern_bar['value'] < self.pattern_bar['maximum']:
                        self.pattern_label.configure(text='已停止')
                    self.focus_mode_button.configure(state='disabled');self.focus_reset_button.configure(state='disabled')
                    for view in self.preview_ratios:
                        view.set_focus_mode(False)
                    self.roi_pending.discard('海康')
                    self.manual_pending.discard('海康')
                    self._stop_usb()
                    self.usb_focus_label.pack_forget()
                    self.focus_audio_label.pack_forget()
                    self.focus_text.set('')
                    self.roi_hint.set('分别在两台画面左键拖框，蓝框为各自的曝光区域。')
                    self.preview_button.configure(state='normal')
                    self.status.set('采集已结束' if not err else '采集已停止或失败：'+err)
                    self.append(self.status.get())
                    self.hik_view.show_message('采集已结束，可启动实时预览')
                elif event == 'error':
                    self.append('海康预览失败：'+payload)
                    self.status.set('海康预览失败')
                    self.hik_view.show_message('海康预览失败：'+payload)
                elif event == 'done':
                    self.preview_thread=None
                    self.roi_pending.discard('海康')
                    self.manual_pending.discard('海康')
                    if not self.preview_active:
                        self._finish_preview()
        except queue.Empty: pass
        try:
            frame=self.preview_frames.get_nowait()
            if ((self.preview_active and self.preview_thread is not None) or
                    (self.capture_thread is not None and not self.capture_stop_event.is_set())):
                self._show_frame(self.hik_view, frame)
        except queue.Empty: pass
        try:
            frame = self.usb_frames.get_nowait()
            if self.usb_thread is not None and not self.usb_stop.is_set():
                self._show_frame(self.usb_view, frame)
                if (self.capture_kind == 'focus' and self.focus_mode is not None
                        and not self.capture_stop_event.is_set() and not (self.roi_pending or self.manual_pending)):
                    self._update_usb_focus(frame)
        except queue.Empty: pass
        if (self.camera_refresh_pending and not self.close_requested
                and self.preview_thread is None and self.usb_thread is None):
            self.camera_refresh_pending = False
            self.preview_button.state(['!disabled'])
            self.checked(self._start_preview)
        self.camera_refresh_button.state(
            ['disabled'] if self.camera_refresh_pending or self.capture_thread is not None
            or self.preview_next is not None or self.process is not None or self.close_requested
            else ['!disabled'])
        busy = self.roi_pending or self.manual_pending
        self.roi_button.state(['!disabled'] if not busy and self._meter_targets() else ['disabled'])
        self.projector_shutdown_button.state(
            ['disabled'] if self.projector_shutdown_pending or self.capture_thread is not None
            or self.preview_next is not None else ['!disabled'])
        if self.capture_kind == 'focus':
            self.focus_mode_button.state(['disabled'] if busy else ['!disabled'])
        self._update_manual_controls()
        if self.close_requested:
            if ((self.preview_thread is None and self.usb_thread is None and self.capture_thread is None
                and self.manual_motion_thread is None)
                    or time.monotonic() >= self.close_deadline):
                self.destroy()
                return
        try:
            while True:
                kind,payload=self.messages.get_nowait()
                if kind=='line':
                    self.append(payload)
                    if payload.startswith('警告'): self.task_has_warnings=True
                    if payload.startswith('拼接结果: '): self.ply.set(payload[len('拼接结果: '):].strip())
                else:
                    title,code,callback=payload;self.process=None;self.status.set(f'{title}：'+(('完成（有质量警告，请查看日志）' if self.task_has_warnings else '完成') if code==0 else f'失败（{code}）'));self.append(self.status.get())
                    if code==0 and callback: callback()
        except queue.Empty: pass
        self.after(100,self._poll)

    def camera_args(self):
        gain=float(self.gain.get())
        if not math.isfinite(gain) or gain<0: raise ValueError('增益不能小于 0')
        exposure=self._manual_exposure_us('海康')
        return ['--gain-db',str(gain),'--exposure-us',str(exposure)]

    def checked(self,action):
        try: action()
        except (ValueError, OSError) as exc: messagebox.showerror('参数错误',str(exc))

    def preview(self):
        def go():
            if self.camera_refresh_pending:
                return
            if self.preview_active or self.preview_thread is not None:
                self.stop_preview()
                return
            self._start_preview()
        self.checked(go)

    def _start_preview(self):
        if self.process is not None or self.capture_thread is not None:
            raise ValueError('请先结束当前任务。')
        self.camera_args()
        self.preview_frames = queue.Queue(maxsize=1)
        self.preview_commands = queue.Queue()
        self.preview_stop_event.clear()
        self.preview_active = True
        for _, views in self.preview_panels:
            views['海康相机'].show_message('正在连接海康相机…')
        self.preview_button.configure(text='停止实时预览')
        self.preview_thread = threading.Thread(target=self._preview_worker,
            args=(float(self.exposure.get()), float(self.gain.get())), daemon=True)
        self.preview_thread.start()
        self._start_usb()

    def refresh_cameras(self):
        def go():
            if self.capture_thread or self.preview_next or self.process or self.camera_refresh_pending:
                return
            self.camera_args()
            self.camera_refresh_pending = True
            self.preview_button.state(['disabled'])
            self.camera_refresh_button.state(['disabled'])
            self.stop_preview()
            self._stop_usb()
            self.roi_pending.clear()
            self.manual_pending.clear()
            self.board_generation += 1
            self.board_last_submit.clear()
            self.board_results.clear()
            self._reset_usb_focus()
            for _, views in self.preview_panels:
                for name in ('海康相机', '彩色相机'):
                    view = views[name]
                    view.reset_selection()
                    view.show_message('正在重新连接相机…')
            self.status.set('正在重新连接相机，已清空框选区域…')
            self.append('刷新相机：清空两台相机的曝光框和调焦框，等待旧连接释放。')
        self.checked(go)

    def stop_preview(self):
        self.preview_active = False
        self.preview_stop_event.set()
        if self.preview_next is None:
            self._stop_usb()
        self.status.set('正在停止相机预览…')
        if self.preview_thread is None:
            self._finish_preview()

    def _finish_preview(self):
        self.preview_button.configure(text='启动实时预览')
        self.hik_view.show_message('海康预览已停止')
        if self.preview_next is not None:
            callback, self.preview_next = self.preview_next, None
            self.after_idle(callback)
        elif not self.camera_refresh_pending:
            self.status.set('海康预览已停止')

    def _preview_worker(self,exposure,gain):
        import time
        saved={};created=opened=grabbing=initialized=False
        try:
            from preview import (MvCamera, MV_CC_DEVICE_INFO_LIST, MV_CC_DEVICE_INFO,
                MV_USB_DEVICE, MV_ACCESS_Exclusive, MVCC_ENUMVALUE,
                check, set_float_parameter, run_roi_auto_exposure,
                cast, POINTER)
            from calibration_capture import get_frame
            camera=MvCamera()
            check(MvCamera.MV_CC_Initialize(),'初始化相机 SDK');initialized=True
            devices=MV_CC_DEVICE_INFO_LIST()
            check(MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE,devices),'搜索 USB 相机')
            if devices.nDeviceNum != 1: raise RuntimeError(f'发现 {devices.nDeviceNum} 台海康相机，请只连接一台')
            info=cast(devices.pDeviceInfo[0],POINTER(MV_CC_DEVICE_INFO)).contents
            check(camera.MV_CC_CreateHandle(info),'创建相机句柄');created=True
            check(camera.MV_CC_OpenDevice(MV_ACCESS_Exclusive,0),'打开相机（请关闭其他相机软件）');opened=True
            for name in ('TriggerMode','ExposureAuto','GainAuto'):
                state=MVCC_ENUMVALUE();check(camera.MV_CC_GetEnumValue(name,state),'读取 '+name)
                saved[name]=state.nCurValue
                check(camera.MV_CC_SetEnumValue(name,0),'设置 '+name)
            if exposure is not None:set_float_parameter(camera,'ExposureTime',exposure)
            set_float_parameter(camera,'Gain',gain)
            check(camera.MV_CC_StartGrabbing(),'启动取流');grabbing=True
            self.preview_events.put(('info','海康相机实时预览中'))
            while not self.preview_stop_event.is_set():
                try:command=self.preview_commands.get_nowait()
                except queue.Empty:command=None
                if command and command[0]=='auto_roi':
                    try:
                        result = run_roi_auto_exposure(camera, command[1], cancelled=self.preview_stop_event.is_set,
                                                       diagnostic=lambda text: self.preview_events.put(('capture_log', text)))
                    except Exception as exc: result=str(exc)
                    self.preview_events.put(('roi_auto_result',result))
                elif command and command[0] == 'manual':
                    try:
                        set_float_parameter(camera, 'ExposureTime', command[1])
                        result = command[1]
                    except Exception as exc:
                        result = str(exc)
                    self.preview_events.put(('manual_result', ('海康', result)))
                img=get_frame(camera)
                put_latest(self.preview_frames, img)
                time.sleep(0.03)
        except Exception as exc:
            self.preview_events.put(('error',str(exc)))
        finally:
            if grabbing:camera.MV_CC_StopGrabbing()
            if opened:
                for name,value in saved.items():camera.MV_CC_SetEnumValue(name,value)
                camera.MV_CC_CloseDevice()
            if created:camera.MV_CC_DestroyHandle()
            if initialized:MvCamera.MV_CC_Finalize()
            self.preview_events.put(('done', None))

    def _start_usb(self):
        if self.usb_thread is not None:
            if self.usb_stop.is_set():
                self.usb_restart = True
            return
        self.usb_stop.clear()
        self.usb_meter_ready = False
        self.usb_commands = queue.Queue()
        self.usb_frames = queue.Queue(maxsize=1)
        self.usb_view.show_message('正在连接 FHD C3 Camera…')
        self.usb_thread = threading.Thread(target=self._usb_worker, args=(self.usb_manual_exposure,), daemon=True)
        self.usb_thread.start()

    def _stop_usb(self):
        self.usb_restart = None
        self.usb_stop.set()
        self.usb_meter_ready = False
        self.usb_stream_ready.clear()

    def _usb_worker(self, manual_us):
        error = None
        try:
            import cv2
            from usb_camera import (
                discover, exposure_levels, exposure_us, meter, open_camera, read_exposure,
                read_frame, set_exposure, set_manual_exposure, settled_frame, lock_texture_settings, projected_frame,
            )

            with discover() as (index, control, proc_amp):
                capture, frame = open_camera(index)
                original = None
                texture_settings = None
                texture_restore = ExitStack()
                try:
                    levels = exposure_levels(control)
                    if levels:
                        try:
                            original = read_exposure(control)
                        except RuntimeError:
                            levels = range(0)
                    if manual_us is not None and levels:
                        self.usb_commands.put(('manual', manual_us))
                    self.preview_events.put(('usb_ready', tuple(str(round(exposure_us(level))) for level in levels)))
                    self.usb_stream_ready.set()
                    while not self.usb_stop.is_set():
                        try:
                            command, value = self.usb_commands.get_nowait()
                        except queue.Empty:
                            pass
                        else:
                            if command in ('texture', 'calibration'):
                                request = value
                                if request.set_running_or_notify_cancel():
                                    try:
                                        first = texture_settings is None
                                        if texture_settings is None:
                                            if not levels:
                                                raise RuntimeError('FHD C3 Camera 不支持锁定曝光')
                                            with ExitStack() as rollback:
                                                requested = self.usb_manual_exposure if command == 'calibration' else None
                                                texture_settings = lock_texture_settings(control, proc_amp, levels, rollback, requested)
                                                texture_restore.enter_context(rollback.pop_all())
                                        read_projected = projected_frame if command == 'calibration' and not first else settled_frame
                                        frame = read_projected(capture, self.capture_stop_event)
                                    except Exception as exc:
                                        request.set_exception(exc)
                                    else:
                                        request.set_result((frame, texture_settings))
                                continue
                            try:
                                if command == 'manual':
                                    result = set_manual_exposure(control, levels, value)
                                else:
                                    result = meter(capture, control, levels, value, self.usb_stop)
                            except Exception as exc:
                                result = str(exc)
                            if command == 'manual':
                                self.preview_events.put(('manual_result', ('USB', result)))
                            else:
                                self.preview_events.put(('usb_roi_result', result))
                            if self.usb_stop.is_set():
                                break
                            frame = settled_frame(capture, self.usb_stop) if command == 'manual' else read_frame(capture)
                        put_latest(self.usb_frames, cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                        if self.usb_stop.wait(.03):
                            break
                        frame = read_frame(capture)
                finally:
                    try:
                        try:
                            texture_restore.close()
                        finally:
                            if original is not None:
                                set_exposure(control, *original)
                    finally:
                        capture.release()
        except Exception as exc:
            if not self.usb_stop.is_set():
                error = str(exc)
        finally:
            self.usb_stream_ready.clear()
            self.preview_events.put(('usb_done', error))

    def focus_guide(self):
        if self.capture_kind=='focus':self.capture_stop_event.set();self.status.set('正在停止调焦…');return
        self.checked(lambda:self._toggle_capture('focus',self._capture_camera_config()))

    def timing_capture(self):
        if self.capture_kind == 'timing':
            self.capture_stop_event.set()
            return

        def start():
            config = self._capture_camera_config()
            if config['projection'] != 'm8_usb':
                raise ValueError('请先将投影方式设为澳典 M8 USB')
            self._toggle_capture('timing', config)

        self.checked(start)

    def shutdown_projector(self):
        if self.projector_shutdown_pending or self.capture_thread is not None or self.preview_next is not None:
            return
        self.projector_shutdown_pending = True
        self.projector_shutdown_button.state(['disabled'])
        self.status.set('正在发送投影仪关机命令…')
        threading.Thread(target=self._shutdown_projector_worker, daemon=True).start()

    def _shutdown_projector_worker(self):
        script = SCRIPTS / 'm8-projector' / 'shutdown_m8.ps1'
        error = None
        try:
            result = subprocess.run(
                ['powershell.exe', '-NoProfile', '-NonInteractive', '-File', str(script)],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace', timeout=15,
                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0),
            )
            if result.returncode:
                error = '\n'.join(result.stdout.strip().splitlines()[:2]) or f'退出码 {result.returncode}'
        except (OSError, subprocess.TimeoutExpired) as exc:
            error = str(exc)
        self.preview_events.put(('projector_shutdown', error))

    def capture_one(self):
        if self.capture_thread is not None and self.capture_kind == 'calibration':
            if self.capture_commands.empty():self.capture_commands.put(32)
            self.append('已请求采集当前视角；采集过程中请保持物体或标定板不动。')

    def _toggle_capture(self,kind,config):
        if self.manual_motion_thread is not None:
            raise ValueError('请等云台手动动作结束，或先点击停止。')
        if self.camera_refresh_pending:
            raise ValueError('相机正在重新连接，请稍候。')
        if self.projector_shutdown_pending:
            raise ValueError('请等投影仪关机命令发送完成')
        if self.capture_thread is not None:
            if self.capture_kind==kind:
                self.capture_stop_event.set();self.status.set('正在停止采集…')
            else:messagebox.showinfo('正在采集','请先停止当前采集。')
            return
        if self.process is not None:raise ValueError('请先结束当前任务')
        if self.preview_active or self.preview_thread is not None:
            if self.preview_next is not None:raise ValueError('正在释放相机，请稍候')
            self.preview_next=lambda:self._toggle_capture(kind,config)
            self.stop_preview();return
        self.capture_stop_event.clear()
        while not self.capture_commands.empty():
            try:self.capture_commands.get_nowait()
            except queue.Empty:break
        self.capture_kind=kind
        if kind in CALIBRATION_TASKS:
            self.board_generation += 1
            self.board_config = config['board']
            self.board_busy = False
            self.board_last_submit.clear(); self.board_results.clear()
            columns, rows, _, _, board_type = config['board']
            units = '内角点' if board_type == 'chessboard' else '方格'
            self.board_text.set(f'本次标定板规格：{columns}×{rows} {units}')
            self.board_label.pack(anchor='w', pady=3)
            if kind == 'auto_calibration':
                self.cal_pose_status.set(f'准备 {len(config["poses"])} 个姿态…')
        if kind == 'focus':
            from camera_metrics import FocusTone

            self.roi_hint.set('左键拖框用于调焦和曝光，右键只调整曝光框。')
            self.focus_mode = None
            self._reset_usb_focus()
            self.focus_tone = FocusTone()
            self._select_focus_audio(self.hik_view)
            self.usb_focus_text.set('USB | 等待调焦画面')
            self.usb_focus_label.pack(after=self.focus_label, anchor='w', pady=3)
            self.focus_audio_label.pack(after=self.usb_focus_label, anchor='w', pady=3)
            for view in self.preview_ratios:
                view.set_focus_mode(True)
            if self.hik_view.focus_roi is not None:
                self.capture_commands.put(('roi', *self.hik_view.focus_roi))
        for name,button in self.capture_buttons.items():
            button.configure(text=STOP_LABELS[name] if name==kind else CAPTURE_LABELS[name],
                             state='normal' if name==kind else 'disabled')
        self.capture_one_button.configure(state='normal' if kind == 'calibration' else 'disabled')
        self.focus_mode_button.configure(state='normal' if kind=='focus' else 'disabled');self.focus_reset_button.configure(state='normal' if kind=='focus' else 'disabled')
        self.preview_button.configure(state='disabled')
        self.hik_view.show_message('正在启动采集…')
        self.status.set('正在启动采集…')
        self.pattern_bar.configure(value=0)
        self.pattern_label.configure(text='待采集')
        self.capture_thread=threading.Thread(target=self._capture_worker,args=(kind,config),daemon=True)
        self._start_usb()
        self.capture_thread.start()

    def _capture_worker(self,kind,config):
        error = None
        try:
            from calibration_capture import main
            from wired_gimbal import CalibrationMotion, ObjectMotion, WiredGimbal
            if kind == 'timing':
                main(mode='timing', exposure_us=config['exposure'], gain_db=config['gain'],
                     ui=EmbeddedCaptureUI(self), projection_backend=config['projection'])
                return
            if kind == 'focus':
                from focus_assistant import main as focus_main
                focus_main(ui=EmbeddedCaptureUI(self), exposure_us=config['exposure'], gain_db=config['gain'],
                           projection_backend=config['projection'])
                return
            wired = kind in ('automatic', 'auto_calibration')
            device = WiredGimbal(**config['gimbal'], cancelled=self.capture_stop_event.is_set) if wired else nullcontext()
            with device as gimbal:
                ui = EmbeddedCaptureUI(self, gimbal)
                controller = board_motion = detector = None
                calibration = kind in CALIBRATION_TASKS
                if calibration:
                    from calibration_guidance import CalibrationGuidance
                    detector = CalibrationGuidance(*config['board'])
                if kind == 'automatic':
                    controller = ObjectMotion(gimbal, config['views'], config['loop'], config['pitch'])
                    self.capture_commands.put(32)
                elif kind == 'auto_calibration':
                    board_motion = CalibrationMotion(gimbal, config['poses'])
                main(mode='calibration' if calibration else 'object',
                     nominal_step_degrees=controller.nominal_step_degrees if controller else None,
                     auto_turntable=controller, exposure_us=config['exposure'], gain_db=config['gain'], ui=ui,
                     read_texture_frame=ui.texture_frame if controller else None,
                     read_calibration_frame=ui.calibration_frame if calibration else None,
                     projection_backend=config['projection'], timing_profile=config['timing_profile'],
                     calibration_motion=board_motion, board_detector=detector)
        except Exception as exc:
            if not self.capture_stop_event.is_set():
                error = str(exc)
                self.preview_events.put(('capture_log','采集失败：'+error))
        finally:
            self.preview_events.put(('capture_done',(kind,error)))

    def _capture_camera_config(self):
        self.camera_args()
        try:
            timing_profile = json.loads(self.projection_timing.get())
        except ValueError:
            timing_profile = None
        return {'exposure': float(self.exposure.get()), 'gain': float(self.gain.get()),
                'projection': 'm8_usb' if self.projection_choice.get() == '澳典 M8 USB' else 'hdmi',
                'timing_profile': timing_profile}

    def _wired_settings(self):
        port = self.serial_port.get()
        interval, settle = int(self.interval_ms.get()), float(self.settle.get())
        if not port:
            raise ValueError('请连接 Nano 并选择 USB 串口。')
        if interval not in INTERVALS_MS or not math.isfinite(settle) or not 0 <= settle <= 30:
            raise ValueError('请选择有效转速，稳定等待时间须为 0～30 秒。')
        return {'port': port, 'interval_ms': interval, 'settle_seconds': settle}

    def refresh_live_preview(self):
        def go():
            scan = self.require(self.scan_folder, 'dir')
            session = json.loads((scan/'session.json').read_text(encoding='utf8'))
            views = [v for v in session.get('views', []) if v.get('status') == 'complete']
            if not views: raise ValueError('扫描文件夹中没有完整视角')
            self._queue_live_view(scan/views[-1]['folder'], force=True)
        self.checked(go)

    def _queue_live_view(self, folder, force=False):
        if self.continuation_base and folder.parent != self.continuation_base:
            (folder.parent/'continuation.json').write_text(json.dumps({'base_scan':str(self.continuation_base)},ensure_ascii=False),encoding='utf8')
            self.continuation_base = None
        self.scan_folder.set(str(folder.parent))
        self.view_folder.set(str(folder))
        if not force and not self.live_3d.get(): return
        calibration = Path(self.calibration.get())
        if not calibration.is_file():
            self.surface_status.set('三维预览暂停：请在“标定与重建”页选择有效标定 XML')
            return
        self.preview_generation += 1
        args = [str(folder.parent), str(calibration), '--columns', self.board_columns.get(),
                '--rows', self.board_rows.get(), '--square-size', self.board_size.get(),
                '--marker-size', self.board_marker.get(), '--radius', self.radius.get(),
                '--clearance', self.clearance.get(), '--step', self.step.get(), '--bits', self.bits.get()]
        self.preview_jobs.put((self.preview_generation, args))
        self.append(f'后台重建标定：{calibration.resolve()}')
        self.surface_status.set(f'{folder.name} 已采集，后台排队重建…')

    def _live_reconstruction_worker(self):
        while True:
            generation, args = self.preview_jobs.get()
            while not self.preview_jobs.empty():
                generation, args = self.preview_jobs.get_nowait()
            self.preview_events.put(('live_status',(generation,'正在后台计算 S08 曲面预览…')))
            cmd = [sys.executable, '-u', str(SCRIPTS/'live_reconstruction.py'), *args]
            try:
                def run_scan(scan_path, ancestry):
                    scan_path=Path(scan_path).resolve()
                    if scan_path in ancestry: raise ValueError('续采记录出现循环引用')
                    continuation=scan_path/'continuation.json'
                    if continuation.is_file():
                        base=Path(json.loads(continuation.read_text(encoding='utf8'))['base_scan']).resolve()
                        prior=base/'live_preview'; valid=False
                        try:
                            report=json.loads((prior/'info.json').read_text(encoding='utf8'))
                            valid=((prior/'s08_rays.npz').is_file() and report.get('algorithm')=='S08-PrecisePoisson adapted'
                                   and Path(report['calibration']).resolve()==Path(args[1]).resolve()
                                   and report.get('sampling_step')==int(args[args.index('--step')+1]))
                        except (OSError,ValueError,KeyError):pass
                        if not valid:
                            self.preview_events.put(('live_status',(generation,'正在先用 S08 重建上一轮…')))
                            previous=run_scan(base,ancestry|{scan_path})
                            if previous.returncode:return previous
                    call=[sys.executable,'-u',str(SCRIPTS/'live_reconstruction.py'),str(scan_path),*args[1:]]
                    return subprocess.run(call,cwd=ROOT,capture_output=True,text=True,encoding='utf-8',
                        errors='replace',env={**os.environ,'PYTHONUTF8':'1','OMP_NUM_THREADS':'4'},
                        creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
                process=run_scan(args[0],set())
                if process.returncode:
                    detail = (process.stderr or process.stdout).strip().splitlines()
                    self.preview_events.put(('live_status',(generation,'三维预览失败：'+(detail[-1] if detail else '未知错误'))))
                else:
                    out = Path(args[0])/'live_preview'
                    import numpy as np
                    with np.load(out/'interactive_geometry.npz') as data:
                        geometry={key:data[key].copy() for key in data.files}
                    self.preview_events.put(('live_ready',(generation,geometry,out)))
                    self.preview_events.put(('live_status',(generation,process.stdout.strip().splitlines()[-1])))
            except (OSError, IndexError, ValueError, KeyError) as exc:
                self.preview_events.put(('live_status',(generation,'三维预览失败：'+str(exc))))

    def _board_settings(self):
        kind = 'charuco' if self.calibration_board.get() == 'ChArUco' else 'chessboard'
        return (int(self.calibration_columns.get()), int(self.calibration_rows.get()),
                float(self.calibration_square.get()), float(self.calibration_marker.get()) if kind == 'charuco' else 0,
                kind)

    def cal_capture(self, automatic=False):
        kind = 'auto_calibration' if automatic else 'calibration'
        if self.capture_kind == kind:
            self.capture_stop_event.set()
            self.status.set('正在停止标定采集…')
            return

        def go():
            from calibration_guidance import CalibrationGuidance
            from wired_gimbal import calibration_poses
            board = self._board_settings()
            CalibrationGuidance(*board)
            config = self._capture_camera_config()
            config['board'] = board
            if automatic:
                config['gimbal'] = self._wired_settings()
                config['poses'] = calibration_poses(float(self.cal_yaw_span.get()), float(self.cal_tilt_min.get()),
                    float(self.cal_tilt_max.get()), int(self.cal_yaw_count.get()), int(self.cal_tilt_count.get()))
            self._toggle_capture(kind, config)
        self.checked(go)

    def _board_detection_worker(self):
        detector = None; old_config = None
        while True:
            generation, config, name, frame, submitted = self.board_queue.get()
            try:
                from calibration_guidance import CalibrationGuidance
                if config != old_config:
                    detector = CalibrationGuidance(*config); old_config = config
                result = detector.detect(frame)
                self.preview_events.put(('board_detection',(generation,name,submitted,result)))
            except Exception as exc:
                self.preview_events.put(('board_error',(generation,str(exc))))
    def continue_after_move(self):
        def go():
            if self.capture_thread is not None: raise ValueError('请先停止当前采集')
            base=self.require(self.scan_folder,'dir')
            if not (base/'live_preview'/'interactive_geometry.npz').is_file():
                raise ValueError('请先更新上一轮三维预览，得到可用于拼接的点云')
            info=json.loads((base/'live_preview'/'info.json').read_text(encoding='utf8'))
            if Path(info['calibration']).resolve()!=self.require(self.calibration):
                raise ValueError('上一轮预览使用的标定与当前标定不同，请先更新上一轮预览')
            self.live_3d.set(True)
            self.auto_capture(base)
        self.checked(go)

    def auto_capture(self, continuation_base=None):
        if self.capture_kind == 'automatic':
            self.capture_stop_event.set()
            self.status.set('正在停止物体采集…')
            return

        def go():
            from wired_gimbal import tilt_pulse
            views = int(self.view_count.get())
            if not 1 <= views <= 128:
                raise ValueError('采集组数应为 1～128。')
            pitch = float(self.object_tilt.get()) if self.object_fixed_tilt.get() else None
            if pitch is not None:
                tilt_pulse(pitch)
            config = self._capture_camera_config()
            config.update(gimbal=self._wired_settings(), views=views, loop=self.loop.get(), pitch=pitch)
            self.continuation_base = continuation_base
            self._toggle_capture('automatic', config)
        self.checked(go)

    def require(self,var,kind='file'):
        raw=var.get().strip()
        if not raw:raise ValueError('请选择所需的文件或文件夹')
        p=Path(raw)
        if not (p.is_dir() if kind=='dir' else p.is_file()):raise ValueError('路径不存在：'+str(p))
        return p.resolve()
    def reconstruct(self):
        def go():
            p=self.require(self.view_folder,'dir');cal=self.require(self.calibration)
            if len(list(p.glob('graycode_*.png')))!=44:raise ValueError('采集文件夹应包含 44 张 graycode 图片')
            step=int(self.step.get());bits=int(self.bits.get())
            if step<1:raise ValueError('采样间隔必须大于零')
            name='dashboard_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+f'_ignore{bits}.ply'
            self.run('单视角重建','reconstruct_object.py',[p,cal,'--step',step,'--ignore-finest-bits',bits,'--output',name],lambda:self.ply.set(str(p/name)))
        self.checked(go)
    def marker_batch(self):
        def go():
            scan=self.require(self.scan_folder,'dir')
            raw=self.marker_calibration.get().strip()
            if not raw or not Path(raw).exists():raise ValueError('请选择标定文件或标定结果文件夹')
            cal=Path(raw).resolve();size=float(self.marker_size.get());board=float(self.board_size.get());cols=int(self.board_columns.get());rows=int(self.board_rows.get());step=int(self.step.get());bits=int(self.bits.get())
            if not math.isfinite(size) or not math.isfinite(board) or min(size,board)<=0 or min(cols,rows)<3 or step<1:raise ValueError('标记、棋盘格尺寸和采样间隔不合理')
            self.run('二维码自动拼接','automatic_marker_merge.py',[cal,scan,'--marker-size',size,'--square-size',board,'--columns',cols,'--rows',rows,'--step',step,'--bits',bits])
        self.checked(go)

    def _calibration_board_changed(self, _event):
        charuco = self.calibration_board.get() == 'ChArUco'
        self.calibration_columns.set('10' if charuco else '9')
        self.calibration_rows.set('10' if charuco else '7')

    def calibrate(self):
        def go():
            folder = self.require(self.calibration_capture_folder, 'dir')
            manifest_path = folder / 'session.json'
            target = json.loads(manifest_path.read_text(encoding='utf-8')).get('target') if manifest_path.is_file() else None
            if target:
                board = target['board']
                columns, rows = target['columns'], target['rows']
                square, marker = target['square_size_mm'], target.get('marker_size_mm', 0)
                self.append('求解将使用采集记录里的标定板规格。')
            else:
                columns, rows, square, marker, board = self._board_settings()
            name = f"calibration_{board}_{datetime.now():%Y%m%d_%H%M%S_%f}.xml"
            output = folder / name
            args = [folder, '--output', output, '--board', board, '--square-size', square,
                    '--columns', columns, '--rows', rows]
            if board == 'charuco':
                args.extend(['--marker-size', marker, '--dictionary', 'DICT_5X5_250'])
            def done():
                metadata = json.loads(output.with_suffix('.json').read_text(encoding='utf-8'))
                if metadata.get('camera') == 'usb':
                    self.append(f'FHD C3 单机标定已保存到 {output}。海康重建参数保留原设置。')
                else:
                    self.calibration.set(str(output))
                    self.marker_calibration.set(str(output))
            self.run('相机与投影仪标定', 'automatic_calibration.py', args, done)
        self.checked(go)

    def charuco_batch(self):
        def go():
            scan = self.require(self.scan_folder, 'dir')
            cal = self.require(self.calibration)
            output = scan / f"paper_turntable_{datetime.now():%Y%m%d_%H%M%S_%f}"
            args = [scan, cal, '--output', output, '--step', self.step.get(), '--ignore-finest-bits',
                    self.bits.get(), '--radius', self.radius.get(), '--clearance', self.clearance.get(), '--icp',
                    '--columns', self.board_columns.get(), '--rows', self.board_rows.get(),
                    '--square-size', self.board_size.get(), '--marker-size', self.board_marker.get(), '--dictionary', 'DICT_5X5_250']
            self.run('ChArUco 板转台拼接', 'paper_turntable.py', args,
                     lambda: self.ply.set(str(output / cal.stem / 'merged_coarse.ply')))
        self.checked(go)

    def batch(self):
        def go():
            scan=self.require(self.scan_folder,'dir');cal=self.require(self.calibration);axis=self.require(self.axis)
            if not (scan/'session.json').is_file():raise ValueError('扫描文件夹中没有 session.json')
            bits=int(self.bits.get());step=int(self.step.get());radius=float(self.radius.get());clearance=float(self.clearance.get())
            if step<1 or not math.isfinite(radius) or not math.isfinite(clearance) or radius<=0 or clearance<0:raise ValueError('采样间隔、半径和离盘面距离不合适')
            args=[scan,cal,axis,'--bits',bits,'--step',step,'--radius',radius,'--clearance',clearance]
            if self.no_crop.get():args.append('--no-crop')
            if self.angles.get().strip():args.extend(['--angles',self.require(self.angles)])
            self.run('批量重建与拼接','dashboard_batch.py',args)
        self.checked(go)
    def view(self):
        def go():
            args=[self.require(self.ply)]
            if self.keep_colors.get():args.append('--preserve-colors')
            self.run('三维模型查看','view_point_cloud.py',args)
        self.checked(go)
    def draw_scene(self):
        def go():
            path=self.require(self.ply);cal=self.require(self.calibration);out=path.with_name(path.stem+'_camera_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.png')
            self.run('相机位置绘图','plot_camera_scene.py',[path,'--calibration',cal,'--output',out,'--label',self.fig_label.get(),'--parameters',self.fig_params.get()])
        self.checked(go)
    def compare(self):
        def go():
            scan=self.require(self.scan_folder,'dir');cal=self.require(self.calibration);roi=[int(x) for x in self.roi.get().split()];depth=[float(x) for x in self.depth.get().split()]
            if len(roi)!=4 or len(depth)!=2:raise ValueError('ROI 需要 4 个整数，深度需要 2 个数字')
            if not messagebox.askyesno('覆盖已有结果','该专用试验会覆盖同一目录中已有的回环比较文件。继续吗？'):return
            self.run('回环比较','compare_loop_repeat.py',[scan,cal,'--roi',*roi,'--depth',*depth])
        self.checked(go)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--restart-after':
        # Windows 上等待旧进程真正退出（包括后台采集线程的相机句柄释放）。
        if os.name == 'nt':
            kernel = ctypes.windll.kernel32
            kernel.OpenProcess.restype = ctypes.c_void_p
            kernel.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
            kernel.CloseHandle.argtypes = [ctypes.c_void_p]
            handle = kernel.OpenProcess(0x00100000, False, int(sys.argv[2]))
            if handle:
                kernel.WaitForSingleObject(handle, 0xFFFFFFFF)
                kernel.CloseHandle(handle)
        subprocess.Popen([sys.executable, str(Path(__file__).resolve())], cwd=ROOT,
                         creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0), close_fds=True)
    else:
        App().mainloop()
