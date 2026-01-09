#!/usr/bin/env python3

import tkinter as tk
from tkinter import ttk
import threading
import time
from typing import Dict, Optional, Union, List
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters, SetParameters
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue

STATUS_COLOR_NORMAL = 'black'
STATUS_COLOR_INFO = 'blue'
STATUS_COLOR_SUCCESS = 'green'
STATUS_COLOR_ERROR = 'red'

# Mapping of string type to ROS 2 ParameterType
PARAM_TYPE_MAP = {
    'float': ParameterType.PARAMETER_DOUBLE,
    'bool': ParameterType.PARAMETER_BOOL,
    'uint8': ParameterType.PARAMETER_INTEGER,
    'uint16': ParameterType.PARAMETER_INTEGER,
    'int16': ParameterType.PARAMETER_INTEGER,
}

class ParamManagerNode(Node):
    def __init__(self):
        if not rclpy.ok():
            rclpy.init()
        super().__init__('rosrider_param_manager_node')
        self.get_logger().info('ROSRider Parameter Manager initialized')


class ROSRiderParamGUI:

    # Parameter definitions organized by tab Verified against YAML
    PARAMS = {
        'Motor': {
            'Motor Constants': {
                'MAX_RPM': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
            },
            'PWM Generator': {
                'PWM_SCALE': {
                    'type': 'uint16',
                    'widget': 'select',
                    'options': {
                        128: '128',
                        256: '256',
                        512: '512',
                        1024: '1024'
                    }
                },
                'PWM_DIV': {
                    'type': 'uint8',
                    'widget': 'select',
                    'options': {
                        1: '1',
                        2: '2',
                        4: '4',
                        8: '8',
                        16: '16',
                        32: '32',
                        64: '64'
                    },
                },
                'PWM_FRQ': {
                    'type': 'uint16',
                    'widget': 'select',
                    'options': {
                        50: '50',
                        100: '100',
                        200: '200',
                        400: '400',
                        800: '800',
                        1000: '1000',
                        2000: '2000',
                        4000: '4000',
                        8000: '8000',
                        12000: '12000',
                        16000: '16000',
                        18000: '18000',
                        20000: '20000'
                    },
                },
            },
        },
        'PID': {
            'PID Constants': {
                'LEFT_KP': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'RIGHT_KP': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'LEFT_KI': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'RIGHT_KI': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'LEFT_KD': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'RIGHT_KD': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
            },
            'Integral Limit and Anti Windup Constant': {
                'UPPER_LIMIT': {'type': 'uint16', 'widget': 'entry', 'min': 0, 'max_func': 'pwm_scale_limited_minus_1' },
                'K_FB_WINDUP': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 1.0 },
            },
            'Feed Forward': {
                'OUTER_FEEDFORWARD': {'type': 'bool', 'widget': 'select', 'options': {0: 'Disabled', 1: 'Enabled'} },
                'K_FF_VEL': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 1.0 },
                'K_FF_ACCEL': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 1.0 },
            },
        },
        'Friction': {
            'Friction Model': {
                'OUTER_SCV': {'type': 'bool', 'widget': 'select', 'options': {0: 'Disabled', 1: 'Enabled'} },
            },
            'SCV Thresholds': {
                 'SCV_OMEGA_THRESHOLD': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 6.28 },
                 'SCV_LATCH_THRESHOLD': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 6.28 },
            },
            'Friction Constants': {
                'STATIC_KICK': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 12.0 },
                'COULOMB_RUN': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 12.0 },
                'STRIBECK_WIDTH': {'type': 'float', 'widget': 'entry', 'min': 1.0, 'max': 256.0 },
                'VISCOUS_FRICTION': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 0.16 },
                'VISCOUS_FRICTION_LIMIT': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 12.0 },
            },
            'Classic Deadzones': {
                'LEFT_FORWARD_DEADZONE': {'type': 'int16', 'widget': 'entry', 'min_func': 'neg_pwm_scale_div_2', 'max_func': 'pwm_scale_div_2' },
                'LEFT_REVERSE_DEADZONE': {'type': 'int16', 'widget': 'entry', 'min_func': 'neg_pwm_scale_div_2', 'max_func': 'pwm_scale_div_2' },
                'RIGHT_FORWARD_DEADZONE': {'type': 'int16', 'widget': 'entry', 'min_func': 'neg_pwm_scale_div_2', 'max_func': 'pwm_scale_div_2' },
                'RIGHT_REVERSE_DEADZONE': {'type': 'int16', 'widget': 'entry', 'min_func': 'neg_pwm_scale_div_2', 'max_func': 'pwm_scale_div_2' },
            },
        },
        'Cascaded': {
            'Enable Cascaded PID': {
                'CASCADED': {'type': 'bool', 'widget': 'select', 'options': {0: 'Disabled', 1: 'Enabled'} },
             },
            'Armature Resistance': {
                'R_ARM': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 100.0 },
            },
            'Torque Constants': {
                'LEFT_KT': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 0.16 },
                'LEFT_KT_W': {'type': 'float', 'widget': 'entry', 'min': -0.016, 'max': 0.16 },
                'RIGHT_KT': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 0.16 },
                'RIGHT_KT_W': {'type': 'float', 'widget': 'entry', 'min': -0.016, 'max': 0.16 },
            },
            'Reference Constants': {
                'CURRENT_MULTIPLIER_LEFT': {'type': 'float', 'widget': 'entry', 'min': 1.0, 'max': 32.0 },
                'CURRENT_MULTIPLIER_RIGHT': {'type': 'float', 'widget': 'entry', 'min': 1.0, 'max': 32.0 },
                'CURRENT_OMEGA_K_LEFT': {'type': 'float', 'widget': 'entry', 'min': -32.0, 'max': 32.0 },
                'CURRENT_OMEGA_K_RIGHT': {'type': 'float', 'widget': 'entry', 'min': -32.0, 'max': 32.0 },
            },
            'Inner Loop Constants': {
                'CURRENT_KP': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'CURRENT_KI': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'INNER_LIMIT': {'type': 'uint16', 'widget': 'entry', 'min': 0, 'max_func': 'pwm_scale_limited_minus_1' },
            },
            'Back EMF Limit': {
                'EB_FF_LIMIT': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 12.0 },
            },
        },
        'Filters': {
            'Speed Filter': {
                'OMEGA_FILTER_TYPE': {'type': 'uint8', 'widget': 'select', 'options': { 0: 'None', 1: 'EWMA4', 2: 'EWMA8', 3: 'EWMA16', 4: 'FILTER_TYPE_20HZ_BIQUAD_2HZ', 5: 'FILTER_TYPE_20HZ_BIQUAD_4HZ'} },
            },
            'Current Measurement Filter': {
                'CURRENT_FILTER_TYPE': {'type': 'uint8', 'widget': 'select', 'options': { 0: 'None', 1: 'EWMA4', 2: 'EWMA8', 3: 'EWMA16'} },
            },
            'Outer Loop Output Filter': {
                'OUTPUT_FILTER_TYPE': {'type': 'uint8', 'widget': 'select', 'options': { 0: 'None', 1: 'Tanh', 2: 'Sigmoid'} },
            },
            'Use Averaged Voltage for Inner Loop Calculations': {
                'VOLTAGE_FILTER': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
            },
            'Use Filtered Omega for BEMF calculations': {
                'BEMF_FILTERED_OMEGA': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
            },
            'Use Filtered Omega for PID input': {
                'PID_FILTERED_OMEGA': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
            },
            'Use Filtered Omega for SCV': {
                'SCV_FILTERED_OMEGA': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
            },
            'Use Filtered Omega for Current Multiplier Correction': {
                'CURRENT_OMEGA_FILTER': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
            },
        },
        'ADC': {
            'Current Sense': {
                'ADC_SYNC': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
                'ADC_MULTIPHASE': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
                'ADC_BIPHASE': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
            },
            'Current Bias' : {
                'AUTO_BIAS': {'type': 'bool', 'widget': 'select', 'options': { 0: 'Disabled', 1: 'Enabled'} },
                'CS_LEFT_OFFSET': {'type': 'int16', 'widget': 'entry', 'min': -2048, 'max': 2048 },
                'CS_RIGHT_OFFSET': {'type': 'int16', 'widget': 'entry', 'min': -2048, 'max': 2048 },
            },
            'MotorScope': {
                'CS_WAVEFORM_DIV': {'type': 'uint8', 'widget': 'entry', 'min': 1, 'max': 16 },
                'ADC_SPEED': {'type': 'uint16', 'widget': 'entry', 'min': 1, 'max': 32000 },
            }
        },
        'Trim': {
            'Motor Trim Constants': {
                'TRIM_GAIN': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
                'TRIM_CONSTANT': {'type': 'float', 'widget': 'entry', 'min': -2.0, 'max': 2.0 },
                'TRIM_MOTOR_K': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
            },
        },
        'Electrical': {
            'Power Bus Fuses': {
                'BAT_VOLTS_LOW': {'type': 'float', 'widget': 'entry', 'min': 6.0, 'max': 15.0 },
                'BAT_VOLTS_HIGH': {'type': 'float', 'widget': 'entry', 'min': 6.0, 'max': 15.0 },
            },
            'Software Fuses': {
                 'MAIN_AMP_LIMIT': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 7.2 },
                 'LEFT_AMP_LIMIT': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 2.5 },
                 'RIGHT_AMP_LIMIT': {'type': 'float', 'widget': 'entry', 'min': 0.0, 'max': 2.5 },
            },
            'Sensor Calibration Value': {
                'INA219_CAL': {'type': 'uint16', 'widget': 'entry', 'min': 0, 'max': 32768 },
            },
        },
        'System': {
            'System Mode': {
                'CONFIG_FLAGS': {
                     'type': 'uint8',
                     'widget': 'entry',
                     'min': 0,
                     'max': 255
                 },
                'DRIVE_MODE': {
                    'type': 'uint8',
                    'widget': 'select',
                    'options': {
                        0: 'BRAKE',
                        1: 'PWM',
                        2: 'VEL',
                        3: 'PID'
                    }
                },
            },
            'I2C Sync': {
                'AUTO_SYNC': {'type': 'bool', 'widget': 'select', 'options': {0: 'Disabled', 1: 'Enabled'} },
                'SYNC_INTERVAL': {'type': 'uint8', 'widget': 'entry', 'min': 2, 'max': 255},
                'SYNC_KP': {'type': 'uint16', 'widget': 'entry', 'min': 0, 'max': 65535 },
                'SYNC_KI': {'type': 'uint16', 'widget': 'entry', 'min': 0, 'max': 65535},
                'SYNC_LIMIT': {'type': 'uint16', 'widget': 'entry', 'min': 0, 'max': 65535},
                'DT_I2C': {'type': 'uint16', 'widget': 'entry', 'min': 1, 'max': 1024},
                'DT_THRESHOLD': {'type': 'uint16', 'widget': 'entry', 'min': 1, 'max': 1024},
            },
            'Math': {
                'TANH_DIV': {'type': 'float', 'widget': 'entry', 'min': 0.001, 'max': 2.0 },
                'SIGM_DIV': {'type': 'float', 'widget': 'entry', 'min': 0.001, 'max': 10.0 },
            },
            'Power Save': {
                'MAX_IDLE_SECONDS': {'type': 'uint16', 'widget': 'entry', 'min': 0, 'max': 86400 },
            },
        },
        'Experimental': {
            'Cross Coupled Control': {
                'CROSS_COUPLED_CONTROL': {'type': 'bool', 'widget': 'select', 'options': {0: 'Disabled', 1: 'Enabled'} },
            },
            'Cross Proportional Error': {
                'CROSS_KP': {'type': 'float', 'widget': 'entry', 'min': 0.0 },
            },
            'Cross Coefficients': {
                'CROSS_K_LEFT': {'type': 'float', 'widget': 'entry', 'min': -128.0, 'max': 128.0 },
                'CROSS_K_RIGHT': {'type': 'float', 'widget': 'entry', 'min': -128.0, 'max': 128.0 },
            },
            'Automatic Braking': {
                'AUTO_BRAKE': {'type': 'bool', 'widget': 'select', 'options': {0: 'Disabled', 1: 'Enabled'} },
            },
        },
    }

    DEADZONE_PARAMS = [
        'LEFT_FORWARD_DEADZONE', 'LEFT_REVERSE_DEADZONE',
        'RIGHT_FORWARD_DEADZONE', 'RIGHT_REVERSE_DEADZONE'
    ]

    SERVICE_TIMEOUT = 3.0

    def __init__(self, root: tk.Tk):

        self.root = root
        self.root.title("ROSRider Parameter Manager")
        self.root.geometry("580x1200")

        if not rclpy.ok():
             rclpy.init()

        self.node = ParamManagerNode()

        # current state storage
        self.current_values: Dict[str, Union[int, float]] = {}
        self.input_fields: Dict[str, Union[tk.Entry, ttk.Combobox]] = {}
        self.update_buttons: Dict[str, ttk.Button] = {}

        # service clients
        self.get_param_client = None
        self.set_param_client = None

        # build GUI
        self._build_gui()

        # start ROS 2 thread
        self.spin_thread = threading.Thread(target=self._spin_node, daemon=True)
        self.spin_thread.start()

        # initialize connection
        self.root.after(100, self._initialize_connection)

    def _build_gui(self):

        # Construct the GUI layout.

        self.root.grid_rowconfigure(0, weight=0)
        self.root.grid_rowconfigure(1, weight=1)
        self.root.grid_rowconfigure(2, weight=0)
        self.root.grid_columnconfigure(0, weight=1)

        top_frame = ttk.Frame(self.root, padding="10")
        top_frame.grid(row=0, column=0, sticky=(tk.W, tk.E))

        title = ttk.Label(top_frame, text="ROSRider Parameter Manager", font=('TkDefaultFont', 14, 'bold'))
        title.pack(side=tk.LEFT, padx=5)

        self.refresh_btn = ttk.Button(top_frame, text="Refresh All", command=self._on_refresh_all, width=16)
        self.refresh_btn.pack(side=tk.RIGHT, padx=5)

        self.notebook = ttk.Notebook(self.root)
        self.notebook.grid(row=1, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=10, pady=5)

        self._create_tab('Motor')
        self._create_tab('PID')
        self._create_tab('Friction')
        self._create_tab('Filters')
        self._create_tab('Cascaded')
        self._create_tab('ADC')
        self._create_tab('Trim')
        self._create_tab('Electrical')
        self._create_tab('System')
        self._create_tab('Experimental')

        self.status_bar = tk.Label(self.root, text="Initializing...", bd=1, relief=tk.SUNKEN, anchor=tk.W, bg='#e0e0e0', fg='black', padx=5, pady=3)
        self.status_bar.grid(row=2, column=0, sticky=(tk.W, tk.E, tk.S))

    def _create_tab(self, tab_name: str):

        tab_frame = ttk.Frame(self.notebook)
        self.notebook.add(tab_frame, text=tab_name)

        # create the canvas
        canvas = tk.Canvas(tab_frame)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # create the Frame to hold the actual content (parameters)
        content_frame = ttk.Frame(canvas, padding="16")

        # create the window item inside the canvas to hold the content_frame
        canvas_window_id = canvas.create_window(
            (0, 0),
            window=content_frame,
            anchor="nw"  # Anchor to North-West (top-left)
        )

        # bind configure event to set the canvas's scroll region (required for vertical sizing)
        content_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        # FIX: bind canvas resize to stretch the inner content frame horizontally.
        # this is the crucial step to make the inner grid layout visible.
        def on_canvas_resize(event):
            # set the width of the canvas item (content_frame) to the width of the canvas
            canvas.itemconfig(canvas_window_id, width=event.width)

        canvas.bind('<Configure>', on_canvas_resize)

        # parameter population logic
        tab_params = self.PARAMS.get(tab_name, {})
        row = 0
        first_item = next(iter(tab_params.values())) if tab_params else None

        # check if the structure has groups (e.g., 'Motor Control')
        if first_item and isinstance(first_item, dict) and any(isinstance(v, dict) for v in first_item.values()):
            for group_name, group_params in tab_params.items():
                group_frame = ttk.LabelFrame(content_frame, text=group_name, padding="10")
                group_frame.grid(row=row, column=0, sticky=(tk.W, tk.E), pady=(0, 16))
                row += 1

                for idx, (param_name, param_info) in enumerate(group_params.items()):
                    self._create_param_row(group_frame, idx, param_name, param_info)
        else:
            # structure has no groups (e.g., 'PID', 'Electrical')
            for idx, (param_name, param_info) in enumerate(tab_params.items()):
                self._create_param_row(content_frame, idx, param_name, param_info)

    def _create_param_row(self, parent: ttk.Frame, row: int, param_name: str, param_info: dict):

        row_frame = ttk.Frame(parent)
        row_frame.grid(row=row, column=0, sticky=(tk.W, tk.E), pady=5)
        row_frame.grid_columnconfigure(1, weight=1)

        label = ttk.Label(row_frame, text=f"{param_name}", width=30)
        label.grid(row=0, column=0, padx=5, sticky=tk.W)

        # type_label = ttk.Label(row_frame, text=f"({param_info['type']})",  font=('TkDefaultFont', 8), foreground='gray')
        # type_label.grid(row=0, column=1, padx=6, sticky=tk.W)

        if param_info.get('widget') == 'select':

            options = param_info['options']
            values = [options[k] for k in sorted(options.keys())]

            combo = ttk.Combobox(row_frame, width=14, state='readonly', values=values)
            combo.grid(row=0, column=2, padx=5, sticky=tk.W)
            combo.bind('<<ComboboxSelected>>', lambda e, pn=param_name: None)
            self.input_fields[param_name] = combo

        else:
            entry = ttk.Entry(row_frame, width=16)
            entry.grid(row=0, column=2, padx=5, sticky=tk.W)
            entry.bind('<Return>', lambda e, pn=param_name: self._on_update_single(pn))
            self.input_fields[param_name] = entry

        update_btn = ttk.Button(row_frame, text="Update", width=10, command=lambda pn=param_name: self._on_update_single(pn))
        update_btn.grid(row=0, column=3, padx=5, sticky=tk.W)
        self.update_buttons[param_name] = update_btn

    def _spin_node(self):
        try:
            if rclpy.ok():
                rclpy.spin(self.node)
        except Exception:
            pass
        finally:
            self.node.get_logger().info('Spin thread finished.')

    def _initialize_connection(self):

        def init_thread():
            try:
                if not rclpy.ok():
                    self._update_status("ERROR: ROS context is not running.", STATUS_COLOR_ERROR)
                    return

                self.get_param_client = self.node.create_client(
                    GetParameters, '/rosrider_node/get_parameters')
                self.set_param_client = self.node.create_client(
                    SetParameters, '/rosrider_node/set_parameters')
                
                self.node.get_logger().info("Waiting for /rosrider_node services...")
                # Increase timeout to ensure connection
                get_ready = self.get_param_client.wait_for_service(timeout_sec=10.0)
                set_ready = self.set_param_client.wait_for_service(timeout_sec=10.0)
                
                if not get_ready or not set_ready:
                    self._update_status("ERROR: Services unavailable. Is /rosrider_node running?", STATUS_COLOR_ERROR)
                    self.node.get_logger().error("Services not available!")
                    return
                
                self.node.get_logger().info("Services are ready!")
                
                self._retrieve_all_parameters()
                
            except Exception as e:
                import traceback
                traceback.print_exc()
                self._update_status(f"ERROR: Initialization failed - {str(e)}", STATUS_COLOR_ERROR)
        
        threading.Thread(target=init_thread, daemon=True).start()
    
    def _on_refresh_all(self):
        """Handle Refresh All button click."""
        self._update_status("Refreshing all parameters...", STATUS_COLOR_INFO)
        
        def refresh_thread():
            self._retrieve_all_parameters()
        
        threading.Thread(target=refresh_thread, daemon=True).start()
    
    def _get_all_param_names(self) -> list:
        """Get a flat list of all parameter names across all tabs."""
        all_params = []
        for tab_params in self.PARAMS.values():
            first_item = next(iter(tab_params.values())) if tab_params else None
            if first_item and isinstance(first_item, dict) and any(isinstance(v, dict) for v in first_item.values()):
                for group_params in tab_params.values():
                    all_params.extend(group_params.keys())
            else:
                all_params.extend(tab_params.keys())
        return all_params

    def _calculate_pwm_scale_limited(self, context: Optional[Dict[str, Union[int, float]]] = None) -> Optional[int]:

        values = context if context is not None else self.current_values

        pwm_scale = values.get('PWM_SCALE')
        if not isinstance(pwm_scale, int) or pwm_scale <= 0:
            return None

        deadzone_magnitudes = []
        for p in self.DEADZONE_PARAMS:
            val = values.get(p)
            if isinstance(val, int):
                deadzone_magnitudes.append(abs(val))
            else:
                # If any required deadzone is missing, we can't calculate the limit accurately.
                return None 

        if not deadzone_magnitudes:
            return pwm_scale

        max_deadzone = max(deadzone_magnitudes)
        
        # Ensure the result is non-negative
        return max(0, pwm_scale - max_deadzone)

    def _get_dynamic_limit(self, param_name: str, func_name: str) -> Optional[Union[int, float]]:
        
        pwm_scale = self.current_values.get('PWM_SCALE')
        upper_limit = self.current_values.get('UPPER_LIMIT')
        pwm_scale_limited = self._calculate_pwm_scale_limited()
        
        safe_default = 255
        
        if 'pwm_scale_limited' in func_name and pwm_scale_limited is None:
             return safe_default if 'pwm_scale_limited_minus_1' in func_name else None

        if 'pwm_scale' in func_name and not isinstance(pwm_scale, int):
            return safe_default if 'pwm_scale_minus_1' in func_name else None

        if func_name == 'pwm_scale_limited_minus_1':
            return pwm_scale_limited - 1
        elif func_name == 'pwm_scale_div_2':
            return pwm_scale // 2
        elif func_name == 'neg_pwm_scale_div_2':
            return -(pwm_scale // 2)
        else:
            self.node.get_logger().error(f"Unknown dynamic limit function: {func_name} for {param_name}")
            return None

    def _get_param_limits(self, param_name: str, param_info: dict) -> tuple:

        # Get the min/max limits for a parameter, calculating dynamic limits if needed.
        min_val = param_info.get('min')
        max_val = param_info.get('max')
        
        if 'min_func' in param_info:
            min_val = self._get_dynamic_limit(param_name, param_info['min_func'])
        
        if 'max_func' in param_info:
            max_val = self._get_dynamic_limit(param_name, param_info['max_func'])
        
        return min_val, max_val
    
    def _get_param_info(self, param_name: str) -> Optional[dict]:

        # Get parameter info for a given parameter name.
        for tab_params in self.PARAMS.values():
            first_item = next(iter(tab_params.values())) if tab_params else None
            if first_item and isinstance(first_item, dict) and any(isinstance(v, dict) for v in first_item.values()):
                for group_params in tab_params.values():
                    if param_name in group_params:
                        return group_params[param_name]
            else:
                if param_name in tab_params:
                    return tab_params[param_name]
        return None

    def _fetch_single_param_safe(self, param_name: str) -> bool:

            try:
                request = GetParameters.Request()
                request.names = [param_name]

                future = self.get_param_client.call_async(request)

                # Wait for specific single parameter timeout (shorter than batch)
                start_time = time.time()
                while not future.done():
                    time.sleep(0.01)
                    if time.time() - start_time > 1.0: # 1 second timeout for single param
                        return False

                if future.done():
                    response = future.result()
                    # Process the single response
                    return self._process_get_response(response, [param_name])

                return False
            except Exception:
                return False

    def _retrieve_all_parameters(self):

        try:
            all_names = self._get_all_param_names()

            # Micro-ROS/DDS buffer limit handling
            CHUNK_SIZE = 10

            total_params = len(all_names)
            processed_count = 0
            failed_params = []  # Track specific failures

            self._update_status(f"Fetching {total_params} parameters...", STATUS_COLOR_INFO)
            self.node.get_logger().info(f"Starting retrieval of {total_params} parameters")

            for i in range(0, total_params, CHUNK_SIZE):
                chunk_names = all_names[i:i + CHUNK_SIZE]

                request = GetParameters.Request()
                request.names = chunk_names

                self.node.get_logger().info(f"Requesting batch {i // CHUNK_SIZE + 1} (Size: {len(chunk_names)})")

                future = self.get_param_client.call_async(request)

                start_time = time.time()
                batch_success = False

                # Wait for batch
                while not future.done():
                    time.sleep(0.05)
                    if time.time() - start_time > self.SERVICE_TIMEOUT:
                        break

                if future.done():
                    try:
                        response = future.result()
                        # Verify we got a response for every requested parameter
                        if response is not None and hasattr(response, 'values'):

                            # CRITICAL FIX: If counts don't match, the batch is NOT a success.
                            if len(response.values) != len(chunk_names):
                                self.node.get_logger().warn(
                                    f"Batch {i // CHUNK_SIZE + 1} incomplete: Requested {len(chunk_names)}, got {len(response.values)}")
                                batch_success = False  # Force fallback
                            else:
                                # Process the ones we got
                                self._process_get_response(response, chunk_names)

                                # Check for NOT_SET inside the valid response list
                                for j, pval in enumerate(response.values):
                                    if pval.type == ParameterType.PARAMETER_NOT_SET:
                                        # If a specific param is explicitly NOT_SET, we count it as a failure
                                        # but don't necessarily need to retry it (the node said "I don't have this")
                                        failed_params.append(chunk_names[j])
                                        self.node.get_logger().error(f" [NOT SET] '{chunk_names[j]}'")
                                    else:
                                        processed_count += 1

                                batch_success = True

                    except Exception as e:
                        self.node.get_logger().error(f"Batch exception: {e}")
                        batch_success = False

                # Fallback Logic
                if not batch_success:
                    self.node.get_logger().warn(
                        f"Batch {i // CHUNK_SIZE + 1} failed or incomplete. Retrying individually...")

                    # FALLBACK: Try one by one to find the specific error or fetch missing ones
                    for name in chunk_names:
                        # self.node.get_logger().info(f"  -> Retrying single: {name}")
                        single_success = self._fetch_single_param_safe(name)

                        if single_success:
                            processed_count += 1
                        else:
                            failed_params.append(name)
                            self.node.get_logger().error(f"  -> [FAILURE] Could not retrieve '{name}'")

                    # Small delay to let the embedded node recover
                    time.sleep(0.1)

            # Final Report
            if failed_params:
                self.node.get_logger().error("\n" + "=" * 40)
                self.node.get_logger().error(f"MISSING PARAMETERS REPORT ({len(failed_params)} failures):")
                for name in failed_params:
                    # Log explicitly so user sees it in console
                    self.node.get_logger().error(f" - {name}")
                self.node.get_logger().error("=" * 40 + "\n")

                self._update_status(f"Done. {len(failed_params)} failed. See Console.", STATUS_COLOR_ERROR)
            elif processed_count > 0:
                self._update_status(f"Successfully retrieved {processed_count} parameters", STATUS_COLOR_SUCCESS)
            else:
                self._update_status("ERROR: No parameters retrieved.", STATUS_COLOR_ERROR)

        except Exception as e:
            import traceback
            traceback.print_exc()
            self._update_status(f"ERROR: Retrieval crashed - {str(e)}", STATUS_COLOR_ERROR)
            
    def _process_get_response(self, response, param_names_chunk):
        # CHANGED: Process response for a specific chunk of names
        try:
            updates: Dict[str, Union[int, float]] = {}

            # Safety check: response values count should match requested names count
            if len(response.values) > len(param_names_chunk):
                 self.node.get_logger().warn(f"Received more values than requested in chunk")
            
            for i, param_value in enumerate(response.values):
                if i >= len(param_names_chunk):
                    break

                param_name = param_names_chunk[i]
                value = None

                if param_value.type == ParameterType.PARAMETER_DOUBLE:
                    value = param_value.double_value
                elif param_value.type == ParameterType.PARAMETER_INTEGER:
                    value = param_value.integer_value
                elif param_value.type == ParameterType.PARAMETER_BOOL:
                    value = 1 if param_value.bool_value else 0
                elif param_value.type == ParameterType.PARAMETER_NOT_SET:
                    self.node.get_logger().warn(f"Parameter '{param_name}' is NOT SET on the node.")
                    continue
                
                if value is not None:
                    updates[param_name] = value
            
            if updates:
                self.current_values.update(updates)
                self.root.after(10, lambda: self._apply_gui_updates(updates, "Updating..."))
                return True
            else:
                return False
            
        except Exception as e:
            import traceback
            self.node.get_logger().error(f"Process response error: {str(e)}")
            traceback.print_exc()
            return False
    
    def _apply_gui_updates(self, updates: Dict[str, Union[int, float]], status_message: str):

        # Apply parameter updates to GUI. Must be called from the main thread (via root.after).
        
        try:
            # self.node.get_logger().info(f"Applying {len(updates)} updates to GUI")
            
            for param_name, value in updates.items():
                widget = self.input_fields.get(param_name)
                if not widget:
                    continue
                
                param_info = self._get_param_info(param_name)
                param_type = param_info.get('type') if param_info else None
                
                widget.delete(0, tk.END)
                
                if isinstance(widget, ttk.Combobox):
                    options = param_info.get('options', {})
                    int_value = int(value)
                    if int_value in options:
                        widget.set(options[int_value])
                else:
                    if param_type == 'float':
                        display_value = f"{value:.4f}"
                    else:
                        display_value = str(int(value))
                        
                    widget.insert(0, display_value)
            
            # self.node.get_logger().info("GUI update completed successfully")
            
        except Exception as e:
            import traceback
            self.node.get_logger().error(f"Apply updates error: {str(e)}")
            traceback.print_exc()
            self._update_status(f"ERROR: Failed to update GUI - {str(e)}", STATUS_COLOR_ERROR)
    
    def _on_update_single(self, param_name: str):

        # Handle update button click for a single parameter, including forced dependencies.
        
        widget = self.input_fields[param_name]
        param_info = self._get_param_info(param_name)
        if not param_info:
            self._update_status(f"ERROR: Unknown parameter {param_name}", STATUS_COLOR_ERROR)
            return
        
        try:
            value: Union[int, float]
            
            if isinstance(widget, ttk.Combobox):
                selected_text = widget.get()
                options = param_info['options']
                value = next((num_val for num_val, text_val in options.items() if text_val == selected_text), None)
                if value is None:
                    self._update_status(f"ERROR: Invalid selection for {param_name}", STATUS_COLOR_ERROR)
                    return
            else:
                value_str = widget.get().strip()
                
                if not value_str:
                    self._update_status(f"ERROR: {param_name} is empty", STATUS_COLOR_ERROR)
                    return
                
                if param_info['type'] == 'float':
                    value = float(value_str)
                elif param_info['type'] == 'bool':
                    value = int(value_str)
                else:
                    value = int(value_str)

            # save the old value of the parameter being changed
            temp_old_val = self.current_values.get(param_name)
            
            current = self.current_values.get(param_name)
            # context Setup for Validation and Dependency Calculation

            # temporarily set the new value for dependency calculations (like dynamic min/max limits)
            if temp_old_val is not None:
                self.current_values[param_name] = value
            elif current is None and param_name in self.input_fields: # Only set if it has an entry/combo
                self.current_values[param_name] = value
                
            # validate range
            min_val, max_val = self._get_param_limits(param_name, param_info)
            
            if (min_val is not None and value < min_val) or \
               (max_val is not None and value > max_val):
                min_str = f"{min_val:.3f}" if isinstance(min_val, float) else str(min_val)
                max_str = f"{max_val:.3f}" if isinstance(max_val, float) else str(max_val)
                self._update_status(
                    f"ERROR: {param_name} must be between {min_str} and {max_str}", 
                    STATUS_COLOR_ERROR)
                
                # Restore the old value after failed validation
                if temp_old_val is not None:
                    self.current_values[param_name] = temp_old_val
                elif param_name in self.current_values:
                    del self.current_values[param_name]
                return

            if current is not None:
                if param_info['type'] == 'float' and abs(current - value) < 1e-6:
                    self._update_status(f"{param_name}: No change detected", STATUS_COLOR_INFO)
                    
                    # Restore the old value if no change was detected and we temporarily set the new one
                    if temp_old_val is not None:
                        self.current_values[param_name] = temp_old_val
                    elif param_name in self.current_values:
                        del self.current_values[param_name]
                    return
                elif param_info['type'] != 'float' and current == value:
                    self._update_status(f"{param_name}: No change detected", STATUS_COLOR_INFO)
                    
                    # Restore the old value
                    if temp_old_val is not None:
                        self.current_values[param_name] = temp_old_val
                    elif param_name in self.current_values:
                        del self.current_values[param_name]
                    return

            # GATHER BATCH UPDATES
            # current_values now holds the *new* value for param_name, which is correct for dependency calculation
            updates = {param_name: value}

            # RESTORE CONTEXT BEFORE SENDING
            # restore the old value to self.current_values. This prevents race conditions
            # if another update comes in before the current batch is confirmed successful by ROS.
            if temp_old_val is not None:
                self.current_values[param_name] = temp_old_val
            elif param_name in self.current_values:
                del self.current_values[param_name]

            # SEND BATCH UPDATE
            param_list = ", ".join(updates.keys())
            self._update_status(f"Updating {param_list}...", STATUS_COLOR_INFO)
            
            def update_thread():
                self._send_updates_to_ros(updates)
            
            threading.Thread(target=update_thread, daemon=True).start()
            
        except ValueError:
            self._update_status(f"ERROR: Invalid value for {param_name}", STATUS_COLOR_ERROR)
            # Ensure context is restored in case of Value Error
            if param_name in self.current_values and temp_old_val is not None:
                self.current_values[param_name] = temp_old_val
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._update_status(f"ERROR: Update failed for {param_name} - {str(e)}", STATUS_COLOR_ERROR)
            # Ensure context is restored in case of Exception
            if param_name in self.current_values and temp_old_val is not None:
                self.current_values[param_name] = temp_old_val

    def _send_updates_to_ros(self, updates: Dict[str, Union[int, float]]):

        # send a batch of parameter updates to the node in a single service call.
        
        try:
            request = SetParameters.Request()
            
            for param_name, value in updates.items():
                param = Parameter()
                param.name = param_name
                param_value = ParameterValue()
                
                param_info = self._get_param_info(param_name)
                param_type = param_info.get('type') if param_info else None
                ros_type = PARAM_TYPE_MAP.get(param_type)
                
                if ros_type == ParameterType.PARAMETER_DOUBLE:
                    param_value.type = ros_type
                    param_value.double_value = float(value)
                elif ros_type == ParameterType.PARAMETER_BOOL:
                    param_value.type = ros_type
                    param_value.bool_value = bool(value)
                elif ros_type == ParameterType.PARAMETER_INTEGER:
                    param_value.type = ros_type
                    param_value.integer_value = int(value)
                else:
                    self.node.get_logger().error(f"Unsupported parameter type '{param_type}' for {param_name}")
                    self._update_status(f"ERROR: Unsupported type for {param_name}", STATUS_COLOR_ERROR)
                    return False
                
                param.value = param_value
                request.parameters.append(param)
            
            future = self.set_param_client.call_async(request)
            
            # FIX: Do not use spin_until_future_complete here because the node is 
            # already spinning in self.spin_thread. Instead, wait for the future.
            start_time = time.time()
            while not future.done():
                time.sleep(0.05)
                if time.time() - start_time > self.SERVICE_TIMEOUT:
                    break
            
            if future.done():
                response = future.result()
                
                successful_updates: Dict[str, Union[int, float]] = {}
                failed_params = []
                
                for i, result in enumerate(response.results):
                    param_name = list(updates.keys())[i]
                    if result.successful:
                        successful_updates[param_name] = updates[param_name]
                    else:
                        failed_params.append(f"{param_name}: {result.reason}")

                if successful_updates:
                    # Only update confirmed successful values to the current state
                    self.current_values.update(successful_updates)
                    successful_list = ", ".join(successful_updates.keys())
                    status_msg = f"Successfully updated: {successful_list}"
                    self.root.after(0, lambda: self._apply_gui_updates(successful_updates, status_msg))
                    
                if failed_params:
                    error_msg = f"ERROR: Failed to update: {'; '.join(failed_params)}"
                    self._update_status(error_msg, STATUS_COLOR_ERROR)
                    return False
                
                return True
            else:
                self._update_status(f"ERROR: Update timeout for {', '.join(updates.keys())}", STATUS_COLOR_ERROR)
                return False
                
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._update_status(f"ERROR: Failed to send updates - {str(e)}", STATUS_COLOR_ERROR)
            return False

    def _update_status(self, message: str, color: str = STATUS_COLOR_NORMAL):

        # Update status bar with message and color
        
        def update():
            self.status_bar.config(text=message, fg=color)
        
        self.root.after(0, update)

    def shutdown(self):

        # Clean shutdown of ROS 2 resources.
        
        if not hasattr(self, 'node') or self.node is None:
            return

        # stop the ROS context to break the rclpy.spin() loop in the background thread.
        if self.node.context:
            self.node.get_logger().info('Initiating ROS context shutdown...')
            self.node.context.shutdown()

        # wait for the spinning thread to finish.
        if hasattr(self, 'spin_thread') and self.spin_thread.is_alive():
            # Join with a short timeout to prevent hanging
            self.spin_thread.join(timeout=1.0)
            if self.spin_thread.is_alive():
                print("Warning: ROS spin thread did not join gracefully. Proceeding with node destruction.")

        # destroy the node.
        try:
            self.node.destroy_node()
            self.node = None
        except Exception as e:
            print(f"Node destruction error: {e}")

        # global shutdown (must be last)
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception as e:
            print(f"Global rclpy shutdown error: {e}")


def main():

    # initialize rclpy once before creating the GUI/Node
    try:
        if not rclpy.ok():
            rclpy.init()
    except Exception as e:
        print(f"Critical ROS 2 initialization error: {e}")
        return

    root = tk.Tk()

    app = ROSRiderParamGUI(root)
    
    def on_closing():
        # handle GUI close (X button)
        app.shutdown()
        root.destroy()
    
    def signal_handler(sig, frame):
        # handle console interrupt (Ctrl+C)
        print("\nShutting down gracefully...")
        # call shutdown which handles ROS context and thread joining
        app.shutdown()
        # quit the Tkinter mainloop
        root.quit()
    
    import signal

    # set the signal handler for Ctrl+C
    signal.signal(signal.SIGINT, signal_handler)
    
    # set the handler for GUI window close
    root.protocol("WM_DELETE_WINDOW", on_closing)
    
    try:
        # start the Tkinter event loop
        root.mainloop()
    except KeyboardInterrupt:
        # yhis is generally a fallback, the signal handler should catch it
        print("\nInterrupted by user")

if __name__ == '__main__':
    main()
