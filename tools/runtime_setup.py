"""Persistent local calibration and scene selection; no network or motor I/O."""
import json
import math
import re
from pathlib import Path
from threading import Lock

PULSE_SECONDS={'forward':1.,'backward':1.,'left':.3,'right':.3}
RATE_KEYS={'forward':'forward_cm_per_sec','left':'left_deg_per_sec','right':'right_deg_per_sec'}


class RuntimeSetup:
    def __init__(self,path):self.path=Path(path);self.lock=Lock()

    def _read(self):
        if not self.path.exists():return {}
        data=json.loads(self.path.read_text(encoding='utf-8'))
        if not isinstance(data,dict):raise ValueError('本机标定文件格式无效')
        if 'wheel_level' in data and (type(data['wheel_level']) is not int or not 1<=data['wheel_level']<=30):
            raise ValueError('本机标定档位无效')
        for key in RATE_KEYS.values():
            value=data.get(key)
            if value is not None and (type(value) not in (int,float) or not math.isfinite(value) or value<=0):
                raise ValueError('本机标定文件包含无效速度')
        return data

    def read(self):
        with self.lock:return self._read()

    def _write(self,data):
        self.path.parent.mkdir(parents=True,exist_ok=True)
        temp=self.path.with_name(self.path.name+'.tmp')
        temp.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
        temp.replace(self.path)
        return data

    def set_active_scene(self,job_id):
        if not re.fullmatch('[0-9a-f]{32}',job_id):raise ValueError('场景编号无效')
        with self.lock:
            data=self._read();data['active_scene_id']=job_id;return self._write(data)

    def save_measurements(self,level,amounts):
        if type(level) is not int or not 1<=level<=30:raise ValueError('标定档位必须为1–30的整数')
        chosen={k:v for k,v in amounts.items() if k in RATE_KEYS and v is not None}
        if not chosen:raise ValueError('请至少填写前进距离或一个转向角度')
        if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in chosen.values()):
            raise ValueError('实测距离、角度必须是正的有限数值')
        with self.lock:
            try:data=self._read()
            except ValueError:data={}
            if data.get('wheel_level')!=level:
                data.update({key:None for key in RATE_KEYS.values()});data['measurements']={}
            data.update(version=1,wheel_level=level)
            for action,value in chosen.items():
                data[RATE_KEYS[action]]=value/PULSE_SECONDS[action]
                data.setdefault('measurements',{})[action]=value
            return self._write(data)
