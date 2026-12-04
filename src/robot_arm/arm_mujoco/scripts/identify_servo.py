#!/usr/bin/env python3
"""기록한 응답에 MuJoCo 서보 모델 파라미터를 맞춘다 (시스템 식별). ROS 불필요.

기록(record_response.py)의 명령을 MuJoCo 모델에 그대로 넣어 시뮬레이션하고,
시뮬레이션 관절각이 기록된 상태와 가장 가까워지는 파라미터를 찾는다.

    ros2 run arm_mujoco generate_mjcf.py --output ~/arm_sysid/arm.xml
    ~/python-venv/bin/python identify_servo.py --mjcf ~/arm_sysid/arm.xml --data ~/arm_sysid/real.csv

`mujoco` 파이썬 모듈이 있는 인터프리터로 실행해야 한다 (ROS 의 시스템 python 에는 없다).
결과는 화면에만 출력한다. arm_params.yaml 의 mujoco: 섹션에는 직접 옮겨 적는다.

주의: 실물(SG90)에는 위치 센서가 없어서, 실물 기록의 "상태"는 펌웨어가 내보낸 명령의
에코다. 그 기록에 맞춘 파라미터는 서보의 실제 움직임이 아니라 펌웨어의 속도 제한을
흉내 낼 뿐이다. 서보의 실제 각도를 잰 기록(예: 내부 포텐셔미터)이 있어야 의미가 있다.
"""

import argparse
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.optimize import least_squares

JOINT_NAMES = ('base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch')

# 이름: (MJCF 에서의 위치, 탐색 하한, 상한)
PARAMETERS = {
    'kp': ('actuator', 0.5, 200.0),
    'dampratio': ('actuator', 0.1, 10.0),
    'armature': ('joint', 1e-6, 1e-2),
    'damping': ('joint', 1e-6, 1.0),
    'frictionloss': ('joint', 1e-6, 0.1),
}


def load_template(path):
    """MJCF 를 읽어 물리에 영향이 없는 시각용 형상/메시를 뺀다 (매번 다시 컴파일하므로)."""
    root = ET.parse(path).getroot()
    for parent in list(root.iter()):
        for geom in parent.findall('geom'):
            if geom.get('contype') == '0':
                parent.remove(geom)
    for asset in root.findall('asset'):
        root.remove(asset)
    return root


def current_values(root):
    joint = root.find('.//joint')
    actuator = root.find('./actuator/position')
    return {name: float((actuator if where == 'actuator' else joint).get(name))
            for name, (where, _, _) in PARAMETERS.items()}


def build_model(root, values):
    for joint in root.iter('joint'):
        for name in ('armature', 'damping', 'frictionloss'):
            joint.set(name, repr(float(values[name])))
    for actuator in root.find('actuator'):
        for name in ('kp', 'dampratio'):
            actuator.set(name, repr(float(values[name])))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


def simulate(model, t, ref):
    """기록된 명령(ref)을 넣고 기록 시각마다의 관절각을 돌려준다."""
    data = mujoco.MjData(model)
    qadr = [model.joint(name).qposadr[0] for name in JOINT_NAMES]
    cadr = [model.actuator(name).id for name in JOINT_NAMES]
    data.qpos[qadr] = ref[0]          # 첫 명령 위치에서 정지 상태로 시작
    data.ctrl[cadr] = ref[0]
    mujoco.mj_forward(model, data)
    out = np.empty_like(ref)
    dt = model.opt.timestep
    for k in range(len(t)):
        # 컨트롤러 상태 메시지의 reference[k] 는 직전 제어 주기(t[k-1] ~ t[k]) 동안
        # hardware 에 걸려 있던 명령이고, feedback[k] 는 그 주기가 끝난 시점의 상태다.
        # (MuJoCo 기록으로 확인: 이 순서로 재현하면 기록과 0.01 도 이내로 일치한다)
        data.ctrl[cadr] = ref[k]
        steps = int(round((t[k] - data.time) / dt))
        for _ in range(max(steps, 0)):
            mujoco.mj_step(model, data)
        out[k] = data.qpos[qadr]
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--mjcf', required=True, help='MJCF from generate_mjcf.py')
    parser.add_argument('--data', required=True, help='CSV from record_response.py')
    parser.add_argument('--fit', default='kp,dampratio,armature',
                        help=f'comma-separated parameters to fit ({", ".join(PARAMETERS)})')
    parser.add_argument('--set', action='append', default=[], metavar='NAME=VALUE',
                        help='start from this value instead of the one in the MJCF')
    args = parser.parse_args()

    fit = [name.strip() for name in args.fit.split(',') if name.strip()]
    unknown = [name for name in fit if name not in PARAMETERS]
    if unknown:
        parser.error(f'unknown parameter(s): {unknown}')

    rec = np.genfromtxt(args.data, delimiter=',', names=True)
    t = rec['t'] - rec['t'][0]
    ref = np.column_stack([rec[f'ref_{n}'] for n in JOINT_NAMES])
    fb = np.column_stack([rec[f'fb_{n}'] for n in JOINT_NAMES])

    root = load_template(args.mjcf)
    values = current_values(root)
    for item in args.set:
        name, _, text = item.partition('=')
        if name not in PARAMETERS:
            parser.error(f'unknown parameter in --set: {name}')
        values[name] = float(text)
    # 0 은 로그 스케일로 탐색할 수 없으므로 하한으로 올린다
    for name in fit:
        values[name] = min(max(values[name], PARAMETERS[name][1]), PARAMETERS[name][2])

    def rms_deg(v):
        sim = simulate(build_model(root, v), t, ref)
        return np.degrees(np.sqrt(np.mean((sim - fb) ** 2, axis=0)))

    def residual(x):
        trial = dict(values, **{name: float(np.exp(xi)) for name, xi in zip(fit, x)})
        return (simulate(build_model(root, trial), t, ref) - fb).ravel()

    before = rms_deg(values)
    print(f'{len(t)} samples, {t[-1]:.1f} s. fitting: {", ".join(fit)}')
    result = least_squares(
        residual,
        x0=[np.log(values[name]) for name in fit],
        bounds=([np.log(PARAMETERS[name][1]) for name in fit],
                [np.log(PARAMETERS[name][2]) for name in fit]),
        x_scale=1.0, diff_step=0.05, max_nfev=80)
    fitted = dict(values, **{name: float(np.exp(xi)) for name, xi in zip(fit, result.x)})
    after = rms_deg(fitted)

    print(f'\n{"parameter":<14}{"start":>12}{"fitted":>12}')
    for name in PARAMETERS:
        mark = '' if name in fit else '   (fixed)'
        print(f'{name:<14}{values[name]:>12.4g}{fitted[name]:>12.4g}{mark}')
    print(f'\n{"model vs recording, RMS [deg]":<32}' + ''.join(f'{n:>16}' for n in JOINT_NAMES))
    print(f'{"start":<32}' + ''.join(f'{v:>16.3f}' for v in before))
    print(f'{"fitted":<32}' + ''.join(f'{v:>16.3f}' for v in after))
    for name in fit:
        _, low, high = PARAMETERS[name]
        if fitted[name] <= low * 1.01 or fitted[name] >= high * 0.99:
            print(f'warning: {name} ended at its search bound; the data does not pin it down')
    print('\narm_params.yaml (mujoco:) 에 옮겨 적을 값:')
    for name in fit:
        print(f'  {name}: {fitted[name]:.4g}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
