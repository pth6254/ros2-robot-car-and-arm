#!/usr/bin/env python3
"""arm.urdf.xacro + arm_params.yaml 로부터 MuJoCo 모델(MJCF)을 생성한다.

로봇 기술의 단일 출처는 xacro 다. MJCF 는 손으로 고치지 않고 매번 이 스크립트로 만든다.

    1) xacro -> URDF
    2) mujoco_vendor 의 compile 로 URDF -> MJCF (링크/관절/관성/형상 변환)
    3) URDF 에 없는 것만 덧붙인다: 액추에이터(서보 모델), 관절 동역학, 바닥, 조명,
       인접 링크 간 충돌 제외

    ros2 run arm_mujoco generate_mjcf.py --output /tmp/arm.xml
"""

import argparse
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import xacro
import yaml

JOINT_NAMES = ('base_yaw', 'shoulder_pitch', 'elbow_pitch', 'wrist_pitch')


def build_urdf(xacro_path, params_path):
    """xacro 를 풀고 MuJoCo 가 읽을 수 있게 다듬은 URDF 문자열."""
    doc = xacro.process_file(xacro_path, mappings={
        'sim_mode': 'mock', 'params_file': params_path})
    robot = ET.fromstring(doc.toxml())

    # MuJoCo 와 무관한 블록 제거
    for element in robot.findall('ros2_control'):
        robot.remove(element)

    # package://<pkg>/... -> 절대 경로
    for mesh in robot.iter('mesh'):
        match = re.match(r'package://([^/]+)/(.*)', mesh.get('filename'))
        if match:
            mesh.set('filename', os.path.join(
                get_package_share_directory(match.group(1)), match.group(2)))

    # URDF -> MJCF 변환 옵션: 시각용 메시 유지, 고정 링크(ee_link, tof_sensor)를 합치지 않음
    extension = ET.SubElement(robot, 'mujoco')
    ET.SubElement(extension, 'compiler', {
        'discardvisual': 'false', 'fusestatic': 'false', 'strippath': 'false'})
    return ET.tostring(robot, encoding='unicode')


def compile_to_mjcf(urdf):
    """mujoco_vendor 의 compile 실행 -> 변환된 MJCF 의 ElementTree 루트."""
    compiler = os.path.join(get_package_prefix('mujoco_vendor'), 'lib', 'mujoco_vendor', 'compile')
    with tempfile.TemporaryDirectory() as tmp:
        urdf_path = os.path.join(tmp, 'arm.urdf')
        mjcf_path = os.path.join(tmp, 'arm.xml')
        with open(urdf_path, 'w') as f:
            f.write(urdf)
        done = subprocess.run([compiler, urdf_path, mjcf_path], capture_output=True, text=True)
        if done.returncode != 0 or not os.path.exists(mjcf_path):
            raise RuntimeError(f'URDF -> MJCF failed:\n{done.stdout}\n{done.stderr}')
        return ET.parse(mjcf_path).getroot()


def add_simulation_elements(root, params):
    """URDF 에 없는 시뮬레이션 요소를 덧붙인다."""
    sim = params['mujoco']
    joints = params['joints']

    ET.SubElement(root, 'option', {'timestep': str(sim['timestep']), 'integrator': 'implicitfast'})

    worldbody = root.find('worldbody')

    # 충돌 형상(URDF collision 의 박스/실린더): 기본 화면에서는 숨긴다 (group 3)
    for geom in worldbody.iter('geom'):
        if geom.get('contype') != '0':
            geom.set('group', '3')
            geom.set('rgba', '0.9 0.3 0.3 0.4')

    # 관절 동역학
    for joint in worldbody.iter('joint'):
        joint.set('armature', str(sim['armature']))
        joint.set('damping', str(sim['damping']))
        joint.set('frictionloss', str(sim['frictionloss']))

    # 인접 링크끼리는 충돌 검사를 하지 않는다 (근사 형상이 관절 부근에서 서로 겹친다)
    contact = ET.SubElement(root, 'contact')

    def exclude_children(parent):
        for child in parent.findall('body'):
            if parent.tag == 'body':
                ET.SubElement(contact, 'exclude', {
                    'body1': parent.get('name'), 'body2': child.get('name')})
            exclude_children(child)

    exclude_children(worldbody)

    # 바닥(z = 0, base_link 바닥면)과 조명
    ET.SubElement(worldbody, 'light', {'pos': '0 0 1.0', 'dir': '0 0 -1', 'directional': 'true'})
    ET.SubElement(worldbody, 'geom', {
        'name': 'floor', 'type': 'plane', 'size': '0.5 0.5 0.01', 'rgba': '0.25 0.3 0.35 1'})

    # 서보 = position 액추에이터 (이름은 관절 이름과 같게: mujoco_ros2_control 이 이름으로 연결)
    actuator = ET.SubElement(root, 'actuator')
    for name in JOINT_NAMES:
        lower = joints[name]['lower'] * 3.141592653589793 / 180.0
        upper = joints[name]['upper'] * 3.141592653589793 / 180.0
        effort = joints[name]['effort']
        ET.SubElement(actuator, 'position', {
            'name': name, 'joint': name,
            'kp': str(sim['kp']), 'dampratio': str(sim['dampratio']),
            'ctrlrange': f'{lower} {upper}',
            'forcerange': f'{-effort} {effort}',
        })

    # 뷰어 기본 시점
    ET.SubElement(root, 'statistic', {'center': '0 0 0.12', 'extent': '0.4'})
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', {'azimuth': '135', 'elevation': '-20'})
    ET.SubElement(visual, 'headlight', {'ambient': '0.4 0.4 0.4', 'diffuse': '0.6 0.6 0.6'})


def generate(output, xacro_path=None, params_path=None):
    description = get_package_share_directory('arm_description')
    xacro_path = xacro_path or os.path.join(description, 'urdf', 'arm.urdf.xacro')
    params_path = params_path or os.path.join(description, 'config', 'arm_params.yaml')
    with open(params_path) as f:
        params = yaml.safe_load(f)

    root = compile_to_mjcf(build_urdf(xacro_path, params_path))
    add_simulation_elements(root, params)

    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
    ET.indent(root)
    ET.ElementTree(root).write(output, encoding='unicode')
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--output', required=True, help='MJCF file to write')
    parser.add_argument('--xacro', default=None, help='arm.urdf.xacro path')
    parser.add_argument('--params', default=None, help='arm_params.yaml path')
    args = parser.parse_args()
    try:
        print(generate(args.output, args.xacro, args.params))
    except Exception as e:  # noqa: BLE001 - 명령행 도구: 원인을 그대로 보여주고 종료
        print(f'generate_mjcf failed: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
